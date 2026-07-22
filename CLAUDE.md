# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

ROS2 Humble workspace for an autonomous Ackermann car competition ("smart medical" track). The car follows painted lines on the ground, reads QR codes to choose a turn direction, avoids cones, and stops at markers. Cone avoidance has two switchable backends: a YOLO model running on a Horizon Robotics BPU (X3/X5 embedded platform), or a servo-mounted HC-SR04 ultrasonic sweep on GPIO. Routing and decisions are driven by vision — no odometry or SLAM is used in the controller loop.

Target deployment path on the device is `/userdata/dev_ws` (referenced by the `DEV_WS` env var). `install.sh` copies the repo into `/userdata/dev_ws/src` and builds. The repo also develops on a Windows host, but the ROS2 stack only runs on the device.

## Commands

```bash
# Build everything (run on the device, from workspace root)
colcon build
source install/setup.bash

# Build a single package
colcon build --packages-select <package_name>

# One-click SDK install onto a device (run from repo root on the device):
# wipes /userdata/dev_ws, copies src/ + config/, installs zbar deps, colcon build
bash install.sh                 # full install + build (DESTRUCTIVE: wipes /userdata/dev_ws first)
bash install.sh --skip-build    # copy files + install deps only, skip colcon build
bash install.sh --uninstall     # remove /userdata/dev_ws entirely
bash install.sh --help          # show usage

# Launch the full system (sources ROS + install/setup.bash, reads config/competition.yaml)
bash start_competition.sh
bash start_competition.sh --config config/competition.yaml   # explicit config (also accepts -c)
bash start_competition.sh start_websocket:=true               # enable web viewer
bash start_competition.sh start_usb_yolo:=false               # debug chassis without YOLO
bash start_competition.sh start_ultrasonic_servo:=false       # disable ultrasonic sweep
bash start_competition.sh start_panel:=false                   # disable Tkinter control panel
bash start_competition.sh start_ai:=false                      # disable Aliyun cloud analysis
bash start_competition.sh start_voice:=false                   # disable espeak-ng voice broadcast
bash start_competition.sh start_qr:=false                      # disable QR decoder
bash start_competition.sh start_base:=false                    # disable chassis serial bridge
bash start_competition.sh start_usb_camera:=false              # disable USB camera
bash start_competition.sh akmcar:=false                        # direct Twist → serial (skip Ackermann)

# Switch cone detection source at runtime (no restart needed)
# NOTE: parameter is cached at init time; ros2 param set will update the
# parameter server but the controller may not re-read it. If switching
# doesn't take effect, restart the controller node.
ros2 param set /origincar_auto_controller cone_detection_source 'yolo'
ros2 param set /origincar_auto_controller cone_detection_source 'ultrasonic'

# Run unit tests (on the device or Windows host, no hardware needed for servo/sweep tests)
# Tests cover: servo driver, sweep planner, HCSR04, obstacle scan node,
# and controller ultrasonic logic (has_cone, avoid_cone, SAFE_STOP).
# Note: some obstacle_scan_node tests may be stale (reference removed
# methods like _sweep_once) after the monitor-mode refactor.
python3 -m pytest src/ultrasonic_servo_avoidance/test/ -v

# Hardware smoke test (device only — requires servo + HC-SR04 wired)
# Full procedure: docs/superpowers/runbooks/ultrasonic-servo-smoke-test.md
# Covers: standalone node test, sign convention verification, SAFE_STOP health check,
# full-stack integration, and runtime source switching.

# Chassis-only launch (serial + Ackermann conversion, for chassis debugging)
ros2 launch competition_bringup base_only.launch.py

# Run a single node directly (after source install/setup.bash)
ros2 run origincar_auto_controller auto_controller
ros2 run aliyun_image_analyzer image_analyzer
ros2 run ultrasonic_servo_avoidance obstacle_scan
ros2 run voice_broadcast voice_broadcast

# Inspect runtime topics
ros2 topic echo /cmd_vel
ros2 topic echo /usb_yolo/perception
ros2 topic echo /sign
ros2 topic echo /obstacle_scan
ros2 topic echo /image_ai
```

System dependency for QR decoding (must be installed on the device):
```bash
sudo apt install -y zbar-tools libzbar0 libzbar-dev
```

System dependency for voice broadcast (must be installed on the device):
```bash
sudo apt install -y espeak-ng sox
```

## Architecture

### Data flow (one lap of the course)

```
hobot_usb_cam ──/image (CompressedImage)──┬──> qr_decoder ───────/sign (String)──────────┐
                                          │                                            │
                                          └──> racing_obstacle_detection_yolo ──/usb_yolo/perception (PerceptionTargets)──┤
                                                                                       │                          │
                                    ultrasonic_servo ──/obstacle_scan (ObstacleSweep)────┤                          │
                                                                                       ▼                          ▼
                                                                          origincar_auto_controller (state machine)
                                                                                       │
                                                                                       ├──>/cmd_vel (Twist)
                                                                                       ├──>/follower_line (Int32)
                                                                                       ├──>/stop (Int32)
                                                                                       └──>/person_trigger (Bool)
                                                                                       │
                                                      voice_broadcast ◄──/sign (String)──qr_decoder
                                                      voice_broadcast ◄──/person_trigger (Bool)──origincar_auto_controller
                                                      voice_broadcast ◄──/image_ai (String)──aliyun_image_analyzer
                                                                                       │
                                                                  cmd_vel_to_ackermann_drive.py
                                                                                       │
                                                                                       ▼
                                                                          /ackermann_cmd (AckermannDriveStamped)
                                                                                       │
                                                                                       ▼
                                                                          origincar_base (C++ → STM32 over serial)
```

The controller picks ONE cone-detection backend at runtime via `cone_detection_source`:
- `'yolo'` — reads `/usb_yolo/perception`, applies `cone_detection_height_threshold` on cone ROI height.
- `'ultrasonic'` (default) — reads `/obstacle_scan`, treats any forward reading under `obstacle_forward_trigger_mm` within `obstacle_lateral_window_deg` as a cone.

### Key packages

- **`competition_bringup`** — top-level launch (`competition_bringup.launch.py`). Wires every node together with `IfCondition` flags (`start_base`, `start_usb_camera`, `start_usb_yolo`, `start_qr`, `start_ai`, `start_ultrasonic_servo`, `start_voice`, `start_panel`, `start_websocket`). Loads params from `config/competition.yaml`. This is what `start_competition.sh` invokes. Also contains `control_panel.py`, a Tkinter GUI that displays the latest QR / direction and the `/image_ai` text stream. `base_only.launch.py` is the chassis-only variant. The `auto_resume_after_qr` parameter is declared in the launch file (default `true`) but is **not actually read by any node** — it appears vestigial. The QR decoder's reset behavior is controlled by its own `reset_after_no_qr_frames` parameter (hardcoded to 30 in the launch).
- **`origincar_auto_controller`** (Python, `auto_controller_node.py`) — the brain. A 20 Hz timer drives a `State` enum state machine (see below). Subscribes to YOLO perception + QR text + ultrasonic `/obstacle_scan` + `/image_ai` (log-only); publishes `Twist` to `/cmd_vel`. All tunable behavior is in `config/competition.yaml`, declared with defaults from the in-file `PARAMS` dict. No odometry/IMU input — purely reactive to vision/ultrasonic.
- **`racing_obstacle_detection_yolo`** (C++, Horizon `dnn_node`) — runs the YOLO model on the BPU. Config `config/smart_medical_usb_yolo.json` points at the model `.bin` and `smart_medical_classes.list`. Publishes `ai_msgs/PerceptionTargets`.
- **`qr_decoder`** (C++) — ZBar QR scan on compressed images; publishes decoded text to `/sign`.
- **`ultrasonic_servo_avoidance`** (Python) — sweeps an HC-SR04 ultrasonic sensor mounted on a PWM servo across `servo_min/max_angle_deg` in `servo_step_deg` increments (`servo_physical_max_angle_deg` defines the servo's physical travel that `pwm_pulse_min/max_ns` maps to — distinct from the sweep range; see Tuning). Publishes `origincar_msg/ObstacleSweep` (header + `angle_deg` + `distance_mm`) on `/obstacle_scan` (default 500 ms settle in monitor, 250 ms in sweep, 3 samples per angle). In `enable_monitor_mode` (default on), the servo idles at 0° and only sweeps when an obstacle is detected within `monitor_trigger_mm` at 0°; after one full sweep pass it returns to 0°. `monitor_cooldown_sec` (4.0 s in yaml, 2.0 s in PARAMS fallback) prevents re-triggering before the car has time to steer away. Set `enable_monitor_mode: false` for the old continuous-sweep behavior. The servo signal wire goes to 40-pin **pin 37** (= GPIO28 = hardware PWM2), which maps to sysfs `/sys/class/pwm/pwmchip2/pwm0` (each `pwmchipN` covers 2 hardware PWM blocks). The shipped `ServoDriver` does NOT auto-export the PWM channel — `start_competition.sh` runs `echo 0 > /sys/class/pwm/pwmchip2/export` before launch, since the channel unexports on every reboot. HC-SR04 trigger/echo use `trigger_pin` / `echo_pin` (Hobot.GPIO **BOARD** numbering, defaults 16/18). Only meaningful on the device — the servo/PWM and GPIO do not exist on the Windows host.
- **`aliyun_image_analyzer`** (Python) — cloud VLM (Qwen-VL via Aliyun DashScope). Triggered by `/person_trigger` (a `Bool`, fired by the controller when a person_sign is detected with sufficient height/confidence). Captures the latest image, base64-encodes, POSTs to DashScope, publishes the text description to `/image_ai`. Requires `DASHSCOPE_API_KEY` env var or `api_key` param.
- **`voice_broadcast`** (Python) — TTS voice announcements via espeak-ng. Subscribes to `/sign` (QR codes), `/person_trigger` (Bool, from controller), and `/image_ai` (person sign descriptions from Aliyun). Parses QR text to determine clockwise (odd) / anticlockwise (even), speaks Chinese phrases. Person announcements wait for `/image_ai` after a `/person_trigger`, with a 10 s timeout fallback to `person_fallback_text`. Uses a FIFO queue + worker thread to serialize announcements. Deduplicates repeated QRs (5 s) and person texts (8 s). Aggressively kills pulseaudio/pipewire before playback to ensure ALSA direct access. Resamples audio via sox to 48000 Hz stereo for USB sound card compatibility. USB sound card selection via `audio_device` ROS param (maps to `plughw:{device},0`). Requires `espeak-ng` and `sox` installed on device.
- **`origincar_base`** (C++) — serial bridge to the STM32. Subscribes to `/ackermann_cmd` (Ackermann mode) or `/cmd_vel` (raw Twist mode). Publishes `/odom`, `/imu`, voltage, and TF. EKF (`robot_localization`) fuses wheel odom + IMU into the `odom_combined` frame. IMU filter is `imu_filter_madgwick`.
- **`origincar_msg`** — custom messages: `Data.msg` (float32 x/y/z), `Sign.msg` (int32 sign_data), and `ObstacleSweep.msg` (Header + float32 `angle_deg` + float32 `distance_mm`, used by the ultrasonic scan).
- **`3rdparty/`** — vendored `ackermann_msgs-ros2`, `serial_ros2`, `utils`.

### The controller state machine

`auto_controller_node.py` — the entire competition logic lives here. States (`State` enum) and their transitions:

1. `TASK1_LINE_FOLLOW` — follow the line (PD on line-center error). Loses line → `LINE_RECOVERY`. The line ROI is selected via `select_line()`: prefers the bottom-most (closest to car) ROI whose bottom edge meets `line_roi_min_bottom_y_ratio`; falls back to any ROI with area > 0, then any ROI at all.
2. `LINE_RECOVERY` — sweep/turn toward last-seen error until line reacquired → back to `TASK1_LINE_FOLLOW`. If `last_line_error` is zero (never saw a line), oscillates at `SEARCH_SWING_HZ` (0.3 Hz).
3. QR detected → `QR_HOLD` (stop `qr_stop_duration_sec`).
4. **QR transfer sequence** (when `enable_qr_backout: true`, the default — 25 states total in the State enum):
   - `QR_HOLD` (1.0 s stop) → `QR_BACKOUT` (reverse straight, wz=0; uses `qr_backout_reverse_speed` / `qr_backout_duration_sec`; last cycle can override via `*_last` params; note: `qr_backout_angular_speed` exists in both PARAMS and YAML but is **unused** — QR_BACKOUT always goes straight) → `QR_LEFT_FORWARD` (forward + turn, always **left** for CW — uses `_qr_wz` with base_sign=+1.0, so CW gets +angular, CCW gets -angular if `_ccw` param unset; 1.9 s)
   - Back to `QR_BACKOUT` for `qr_repeat_count` cycles (default 3), then:
   - `QR_FORWARD` (forward straight, 3.2 s) → `QR_TURN_RIGHT` (forward + turn, always **right** — uses `_qr_wz` with base_sign=-1.0; 1.7 s) → `QR_FORWARD_FINAL2` (forward straight — note: there is **no** `QR_FORWARD_FINAL` state; 1.5 s CW / 1.4 s CCW) → `QR_DIRECTION_TURN` (forward + turn toward `qr_bias` — uses `flip_for_ccw=True` so the car **actually follows** the QR direction; 2.4 s CW / 1.6 s CCW) → `QR_FORWARD_LAST` (forward straight, 2.5 s)
   - **Extra turn sequence** (both CW and CCW go through all 5 extra turns; all EXTRA_TURN states use `flip_for_ccw=True`):
     `QR_EXTRA_TURN` (CW: right turn, CCW: left turn; 1.8 s CW / 2.5 s CCW) → `QR_EXTRA_FORWARD` (straight; 1.6 s CW / 1.1 s CCW) → `QR_EXTRA_TURN2` (CW: right, CCW: left; 1.9 s CW / 2.2 s CCW) → `QR_EXTRA_FORWARD2` (straight; 9.1 s CW / 8.7 s CCW) → `QR_EXTRA_TURN3` (CW: right, CCW: left; 1.9 s CW / 2.4 s CCW) → `QR_EXTRA_FORWARD3` (straight; 1.4 s CW / 0.8 s CCW) → `QR_EXTRA_TURN4` (CW: right, CCW: left; 1.5 s CW / 2.3 s CCW) → `QR_EXTRA_FORWARD4` (straight; 2.8 s) → `QR_EXTRA_TURN5` (CW: **left** turn base_sign=+1.0, CCW: right turn; 1.5 s) → `TASK3_LINE_SEARCH`
   - **`_qr_wz` mechanism**: Most QR states call `self._qr_wz(cw_param, ccw_param, base_sign, flip_for_ccw=False)` to select angular speed. CW direction uses the `cw` parameter directly with `base_sign`. CCW uses the `ccw` parameter if set (≥0), otherwise mirrors the CW parameter. When `flip_for_ccw=False`, both directions turn the same way (e.g. QR_TURN_RIGHT turns right for both CW and CCW). When `flip_for_ccw=True`, CCW's sign is reversed — this is used by `QR_DIRECTION_TURN` (to actually follow the QR direction) and all `QR_EXTRA_TURN*` states (so CW and CCW mirror each other's turn directions).
   - **`_qr_duration` mechanism**: States that need direction-dependent durations use `self._qr_duration(cw_param, ccw_param)` — CCW uses the `_ccw` duration param if set (≥0), otherwise reuses the CW duration. Used by `QR_FORWARD_FINAL2`, `QR_FORWARD_LAST`, and all `QR_EXTRA_*` states.
   - Duration values above are from `config/competition.yaml` (the source of truth); PARAMS defaults in the Python file are often stale.
   - When `enable_qr_backout: false`: `QR_HOLD` → `QR_U_TURN` → `TASK3_LINE_SEARCH` (legacy shortcut, rarely used). **Note:** `QR_STRAIGHTEN` and `QR_U_TURN` exist in the `State` enum and have handler code, but are **dead code** when `enable_qr_backout: true` (the default) — the active backout path goes through `QR_LEFT_FORWARD` → `QR_FORWARD` → `QR_TURN_RIGHT` → … instead. `QR_STRAIGHTEN` is also dead code in the legacy path (QR_HOLD jumps directly to QR_U_TURN).
5. `TASK3_LINE_SEARCH` — rotate toward `qr_bias` until the return line is found → `TASK3_LINE_FOLLOW`.
6. `TASK3_LINE_FOLLOW` — follow line back; stop on P-marker or stop-line → `AUTO_STOP`.
7. `SAFE_STOP` — entered when `cone_detection_source='ultrasonic'` and no `/obstacle_scan` messages arrive for > 2× `obstacle_data_timeout_sec` (2.0 s with current yaml). Has a 86400 s (1-day) clock-jump guard to avoid false triggers on NTP sync. Exits only by restarting the node.

QR direction parsing (`parse_qr`): `"clockwise"`/`"cw"` or any **odd** integer → clockwise; `"anticlockwise"`/`"counterclockwise"`/`"ccw"` or any **even** integer → anticlockwise. `qr_bias`: clockwise = `+1.0`, anticlockwise = `-1.0`.

QR duplicate suppression is a **three-layer system** across two packages:
1. **QR decoder** (`qr_decoder.cpp`): skips re-publishing the same QR text while it's continuously visible. After `reset_after_no_qr_frames` (30) consecutive frames without any QR, clears its memory so the same code can fire again.
2. **Controller dedup** (`on_qr`): ignores a QR if its text matches `last_qr_text` AND it arrived within `QR_DUPLICATE_SEC` (3.0 s).
3. **Controller state gate** (`on_qr`): only accepts QR while in `TASK1_LINE_FOLLOW` or `LINE_RECOVERY` — ignores QRs during the transfer sequence itself. This prevents the camera from re-triggering the sequence mid-execution.

Perception data is considered fresh for `VALID_TIMEOUT` (0.45 s); after that `fresh_rois()` returns empty ROIs, which causes the line-follower to see "no line" and trigger recovery. This timeout is a class constant (not a ROS parameter) and is not configurable via YAML.

The `TYPES` dict maps YOLO `target.type` strings to logical categories (`line`, `cone`, `person`, `p_marker`, `stop_line`). Class names come from `smart_medical_classes.list`: `cone, line, qr_code, forbidden_grid, drivable_channel, person_sign, stop` (7 classes). The `line` category also matches `guide_line` and `track_line`; `cone` matches `zt`, `construction_cone`, `obstacle`; `person` matches `person_sign`, `human`, `standing_person`, `person_card`.

Cone avoidance (`avoid_cone`) can preempt any line-following or line-search state (`TASK1_LINE_FOLLOW`, `LINE_RECOVERY`, `TASK3_LINE_SEARCH`, `TASK3_LINE_FOLLOW`). Detection source is selected by `cone_detection_source`:

- **`'yolo'`** — preempts when a cone ROI height exceeds `cone_detection_height_threshold`; steering is computed from the cone's horizontal offset (`_avoid_cone_yolo`). If the cone is centered (within `CONE_LATERAL_DEADBAND` = 40 px), the car turns hard toward `CONE_CENTERED_TURN` (±1.0 rad); otherwise it steers away from the cone. When the cone exceeds `cone_critical_height_threshold`, speed drops to `CONE_CRITICAL_SPEED` (0.05 m/s) and steering gain doubles.

- **`'ultrasonic'`** (default) — preempts when any forward ultrasonic reading under `obstacle_forward_trigger_mm` is within `obstacle_lateral_window_deg`. Uses a **three-phase state machine**: (1) **STOP** — halt for `avoid_stop_duration_sec` (2.0 s) to let the servo complete a full sweep, (2) **REVERSE** — back up for `avoid_reverse_duration_sec` (2.0 s) to create space, (3) **TURN** — consult the entire sweep buffer (ignoring `obstacle_data_timeout_sec` since data was collected during STOP+REVERSE), find the closest reading, and steer away from its angle. If no obstacle candidates remain, resets to `None`. The phase machine resets entirely (to `None`) only after 3 s of no cone detection — this prevents brief sweep gaps from restarting the sequence. Readings older than `obstacle_data_timeout_sec` are dropped during the detection check (not during the TURN phase). If no `/obstacle_scan` message has arrived for > 2× `obstacle_data_timeout_sec`, the controller enters `SAFE_STOP`.

Person detection (`maybe_trigger_person`) fires on every tick and is **always YOLO-based** regardless of `cone_detection_source`. Even in ultrasonic-only mode, the YOLO node must be running for person detection to work. Detection requires both `person_min_height` (80 px) and `person_min_confidence` (0.25); triggers are throttled by `person_trigger_cooldown_sec` (8.0 s). Person detection is independent of the state machine — it can fire in any state.

### Ackermann control path (important)

When `akmcar:=true` (the default), the command path is **not** direct Twist→serial:

`auto_controller` publishes `Twist` on `/cmd_vel` → `cmd_vel_to_ackermann_drive.py` (in `origincar_base/scripts/`) converts to `AckermannDriveStamped` on `/ackermann_cmd` → `origincar_base` sends serial bytes.

Crucially, `base_serial.launch.py` sets `cmd_angle_instead_rotvel: True`, so the converter treats `twist.angular.z` as a **steering angle in radians**, not an angular velocity. The controller's `wz` outputs are steering angles. `MAX_WZ = 1.4` rad is the clamp.

### Serial protocol (STM32)

Defined in `origincar_base.h`. 11-byte TX frame: `0x7B` header, speed (`linear.x*1000` as int16, big-endian — high byte at lower index, transmitted first), steering (`steering_angle*1000/2` as int16, big-endian), checksum, `0x7D` tail. 24-byte RX frame carries odometry, IMU, voltage (also big-endian). Baud 115200, port `/dev/ttyACM0` by default (Horizon X3/X5 devices expose the STM32 as `/dev/ttyACM0`; some hardware revisions use `/dev/ttyS` — check `dmesg` after plugging in).

### External dependencies (not vendored)

Must be present on the device ROS environment: `hobot_usb_cam`, `hobot_cv`, `dnn_node`, `hbm_img_msgs`, `ai_msgs`, `websocket`, `imu_filter_madgwick`, `robot_localization`, `joint_state_publisher`. These ship with the Horizon Robotics `tros` stack.

## Tuning

All competition behavior parameters live in `config/competition.yaml`, organized under three ROS node namespaces: `origincar_auto_controller` (line-follow, QR open-loop durations, cone/person/stop/obstacle thresholds), `ultrasonic_servo` (servo PWM + ultrasonic sweep — must match the node name in `competition_bringup.launch.py`, not the package name), and `voice_broadcast` (TTS dedup, espeak-ng params, audio device). Both the controller and ultrasonic nodes have an in-file `PARAMS` dict holding the same keys as defaults: `auto_controller_node.py` for the controller, `obstacle_scan_node.py` for the ultrasonic servo. **Keep these in sync with the yaml when adding parameters** — the `PARAMS` dict provides fallback defaults when the yaml is missing a key, and stale defaults can cause subtle runtime mismatches. The yaml is always the source of truth. **Currently many PARAMS defaults are stale** — notable examples include `cone_detection_height_threshold` (PARAMS=110 vs YAML=60), `task1_line_speed` (PARAMS=0.55 vs YAML=0.46), `cone_avoidance_speed` (PARAMS=0.28 vs YAML=0.35), `cone_avoidance_steering_gain` (PARAMS=0.65 vs YAML=1.4), `qr_stop_duration_sec` (PARAMS=0.8 vs YAML=1.0), `obstacle_critical_mm` (PARAMS=190 vs YAML=300), `obstacle_data_timeout_sec` (PARAMS=0.6 vs YAML=1.0), `qr_backout_reverse_speed` (PARAMS=0.16 vs YAML=0.2), `qr_backout_duration_sec` (PARAMS=2.0 vs YAML=2.9), `qr_left_forward_linear_speed` (PARAMS=0.25 vs YAML=0.4), `qr_left_forward_angular_speed` (PARAMS=0.8 vs YAML=1.2), `qr_left_forward_duration_sec` (PARAMS=1.5 vs YAML=1.9), `qr_turn_right_angular_speed` (PARAMS=0.8 vs YAML=1.4), `monitor_trigger_mm` (PARAMS=500 vs YAML=550), `monitor_cooldown_sec` (PARAMS=2.0 vs YAML=4.0), and most QR extra-turn duration params. **The same staleness affects `obstacle_scan_node.py`'s PARAMS dict** (notably `monitor_trigger_mm`, `monitor_cooldown_sec`), and `voice_broadcast_node.py`'s PARAMS dict. If the yaml is accidentally missing or misnamed, the car will behave very differently.

Key behavioral switches:
- `enable_qr_backout` (default `true`) — toggles between the full 25-state QR transfer sequence and the legacy `QR_HOLD` → `QR_U_TURN` shortcut. When `false`, only `QR_U_TURN` activates (`QR_STRAIGHTEN` is dead code in both paths — no state transitions to it).
- `cone_detection_source` (`'ultrasonic'` or `'yolo'`) — selects which cone-detection backend and threshold block is consulted at runtime.
- `enable_monitor_mode` (default `true`) — servo idles at 0° and only sweeps on obstacle detection; `false` for continuous sweep.

The ultrasonic servo has a monitor mode (`enable_monitor_mode`, default on): the servo idles at 0° and only sweeps when `monitor_trigger_mm` (550mm in yaml, 500mm in PARAMS fallback) is breached at 0°. `sweep_settle_ms` (250ms) controls the per-step speed during the one-shot sweep. After a sweep completes, `monitor_cooldown_sec` (4.0 s in yaml, 2.0 s in PARAMS fallback) prevents re-triggering before the car has time to steer away. The controller's SAFE_STOP watchdog has a clock-jump guard: if the apparent `/obstacle_scan` silence exceeds 86400s (1 day), it is treated as an NTP sync rather than a real timeout.

### Hardcoded controller constants (not in YAML)

These are class-level constants in `AutoController` — not ROS parameters, so changing them requires editing the Python source and rebuilding:

| Constant | Value | Effect |
|----------|-------|--------|
| `VALID_TIMEOUT` | 0.45 s | Perception data staleness; after this, `fresh_rois()` returns empty |
| `LINE_LOST_GRACE` | 0.6 s | Continue with last line error for this long after losing the line |
| `LINE_RECOVERY_SPEED` | 0.18 m/s | Forward speed during line recovery search |
| `LINE_RECOVERY_WZ` | 0.75 rad | Turn rate during line recovery (toward last error) |
| `SEARCH_SWING_HZ` | 0.3 Hz | Oscillation frequency when no line was ever seen |
| `CONE_LATERAL_DEADBAND` | 40 px | Cone centered within this pixel band → hard turn |
| `CONE_CENTERED_TURN` | 1.0 rad | Steering angle when cone is centered (dead ahead) |
| `CONE_CRITICAL_SPEED` | 0.05 m/s | Speed cap when cone exceeds `cone_critical_height_threshold` |
| `CONE_CRITICAL_SCALE` | 1.5× | Steering gain multiplier in critical proximity |
| `MAX_WZ` | 1.4 rad | Hard clamp on all steering angle outputs |

The YOLO model and class list live in `config/model/` (model `.bin`) and `src/racing_obstacle_detection_yolo/config/` (`.json` + `.list`). The default config points to `/userdata/dev_ws/config/model/yolov8s.bin`. **Note: `.bin` model files are gitignored** — they must be obtained separately from the Horizon Robotics model zoo and placed in `config/model/` before building.

### Line selection algorithm (`select_line`)

The controller picks which line ROI to follow using a three-tier fallback:
1. Prefer the ROI whose bottom edge is ≥ `line_roi_min_bottom_y_ratio * image_height` AND has area > 0 (closest to the car). Among candidates, pick the one with the largest `(bottom, area)`.
2. If no candidate meets the bottom criterion, pick any ROI with area > 0 by largest `(bottom, area)`.
3. Fall back to any ROI at all (even zero-area), again by largest `(bottom, area)`.

This ensures the car follows the nearest (bottom-most) line segment, avoiding distant or spurious detections.

### QR backout-repeat cycle (`_qr_cycle`)

The `QR_BACKOUT` → `QR_LEFT_FORWARD` pair repeats `qr_repeat_count` times (default 3). `_qr_cycle` (0-indexed) tracks which iteration is running. On the last cycle (`_qr_cycle >= qr_repeat_count - 1`), `QR_BACKOUT` can use override params (`qr_backout_reverse_speed_last`, `qr_backout_duration_sec_last`) if set ≥ 0; otherwise it falls back to the standard backout params. After the final `QR_LEFT_FORWARD` expires, the sequence proceeds to `QR_FORWARD` (not back to `QR_BACKOUT`).

For hardware setup (wiring diagrams, power recommendations, udev rules), step-by-step deployment instructions, and a troubleshooting quick-reference table, see `USAGE.md`. The design spec for the ultrasonic servo subsystem is in `docs/superpowers/specs/2026-07-03-servo-ultrasonic-avoidance-design.md`.
