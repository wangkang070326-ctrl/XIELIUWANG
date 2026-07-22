# USAGE.md —— 文件功能说明与使用步骤

> 本文件分两部分:第一部分逐个说明各源文件/配置文件的功能;第二部分给出从零到运行完整系统的操作步骤。
> 目标设备路径:`/userdata/dev_ws`,ROS2 Humble + Horizon Robotics `tros` 环境。

---

## 第一部分:文件功能说明

### 根目录

| 文件 | 功能 |
|------|------|
| `README.md` | 项目简介,含目录结构、常用命令(wifi 连接、安装 zbar、编译/启动)、调参入口说明。 |
| `start_competition.sh` | 一键启动脚本。加载 `config/competition.yaml`,source ROS 与 `install/setup.bash`,调用 `competition_bringup` launch。 |
| `CLAUDE.md` | 给 Claude Code 的架构指导文件(高层次架构、命令、关键约定)。 |

### `config/`(根目录配置)

| 文件 | 功能 |
|------|------|
| `competition.yaml` | **比赛主配置文件**。`origincar_auto_controller` + `ultrasonic_servo` 两个节点的全部调参参数:三阶段速度/Kp、扫码掉头动作时长、锥桶/人形/停车/P 点阈值、舵机扫描角度与物理行程。改行为只改这里。 |
| `model/yolov8s.bin` | YOLOv8s BPU 量化模型,供 `racing_obstacle_detection_yolo` 推理。 |
| `model/classes.txt` | 模型类别名列表。 |
| `smart_medical_usb_yolo.json`(在 src 包内) | YOLO 节点运行配置:模型路径、模型类型、类别数、类别列表。 |
| `coco.list` / `imagenet.list` | 标准 COCO/ImageNet 类别列表(其他模型配置用)。 |
| `*.json`(yolov2/3/5/8/10/11/12workconfig 等) | 各种 YOLO 模型变体的推理配置,切换模型时使用。 |
| `960_544.nv12` / `*.jpg` | NV12 测试图像与样例图片,用于离线验证模型。 |

### `src/3rdparty/`(第三方包,随仓库编译)

| 包 | 功能 |
|------|------|
| `ackermann_msgs-ros2` | 提供 `AckermannDriveStamped` 消息(Ackermann 转向命令)。 |
| `serial_ros2` | 跨平台 C++ 串口库,被 `origincar_base` 用于与 STM32 通信。 |
| `utils` | 提供 `image_transport_node`,在 ROS Image 与共享内存图像间转换。 |

### `src/competition_bringup/`(顶层启动包,ament_python)

| 文件 | 功能 |
|------|------|
| `launch/competition_bringup.launch.py` | **顶层 launch**。用 `IfCondition` 开关编排全部节点:底盘、USB 摄像头、YOLO、QR、控制器、阿里云分析、WebSocket 可视化。读取 `config/competition.yaml`。 |
| `launch/base_only.launch.py` | 仅启动底盘串口 + Ackermann 转换的精简 launch(调试底盘用)。 |

### `src/origincar_auto_controller/`(控制器,ament_python)

| 文件 | 功能 |
|------|------|
| `origincar_auto_controller/auto_controller_node.py` | **自动驾驶核心大脑**。20 Hz 状态机:巡线→扫码→开环掉头→回程巡线→停车。订阅 YOLO 感知与 QR 文本,发布 `/cmd_vel`。锥桶避障可抢占巡线状态;人形立牌触发阿里云图像分析。所有参数来自 `competition.yaml`。 |

### `src/origincar_base/`(底盘驱动,ament_cmake)

| 文件 | 功能 |
|------|------|
| `src/origincar_base.cpp` | **底盘主程序**。类 `origincar_base`:订阅 `/cmd_vel` 或 `/ackermann_cmd`,按串口协议打包发 STM32;接收里程计/IMU/电压并发布;维护 TF 与 odom。 |
| `src/Quaternion_Solution.cpp` | 四元数姿态解算(互补滤波),由 IMU 原始数据求姿态。 |
| `include/origincar_base/origincar_base.h` | 底盘类定义、串口帧格式(11 字节发送帧 / 24 字节接收帧)、协方差矩阵、参数声明。 |
| `include/origincar_base/Quaternion_Solution.h` | `Quaternion_Solution()` 与快速平方根倒数 `InvSqrt()` 声明。 |
| `launch/origincar_bringup.launch.py` | 底盘完整启动:串口节点 + 静态 TF + IMU 滤波 + EKF + joint_state_publisher。 |
| `launch/base_serial.launch.py` | 仅启动 `origincar_base_node` 与 `cmd_vel_to_ackermann_drive.py`;按 `akmcar` 选择 Ackermann 或直驱模式。 |
| `launch/ekf.launch.py` | 单独启动 `robot_localization` EKF 节点(调试定位用)。 |
| `launch/robot_mode_description.launch.py` | 启动 `robot_state_publisher` 加载 URDF(机器人模型描述,当前主 launch 未启用)。 |
| `scripts/cmd_vel_to_ackermann_drive.py` | **Twist→Ackermann 转换节点**。关键:`cmd_angle_instead_rotvel=True` 时,把 `twist.angular.z` 当作**转向角(弧度)**而非角速度。 |
| `config/ekf.yaml` | EKF 配置:融合 `odom` + `/imu/data_raw`,输出 `odom_combined` 帧,2D 模式。 |
| `config/imu.yaml` | `imu_filter_madgwick` 配置:ENU 帧,不用磁力计,`fixed_frame=base_footprint`。 |

### `src/origincar_bringup/`(辅助启动包,ament_cmake)

| 文件 | 功能 |
|------|------|
| `launch/usb_websocket_display.launch.py` | USB 摄像头 + 编解码 + WebSocket 可视化 + `dnn_node_example` 示例(参考模板,主系统未直接使用)。 |

### `src/origincar_msg/`(自定义消息,ament_cmake)

| 文件 | 功能 |
|------|------|
| `msg/Data.msg` | `float32 x/y/z`,承载机器人位置或速度(里程计辅助)。 |
| `msg/Sign.msg` | `int32 sign_data`,用于匹配信号(当前主链路 QR 用 `std_msgs/String`,此消息为底盘预留)。 |
| `msg/ObstacleSweep.msg` | `Header` + `float32 angle_deg` + `float32 distance_mm`,超声波扫描节点发布的一次读数。 |

### `src/qr_decoder/`(二维码识别,ament_cmake)

| 文件 | 功能 |
|------|------|
| `src/qr_decoder.cpp` | ZBar 二维码识别节点。订阅 `/image`(CompressedImage),灰度化后扫描,去重后发布 `/sign`(String)。无 QR 帧超过阈值后清空去重记忆。 |

### `src/racing_obstacle_detection_yolo/`(YOLO 感知,ament_cmake)

| 文件 | 功能 |
|------|------|
| `src/sample.cpp` | **YOLO 推理主节点**。基于 Horizon `dnn_node`,订阅压缩图像,调用 BPU 推理,经 parser 解析后发布 `ai_msgs/PerceptionTargets`(默认到 `/usb_yolo/perception`)。 |
| `src/parser.cpp` | YOLOv5/v8 等输出张量解析:反量化、解码框、NMS、映射类名。 |
| `src/image_utils.cpp` | 图像工具:Nv12 resize(保持宽高比,16 对齐)、色彩转换等。 |
| `src/avoid_obstacle.cpp` | 独立避障示例节点(订阅 `/racing_obstacle_detection`,发 `/avoidObstacle`)。**未被主链路使用**,主控制器在 Python 侧自行做锥桶避障。 |
| `include/racing_obstacle_detection/parser.h` | `YoloV5Result` 结构体、`PTQYolo5Config` 配置结构、`Parse()` 声明。 |
| `include/racing_obstacle_detection/image_utils.h` | 图像工具函数声明。 |
| `config/smart_medical_usb_yolo.json` | 比赛模型配置:模型文件路径、`model_type`、`class_num=7`、类别列表。 |
| `config/smart_medical_classes.list` | 7 个比赛类别:`cone, line, qr_code, forbidden_grid, drivable_channel, person_sign, stop`。 |
| `launch/racing_obstacle_detection_yolo.launch.py` | 单独启动 USB 摄像头 + YOLO + WebSocket 的 launch(独立测试用)。 |

### `src/aliyun_image_analyzer/`(云端图像分析,ament_python)

| 文件 | 功能 |
|------|------|
| `aliyun_image_analyzer/image_analyzer_node.py` | 订阅 `/image`,被 `/person_trigger` 触发后取最新帧,base64 编码 POST 到阿里云 DashScope(Qwen-VL),返回文字描述发布到 `/image_ai`。API Key 来自 `DASHSCOPE_API_KEY` 环境变量或 `api_key` 参数。含触发节流与处理锁。 |

### `src/ultrasonic_servo_avoidance/`(超声波+舵机避障,ament_python)

| 文件 | 功能 |
|------|------|
| `ultrasonic_servo_avoidance/obstacle_scan_node.py` | **超声波扫描节点**。`enable_monitor_mode`(默认 true)下舵机平时驻留 0° 监测,只在 0° 方向检测到障碍物(`monitor_trigger_mm`,500mm)时才扫描 ±30° 判断避障方向,扫完回 0°。`false` 时恢复持续扫描。扫描时用 `sweep_settle_ms`(250ms),监测时用 `settle_ms`(500ms)。`servo_physical_max_angle_deg`(舵机物理行程 ±60°)单独传给 `ServoDriver` 做角度→脉宽映射,不要和扫描范围混淆。 |
| `ultrasonic_servo_avoidance/servo_driver.py` | sysfs PWM 舵机驱动。把 `min/max_angle`(物理行程 ±60°)线性映射到 `pulse_min/max_ns`(0.5~2.5ms)。**不自动 export PWM 通道**——启动前需 `echo 0 > /sys/class/pwm/pwmchip2/export`(`start_competition.sh` 已自动做)。舵机信号接 40-pin pin 37(= GPIO28 = 硬件 PWM2,sysfs `/sys/class/pwm/pwmchip2/pwm0`)。 |
| `ultrasonic_servo_avoidance/hcsr04.py` | HC-SR04 驱动,通过 `Hobot.GPIO` 操作 BOARD pin 16(trig)/18(echo),含超时与中位数滤波。 |
| `ultrasonic_servo_avoidance/sweep_planner.py` | 扫描轨迹生成:在 min/max 之间来回扫,每步 `servo_step_deg`。 |

---

## 第二部分:使用步骤

### 前置条件

- **硬件**:Origincar 阿克曼小车,STM32 下位机,USB 摄像头(`/dev/video0`),串口 `/dev/ttyACM0`(波特 115200)。
- **超声波+舵机接线**:
  - 舵机信号 → 40-pin **pin 37**(= GPIO28 = 硬件 PWM2,sysfs `/sys/class/pwm/pwmchip2/pwm0`)
  - 舵机电源 → 独立 5V(不能只靠 X5 GPIO 供电)
  - HC-SR04 VCC → 5V,GND → 与 X5 共地
  - HC-SR04 Trig → BOARD **pin 16**
  - HC-SR04 Echo → BOARD **pin 18**
- **软件**:ROS2 Humble + Horizon Robotics `tros`(含 `hobot_usb_cam`、`dnn_node`、`hobot_cv`、`hbm_img_msgs`、`ai_msgs`、`websocket`、`imu_filter_madgwick`、`robot_localization`)。
- **依赖库**:ZBar 二维码库。

### 步骤 1:首次环境准备(每台设备一次)

```bash
# 1.1 安装二维码识别依赖
sudo apt update
sudo apt install -y zbar-tools libzbar0 libzbar-dev

# 1.2 配置阿里云图像分析的 API Key(可选,仅人形立牌描述功能需要)
echo 'export DASHSCOPE_API_KEY="你的密钥"' >> ~/.bashrc
source ~/.bashrc

# 1.3 确认 wifi 连接(小车与上位机同网段便于调试)
sudo nmcli device wifi rescan
sudo nmcli device wifi list
sudo wifi_connect "PS-Mirco5G" "asdfghjkl"
```

### 步骤 2:获取代码并放到设备路径

```bash
# 2.1 把工作空间放到设备的标准路径
# 假设代码已传到设备,最终路径为:
cd /userdata/dev_ws
```

> `start_competition.sh` 与 `competition_bringup.launch.py` 都默认读 `DEV_WS` 环境变量指向此路径下的 `config/competition.yaml`。

### 步骤 3:编译工作空间

```bash
cd /userdata/dev_ws

# 3.1 首次全量编译(在设备上执行)
source /opt/ros/humble/setup.bash
colcon build

# 3.2 加载环境变量
source install/setup.bash

# 3.3 单独编译某个包(改了某包后用)
colcon build --packages-select origincar_auto_controller
colcon build --packages-select racing_obstacle_detection_yolo
```

> 编译产物在 `install/` 下。每次新开终端或改完代码,都要 `source install/setup.bash`。

### 步骤 4:调参(按赛道实际情况)

所有比赛行为参数集中在 `config/competition.yaml`,按注释分三段:

```bash
vi config/competition.yaml
```

- **第一阶段(发车→扫码)**:`task1_line_speed`、`task1_line_kp`、`line_center_offset_px`、锥桶阈值。
- **第二阶段(倒车→掉头)**:`qr_backout_*`、`qr_straighten_*`、`qr_uturn_*` 时长与速度。
- **第三阶段(回程→停车)**:`task3_line_*`、`stop_line_min_area_ratio`、`p_marker_min_area_ratio`、人形触发阈值。
- **舵机扫描(`ultrasonic_servo` 命名空间)**:`enable_monitor_mode`(默认 true,舵机驻留 0° 只在有障碍时才扫描)、`monitor_trigger_mm`(0° 方向触发扫描的距离阈值,500mm)、`sweep_settle_ms`(扫描时每步稳定时间,250ms)、`servo_min/max_angle_deg`(扫描范围 ±30°)、`servo_step_deg`(15°)、`servo_physical_max_angle_deg`(舵机物理行程 ±60°,传给 `ServoDriver` 做脉宽映射)、`settle_ms`(监测时稳定时间,500ms)、`obstacle_*` 阈值。注意:扫描范围 ≠ 物理行程,混淆会让 ±30° 命令变成 ±60° 实转。

> 改完参数无需重新编译(Python 节点运行时读 YAML);仅改 C++ 包(底盘、YOLO、QR)才需 `colcon build`。

### 步骤 5:启动完整系统

```bash
cd /userdata/dev_ws
bash start_competition.sh
```

脚本会自动:source ROS → source `install/setup.bash` → **export PWM 通道**(`echo 0 > /sys/class/pwm/pwmchip2/export`,舵机用)→ 读取 `config/competition.yaml` → `ros2 launch competition_bringup competition_bringup.launch.py`。

### 步骤 5.5:切换避障检测源(运行时)

控制器支持两种锥桶检测源,通过 `cone_detection_source` 参数切换:

```bash
# 切到 YOLO(BPU 推理)
ros2 param set /origincar_auto_controller cone_detection_source 'yolo'

# 切回超声波(默认)
ros2 param set /origincar_auto_controller cone_detection_source 'ultrasonic'
```

也可改 `config/competition.yaml` 里的 `cone_detection_source` 字段永久切换。两种模式看的阈值参数不同:
- `ultrasonic` 模式:`obstacle_forward_trigger_mm`、`obstacle_critical_mm`、`obstacle_lateral_window_deg`
- `yolo` 模式:`cone_detection_height_threshold`、`cone_critical_height_threshold`

**常用启动变体:**

```bash
# 指定其它配置文件
bash start_competition.sh --config config/my_tune.yaml

# 打开 WebSocket 可视化(浏览器看摄像头画面与检测框)
bash start_competition.sh start_websocket:=true

# 临时关掉某些节点(启动参数默认值见 launch 文件)
bash start_competition.sh start_ai:=false        # 不启动阿里云分析
bash start_competition.sh start_usb_yolo:=false  # 不启动 YOLO(调试底盘)
bash start_competition.sh start_qr:=false        # 不启动二维码
bash start_competition.sh start_base:=false      # 不启动底盘
bash start_competition.sh akmcar:=false          # 直驱模式(不走 Ackermann 转换)
```

### 步骤 6:运行中观察与调试

```bash
# 6.1 查看节点拓扑
ros2 node list
rqt_graph

# 6.2 查看关键话题
ros2 topic echo /cmd_vel              # 控制器发出的速度/转向
ros2 topic echo /usb_yolo/perception  # YOLO 检测结果
ros2 topic echo /sign                 # QR 解码文本
ros2 topic echo /image_ai             # 阿里云图像描述
ros2 topic echo /person_trigger       # 人形触发信号
ros2 topic echo /obstacle_scan        # 超声波扫描数据(angle_deg + distance_mm)
ros2 topic echo /odom_combined        # EKF 融合里程计

# 6.3 查看话题发布频率
ros2 topic hz /cmd_vel
ros2 topic hz /usb_yolo/perception

# 6.4 单独运行某个节点(调试用)
ros2 run origincar_auto_controller auto_controller
ros2 run aliyun_image_analyzer image_analyzer
ros2 run qr_decoder qr_decoder
```

### 步骤 7:WebSocket 可视化(可选)

```bash
bash start_competition.sh start_websocket:=true
```

启动后会开启两个 WebSocket 通道:通道 0 显示原始摄像头画面(`only_show_image=True`),通道 1 显示带 YOLO 检测框的画面。用浏览器访问设备 IP 对应的 WebSocket 端口即可查看。

### 步骤 8:单独测试各子系统

```bash
# 8.1 仅测底盘(串口 + Ackermann 转换)
ros2 launch competition_bringup base_only.launch.py

# 8.2 仅测 YOLO 感知(含 USB 摄像头 + WebSocket)
ros2 launch racing_obstacle_detection_yolo racing_obstacle_detection_yolo.launch.py

# 8.3 手动发一个速度命令测底盘
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"

# 8.4 停车
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

# 8.5 测超声波+舵机(先手动 export PWM 通道,重启后必做)
echo 0 > /sys/class/pwm/pwmchip2/export 2>/dev/null || true
ros2 run ultrasonic_servo_avoidance obstacle_scan --ros-args \
  --params-file /userdata/dev_ws/config/competition.yaml --log-level info
# 另一终端:ros2 topic echo /obstacle_scan
# 期望:舵机在 -60°~+60° 之间扫动,手挡传感器时 distance_mm 显示距离,移开时回到 0

# 8.6 舵机独立调试(不跑 ROS 节点,纯 sysfs 直写 duty_cycle)
#     用于:验证 0° 位置、测试舵机行程、机械校准摇臂
#     前提:PWM 通道已 export(重启后第一次必做)
echo 0 > /sys/class/pwm/pwmchip2/export 2>/dev/null || true
echo 20000000 > /sys/class/pwm/pwmchip2/pwm0/period   # 周期 20ms = 50Hz
echo 1 > /sys/class/pwm/pwmchip2/pwm0/enable            # 使能

# 配置范围 -30°~+30°(步进 15°),脉宽 1000000~2000000ns
# 角度 → 脉宽公式: pulse = 500000 + (angle + 60) / 120 * 2000000
echo 1000000 > /sys/class/pwm/pwmchip2/pwm0/duty_cycle   # -30° (最左)
echo 1250000 > /sys/class/pwm/pwmchip2/pwm0/duty_cycle   # -15°
echo 1500000 > /sys/class/pwm/pwmchip2/pwm0/duty_cycle   #   0° (正前方/中心)
echo 1750000 > /sys/class/pwm/pwmchip2/pwm0/duty_cycle   # +15°
echo 2000000 > /sys/class/pwm/pwmchip2/pwm0/duty_cycle   # +30° (最右)
# 注:舵机物理可转 ±60°(duty_cycle 500000/2500000),但超出配置范围

# 任意角度算脉宽(改 angle 值即可)
python3 -c "
angle=45  # 改成想要的角度
min_a,max_a=-60,60
min_p,max_p=500000,2500000
pulse=int(min_p+(angle-min_a)/(max_a-min_a)*(max_p-min_p))
print(f'echo {pulse} > /sys/class/pwm/pwmchip2/pwm0/duty_cycle')
"

# 测完关闭 PWM(舵机松开)
echo 0 > /sys/class/pwm/pwmchip2/pwm0/duty_cycle
echo 0 > /sys/class/pwm/pwmchip2/pwm0/enable
```

### 步骤 9:切换 YOLO 模型

```bash
# 9.1 编辑模型配置
vi src/racing_obstacle_detection_yolo/config/smart_medical_usb_yolo.json
# 改 model_file 指向新 .bin,model_type 与 class_num 对应

# 9.2 或在 launch 时覆盖参数
ros2 run racing_obstacle_detection_yolo racing_obstacle_detection_yolo \
  --ros-args -p config_file:=/path/to/other.json

# 9.3 改完 C++ 需重新编译
colcon build --packages-select racing_obstacle_detection_yolo
source install/setup.bash
```

### 步骤 10:停机

- `Ctrl+C` 终止 launch;控制器节点退出时会自动发 `Twist{0,0}` 停车。
- 紧急停车:`ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`。

---

## 常见问题速查

| 现象 | 排查方向 |
|------|----------|
| 启动报 `install/setup.bash not found` | 未编译,先 `colcon build`。 |
| 底盘不动 | 确认 `/dev/ttyACM0` 存在、权限足够;`akmcar:=true` 时需 `/ackermann_cmd` 有数据。 |
| 巡线偏左/右压线 | 调 `line_center_offset_px`(正值右偏,负值左偏)。 |
| 扫码后不掉头 | 确认 `/sign` 有文本;`enable_qr_backout` 是否为 true。 |
| 阿里云分析无响应 | `DASHSCOPE_API_KEY` 是否设置;触发节流 `min_interval_sec`;`/person_trigger` 是否有信号。 |
| YOLO 无输出 | `smart_medical_usb_yolo.json` 中 `model_file` 路径是否存在;摄像头 `/image` 是否有数据。 |
| EKF 报无 odom | 底盘串口是否正常;`/imu/data_raw` 是否发布。 |
| `FileNotFoundError: /sys/class/pwm/pwmchip2/pwm0/period` | PWM 通道未 export | `echo 0 > /sys/class/pwm/pwmchip2/export` |
| 节点起来但舵机不动 | `settle_ms` 太小或舵机没独立供电 | yaml 里 `settle_ms: 500`;检查舵机 5V 电源 |
| `distance_mm` 全为 0 | 超声波接线/供电问题 | 检查 Trig=pin16、Echo=pin18、VCC=5V |
| 没有 `/obstacle_scan` 数据 | ultrasonic 节点未启动 | 确认 `start_ultrasonic_servo:=true`(默认就是) |
