## Directory

```text
competition/
  config/
    competition.yaml          # Common parameters
  src/
    3rdparty/
      ackermann_msgs-ros2/
      serial_ros2/
      utils/
    origincar_auto_controller/
    competition_bringup/
    origincar_base/
    origincar_bringup/
    origincar_msg/
    racing_obstacle_detection_yolo/
    qr_decoder/
    aliyun_image_analyzer/
```

## Commands
```bash
sudo nmcli device wifi rescan        # Scan WiFi networks
sudo nmcli device wifi list          # List found WiFi networks
sudo wifi_connect "PS-Mirco5G"  "asdfghjkl"   # Connect to a specific WiFi network



Install QR code recognition library:

sudo apt install -y zbar-tools libzbar0 libzbar-dev


# One-click mirror source switch
wget http://fishros.com/install -O fishros && . fishros

colcon build --packages-select <package_name>     # Build a specific package only
colcon build                                       # Build all packages
source install/setup.bash                          # Reload environment variables

```


## Tuning

Common parameters are located in the root directory:

```bash
config/competition.yaml
```


## Build

```bash
cd /userdata/dev_ws/competition
colcon build
source install/setup.bash
```

## Launch

It is recommended to launch using the root directory script, which reads `config/competition.yaml` and passes it to the launch file:

```bash
bash start_competition.sh
```

Specify a different configuration file:

```bash
bash start_competition.sh --config config/competition.yaml
```

Enable websocket visualization:

```bash
bash start_competition.sh start_websocket:=true
```
