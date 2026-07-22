## 目录

```text
competition/
  config/
    competition.yaml          # 常用参数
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

## 命令
```bash
sudo nmcli device wifi rescan        # 扫描wifi网络
sudo nmcli device wifi list          # 列出找到的wifi网络
sudo wifi_connect "PS-Mirco5G"  "asdfghjkl"   # 连接某指定的wifi网络



安装二维码识别库：

sudo apt install -y zbar-tools libzbar0 libzbar-dev


//一键换源
wget http://fishros.com/install -O fishros && . fishros

colcon build --packages-select <包名>     //单独编译某一功能包
colcon build							//全部编译
source install/setup.bash				//重新加载环境变量

```


## 调参

常用参数在根目录：

```bash
config/competition.yaml
```


## 编译

```bash
cd /userdata/dev_ws/competition
colcon build
source install/setup.bash
```

## 启动

推荐用根目录脚本启动，脚本会读取 `config/competition.yaml` 并传给 launch：

```bash
bash start_competition.sh
```

指定其它配置文件：

```bash
bash start_competition.sh --config config/competition.yaml
```

打开 websocket 可视化：

```bash
bash start_competition.sh start_websocket:=true
```
