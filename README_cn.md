# rdkx5-ros2-car
基于地瓜派的ROS2自动定位与导航智能守护机器人，能够实现激光雷达SLAM建图、自主定位、路径规划和自主导航等功能。
****
## 📖 项目简介

这是一个基于 **ROS2** 的自主导航智能守护机器人项目，采用地瓜派作为主控平台，结合STM32单片机进行底层硬件控制。能够实现激光雷达SLAM建图、自主定位、路径规划和自主导航等功能。   

## 📁 项目结构

```
├── workspace/
│   ├── rdk_ws/       # 地瓜派工作空间
│   │
│   └── vmware_ws/     # 导航建图空间
│   │
│   └── cam/     # 相机空间
│   │
│   └── sensevoice_ros2/# 语音空间
└── README.md
```


## 开发环境


- **地瓜派派**中USB设备号固定别名：

    第一步：
        # 停止并禁用该服务
        sudo systemctl stop brltty
        sudo systemctl disable brltty
        # 彻底移除（如果你不需要盲文支持）
        sudo apt remove brltty
    第二步：
        # 查看USB转TTL的ID
        lsusb
        # 输出示例：
        Bus 001 Device 034: ID 1a86:7523 QinHeng Electronics CH340 serial converter
        Bus 001 Device 056: ID 10c4:ea60 Silicon Labs CP210x UART Bridge
        Bus 001 Device 058: ID 303a:1001 Espressif USB JTAG/serial debug unit
        # 创建并编写规则文件
        # 激光雷达固定别名
        sudo touch /etc/udev/rules.d/laser_scan.rules
        sudo nano /etc/udev/rules.d/laser_scan.rules
        
        # 修改以下内容中的"1a86"和"7523"为实际的USB设备ID并复制到文件中保存
        KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0777", SYMLINK+="laser_scan"
        
        # stm32固定别名
        sudo touch /etc/udev/rules.d/stm32_dev.rules
        sudo nano /etc/udev/rules.d/stm32_dev.rules
        
        # 修改以下内容中的"1a86"和"7523"为实际的USB设备ID并复制到文件中保存
        KERNEL=="ttyUSB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE:="0777", SYMLINK+="stm32_dev"
        
        # esp32固定别名
        sudo touch /etc/udev/rules.d/esp32_dev.rules
        sudo nano /etc/udev/rules.d/esp32_dev.rules
        
        # 修改以下内容中的"303a"和"1001"为实际的USB设备ID并复制到文件中保存
        KERNEL=="ttyACM*", ATTRS{idVendor}=="303a", ATTRS{idProduct}=="1001", MODE:="0777", SYMLINK+="esp32_dev"
        
        # 重新加载和应用规则
        sudo udevadm control --reload-rules
        sudo udevadm trigger
        
        # 检查别名是否生效
        ls -l /dev/ | grep laser_scan
        ls -l /dev/ | grep stm32_dev
        ls -l /dev/ | grep esp32_dev
        
        lrwxrwxrwx  1 root root           7 Jun 30 11:18 esp32_dev -> ttyACM0
        lrwxrwxrwx  1 root root           7 Jun 30 11:18 laser_scan -> ttyUSB0
        lrwxrwxrwx  1 root root           7 Jun 30 11:18 stm32_dev -> ttyUSB1
    ```
## 🎮 使用说明

### 启动底盘和雷达

- 虚拟机中远程访问终端运行：

    ```bash 
    . install/setup.bash
    ros2 launch car_pkg car_base.launch.py
    ```

### 建图/导航

    ```bash
    . install/setup.bash
    ros2 launch car_pkg real_car_mapping.launch.py
    ros2 launch car_pkg real_car_nav.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
    ```

### 姿态检测

    ```bash
    # 配置tros.b环境
    source /opt/tros/humble/setup.bash
     # 从tros.b的安装路径中拷贝出运行示例需要的配置文件。
    cp -r /opt/tros/${TROS_DISTRO}/lib/mono2d_body_detection/config/ .
    # 配置MIPI摄像头
    export CAM_TYPE=mipi
    # 启动launch文件
    ros2 launch mono2d_body_detection mono2d_body_detection.launch.py
    ```

### 语音识别
    ```bash
    cd ~/ros2/workspace/sensevoice_ros2
    colcon build --packages-select sensevoice_ros2
    source /opt/tros/humble/setup.bash
    ros2 launch sensevoice_ros2 sensevoice_ros2.launch.py \
        audio_asr_model:="sense-voice-small-fp16.gguf" \
        language:="zh" \
        micphone_name:="plughw:0,0" \
        publish_result:=1 \
        publish_full_text:=1
    ```

## 📧 联系方式

- 🐧：3158803200 、2696948241


Eternal youth, endless passion!!!

