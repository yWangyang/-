# rdkx5-ros2-car

An intelligent patrol robot for autonomous localization and navigation based on the RDK X5 (Horizon Hobot Dev Board). It features LiDAR-based SLAM mapping, autonomous localization, path planning, and autonomous navigation.

---

## 📖 Project Introduction

This is an autonomous navigation intelligent patrol robot project based on **ROS2**. It uses the RDK X5 as the main control platform, combined with an STM32 microcontroller for low-level hardware control. The system is capable of LiDAR-based SLAM mapping, autonomous localization, path planning, and autonomous navigation.

## 📁 Project Structure


```

├── workspace/
│   ├── rdk_ws/           # RDK X5 Workspace (Drivers, Chassis Communication, Sensors)
│   │
│   └── vmware_ws/         # Navigation & Mapping Workspace (SLAM, Nav2, Rviz Visualization)
│   │
│   └── cam/              # Camera Workspace (Image Processing & Computer Vision)
│   │
│   └── sensevoice_ros2/  # Voice Recognition Workspace (AI Audio Processing)
└── README.md

```

## 🛠️ Development Environment

### Persistent USB Device Aliasing on RDK X5

To ensure that the robot hardware components (LiDAR, STM32, ESP32) bind to correct and fixed device nodes every time, follow the steps below to configure `udev` rules:

#### Step 1: Disable and Remove Conflicting Services
Some default services (like `brltty` for braille displays) may conflict with USB-to-TTL serial devices. Disable them using:
```bash
# Stop and disable the brltty service
sudo systemctl stop brltty
sudo systemctl disable brltty

# Completely remove it if braille support is not needed
sudo apt remove brltty

```

#### Step 2: Configure udev Rules

1. **Identify USB Device IDs:**
Connect your devices to the RDK X5 and list them to find their Vendor IDs and Product IDs:
```bash
lsusb

```


*Output Example:*
```text
Bus 001 Device 034: ID 1a86:7523 QinHeng Electronics CH340 serial converter
Bus 001 Device 056: ID 10c4:ea60 Silicon Labs CP210x UART Bridge
Bus 001 Device 058: ID 303a:1001 Espressif USB JTAG/serial debug unit

```


2. **Create and Edit Symlink Rules:**
Create rule files for each hardware component. Replace the hardware IDs in the examples below with your actual IDs if they differ:
* **LiDAR Symlink Rule:**
```bash
sudo touch /etc/udev/rules.d/laser_scan.rules
sudo nano /etc/udev/rules.d/laser_scan.rules

```


Add the following content:
```text
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0777", SYMLINK+="laser_scan"

```


* **STM32 Chassis Symlink Rule:**
```bash
sudo touch /etc/udev/rules.d/stm32_dev.rules
sudo nano /etc/udev/rules.d/stm32_dev.rules

```


Add the following content:
```text
KERNEL=="ttyUSB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE:="0777", SYMLINK+="stm32_dev"

```


* **ESP32 Symlink Rule:**
```bash
sudo touch /etc/udev/rules.d/esp32_dev.rules
sudo nano /etc/udev/rules.d/esp32_dev.rules

```


Add the following content:
```text
KERNEL=="ttyACM*", ATTRS{idVendor}=="303a", ATTRS{idProduct}=="1001", MODE:="0777", SYMLINK+="esp32_dev"

```




3. **Reload and Apply udev Rules:**
```bash
sudo udevadm control --reload-rules
sudo udevadm trigger

```


4. **Verify Symlink Creation:**
Check if the device aliases are mapped correctly:
```bash
ls -l /dev/ | grep -E "laser_scan|stm32_dev|esp32_dev"

```


*Expected Output:*
```text
lrwxrwxrwx  1 root root           7 Jun 30 11:18 esp32_dev -> ttyACM0
lrwxrwxrwx  1 root root           7 Jun 30 11:18 laser_scan -> ttyUSB0
lrwxrwxrwx  1 root root           7 Jun 30 11:18 stm32_dev -> ttyUSB1

```



---

## 🎮 Usage Instructions

### 1. Bringup Chassis and LiDAR

Connect to the robot via remote SSH terminal from your host machine/VMware, source the workspace, and launch the hardware drivers:

```bash
. install/setup.bash
ros2 launch car_pkg car_base.launch.py

```

### 2. Mapping & Navigation

Open a new terminal to start autonomous mapping or navigation tasks:

```bash
. install/setup.bash

# Run SLAM Mapping Node
ros2 launch car_pkg real_car_mapping.launch.py

# Run Navigation2 Stack
ros2 launch car_pkg real_car_nav.launch.py

# Optional: Manual Keyboard Control for Map Construction
ros2 run teleop_twist_keyboard teleop_twist_keyboard

```

### 3. Body Pose Detection

To run deep-learning-based 2D human body pose detection using the RDK X5 hardware-accelerated `tros.b` environment:

```bash
# Source the tros.b environment
source /opt/tros/humble/setup.bash

# Copy the configuration files required for the example to the local directory
cp -r /opt/tros/${TROS_DISTRO}/lib/mono2d_body_detection/config/ .

# Set environment variable to specify MIPI camera
export CAM_TYPE=mipi

# Launch the pose detection nodes
ros2 launch mono2d_body_detection mono2d_body_detection.launch.py

```

### 4. Voice Recognition

For offline, local AI automatic speech recognition (ASR) integrated with ROS2:

```bash
# Navigate to the voice space and build the package
cd ~/ros2/workspace/sensevoice_ros2
colcon build --packages-select sensevoice_ros2

# Source dependencies
source /opt/tros/humble/setup.bash

# Launch SenseVoice ROS2 Node with GGUF model and microphone configurations
ros2 launch sensevoice_ros2 sensevoice_ros2.launch.py \
    audio_asr_model:="sense-voice-small-fp16.gguf" \
    language:="zh" \
    micphone_name:="plughw:0,0" \
    publish_result:=1 \
    publish_full_text:=1

```

---

## 📧 Contact

* **QQ 🐧:** 3158803200

> *Eternal youth, endless passion!!!*
