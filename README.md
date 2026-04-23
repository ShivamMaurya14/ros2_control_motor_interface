<h1 align="center">🤖 ROS 2 Control: Dual-Mode Motor Interface</h1>

<p align="center">
  <strong>A high-performance `ros2_control` hardware interface for custom robotics, bridging ROS 2 to microcontrollers (STM32 & Arduino).</strong>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Jazzy%20%7C%20Humble-22314E?logo=ros" alt="ROS 2 Compatible">
  <img src="https://img.shields.io/badge/Hardware-STM32%20%7C%20Arduino-00979D?logo=stmicroelectronics" alt="Hardware Support">
  <img src="https://img.shields.io/badge/License-MIT-green.svg" alt="License">
</p>

---

## 📖 Overview

This project provides a robust bridge between ROS 2 and physical actuators, optimized for low-latency control loops. Unlike standard `ros2_control` implementations that enforce a single protocol, this package uniquely supports **two distinct communication architectures**:

1. **Direct UART (Custom Binary Protocol)**: Minimal overhead, best for ultra-high-speed loops (>1kHz).
2. **Micro-ROS (Native ROS 2)**: Standardized plug-and-play communication using standard ROS messages.

It provides a full pipeline from firmware templates (STM32, Arduino) to the `ros2_control` `SystemInterface` plugin and the ROS 2 launch system, including a mock hardware simulation mode.

---

## ✨ Features

- **Dual-Mode Communicators:** Choose between high-bandwidth binary UART or native Micro-ROS.
- **`ros2_control` Native:** Implements `motor_controller/Stm32Interface` supporting position, velocity, and effort interfaces.
- **Simulation Ready:** Seamless toggling between mock hardware (`GenericSystem`) and real physical microcontrollers.
- **Firmware Templates:** Ready-to-go snippets for STM32 and Arduino, demonstrating real-time motor/encoder loops.
- **Rviz & URDF Integration:** Out-of-the-box Xacro URDF config with RViz visualizers.

---

## 🏗️ Getting Started

### 📋 Prerequisites

To run this package, you will need a modern ROS 2 installation:

- **ROS 2** (Humble or Jazzy is recommended)
- **`ros2_control` and `ros2_controllers`** packages
- **Colcon** build tools

Install dependencies:
```bash
sudo apt update
sudo apt install ros-${ROS_DISTRO}-ros2-control ros-${ROS_DISTRO}-ros2-controllers ros-${ROS_DISTRO}-xacro ros-${ROS_DISTRO}-hardware-interface -y
```

### 🚀 Installation

Clone and build the package in your ROS 2 workspace:

```bash
cd ~/ros2_ws/src
git clone https://github.com/shivammaurya14/ros2_control_motor_interface.git
cd ~/ros2_ws

# Optional: Install extra dependencies based on package.xml
rosdep install --from-paths src --ignore-src -r -y

# Build the workspace
colcon build --packages-select motor_controller
source install/setup.bash
```

---

## 💻 Usage

### 1. Launching the Hardware Interface (ROS 2 Control Stack)

You can launch the complete hardware stack (Controller Manager, Robot State Publisher, RViz, and required controllers).

**To run with physical hardware (via UART):**
```bash
ros2 launch motor_controller motor.launch.py use_mock_hardware:=false
```
*Note: This expects the microcontroller to be flashed and connected on `/dev/ttyACM0`.*

**To run with mock hardware (Simulation mode):**
```bash
ros2 launch motor_controller motor.launch.py use_mock_hardware:=true
```

### 2. Launching the Communicator Node

Once the main stack is up, you need a bridge to talk to the hardware. The package ships with a dedicated launch file to easily select the connection mode.

**UART Mode (Custom Protocol):**
```bash
ros2 launch motor_controller communicator.launch.py mode:=uart device:=/dev/ttyACM0 baud_rate:=115200
```

**Micro-ROS Mode:**
*(Requires micro-ROS Agent running. See below)*
```bash
ros2 launch motor_controller communicator.launch.py mode:=microros
```

---

## 🔗 Architecture Selection Guide

| Feature | **Direct UART (Custom Binary)** | **Micro-ROS (Native ROS 2)** |
| :--- | :--- | :--- |
| **Overhead** | Minimal (Raw Binary Packets) | Moderate (XRCE-DDS Serialization) |
| **Complexity** | High (Requires manual packet parsing) | Low (Uses standard rclcpp APIs) |
| **Flexibility**| Hard to add new sensors/topics | Easy to add unlimited topics/services |
| **Performance**| Best for **>1kHz** high-speed loops | Best for standard **100Hz-500Hz** loops |
| **Debugging**  | Serial monitors / Logic Analyzers | `ros2 topic echo`, `rqt_plot`, `rviz` |

### 🛠️ Method A: Direct UART (Custom Protocol)
The PC and Microcontroller exchange packed binary packets via DMA-enabled UART. This guarantees deterministic latency for the absolute maximum control frequency. 

**Packet Definition:**
* **PC → MCU (Command):** `[0xAA, Mode_uint8, TargetPos_f32, TargetVel_f32, TargetEff_f32, CRC8]`
* **MCU → PC (State):** `[0xBB, ParamPos_f32, ParamVel_f32, ParamEff_f32, CRC8]`

### 🛰️ Method B: Micro-ROS
Micro-ROS brings ROS 2 nodes directly onto the MCU. The firmware publishes to `/joint_states` and subscribes to `/motor_command`.

Run the Micro-ROS Agent using Docker to handle the bridge:
```bash
docker run -it --rm -v /dev:/dev --privileged --net=host microros/micro-ros-agent:jazzy serial --dev /dev/ttyACM0 -b 115200
```

---

## 🔧 Microcontroller Firmware Integration

To implement this interface for **any** BLDC motor or encoder, locate our boilerplate code in the `MicroControllers/` directory:

*   **STM32 (C++)**: `MicroControllers/STM32/`
*   **Arduino (C++)**: `MicroControllers/Arduino/`

### Hardware Requirements & Best Practices:
1. **MCU**: STM32 (F4/H7) or ESP32 are heavily recommended due to math capabilities.
2. **Interrupts**: Ensure a 1kHz or faster hardware timer interrupt to maintain real-time PID loops.
3. **Communications**: Route UART via DMA (Direct Memory Access) to decouple transmission latency from active motor processing.
4. **Encoders**: For continuous positioning, use hardware timer pins configured in "Encoder Mode" to count pulses safely with zero CPU overhead, or use absolute SPI-based magnetic encoders (e.g., AS5048A).

---

## 📄 License
This project is open-sourced under the MIT License. See [LICENSE](LICENSE) for details.

Made with ❤️ by Shivam Maurya
