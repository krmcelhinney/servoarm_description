# ServoArm Description

ROS 2 Jazzy 6-DOF Servo Arm package for Raspberry Pi with MoveIt 2 support.

## Overview

This package provides a complete solution for controlling a 6-DOF servo arm using ROS 2 on Raspberry Pi. It includes:

- **URDF/Xacro** model with accurate kinematics and dynamics
- **PCA9685 I2C** servo controller support (MG996R, SG90, DS3218)
- **MoveIt 2** integration for motion planning
- **ROS 2 Control** hardware interface
- **Launch files** for various configurations

## Hardware Requirements

- Raspberry Pi 4 (recommended) or Pi 3
- PCA9685 16-channel PWM driver board
- 6x MG996R or similar servos (joints 1-5 + gripper)
- 5V power supply for servos (separate from Pi)
- I2C enabled on Raspberry Pi

### Wiring Diagram

```
Raspberry Pi        PCA9685
-----------         -------
GPIO 2 (SDA) -----> SDA
GPIO 3 (SCL) -----> SCL
3.3V -----> VCC
GND -----> GND

Servo Channels:
Channel 0: Joint 1 (Base rotation)
Channel 1: Joint 2 (Shoulder pitch)
Channel 2: Joint 3 (Elbow pitch)
Channel 3: Joint 4 (Wrist pitch)
Channel 4: Joint 5 (Wrist roll)
Channel 5: Gripper
```

## Installation

### Prerequisites

```bash
# Install ROS 2 Jazzy
sudo apt install ros-jazzy-desktop

# Install dependencies
sudo apt install ros-jazzy-moveit ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers ros-jazzy-xacro \
    ros-jazzy-joint-state-publisher-gui python3-smbus2
```

### Build Package

```bash
# Create workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Clone this package
git clone <repository_url> servoarm_description

# Build
cd ~/ros2_ws
colcon build --packages-select servoarm_description
source install/setup.bash
```

### Enable I2C on Raspberry Pi

```bash
sudo raspi-config
# Interface Options -> I2C -> Enable

# Verify I2C
i2cdetect -y 1
# Should show 0x40 (PCA9685 default address)
```

## Usage

### 1. Visualization Only (No Hardware)

```bash
ros2 launch servoarm_description display.launch.py
```

Use the joint state publisher GUI to move the robot model.

### 2. MoveIt 2 Motion Planning

```bash
ros2 launch servoarm_description moveit.launch.py
```

Use the MoveIt plugin in RViz to plan and execute motions.

### 3. Real Hardware (Raspberry Pi)

```bash
# Simulation mode (no hardware)
ros2 launch servoarm_description robot.launch.py simulation_mode:=true

# Real hardware
ros2 launch servoarm_description robot.launch.py simulation_mode:=false
```

### 4. ROS 2 Control Bringup

```bash
ros2 launch servoarm_description bringup.launch.py use_fake_hardware:=true
```

## Robot Description

### Joints

| Joint | Type | Range | Description |
|-------|------|-------|-------------|
| joint_1 | Revolute | ±150° | Base rotation (yaw) |
| joint_2 | Revolute | ±90° | Shoulder pitch |
| joint_3 | Revolute | ±135° | Elbow pitch |
| joint_4 | Revolute | ±90° | Wrist pitch |
| joint_5 | Revolute | ±180° | Wrist roll |
| gripper | Prismatic | 0-40mm | Parallel gripper |

### Link Lengths

- Base height: 50mm
- Shoulder: 80mm
- Upper arm: 100mm
- Forearm: 100mm
- Wrist: 50mm
- Gripper: 60mm

### Workspace

- Reach: ~280mm
- Height: ~380mm

## ROS 2 Topics

### Published

- `/joint_states` (sensor_msgs/JointState) - Current joint positions
- `/robot_description` (std_msgs/String) - URDF robot description

### Subscribed

- `/arm_controller/joint_trajectory` (trajectory_msgs/JointTrajectory)
- `/arm_controller/commands` (std_msgs/Float64MultiArray)
- `/arm_controller/pose_command` (geometry_msgs/PoseStamped)
- `/gripper_controller/open` (std_msgs/Bool)

## Configuration

### Servo Calibration

Edit `servoarm_description/servo_hardware.py` to adjust servo configurations:

```python
ServoConfig(
    channel=0,
    min_pulse_us=500,    # Minimum pulse width
    max_pulse_us=2500,   # Maximum pulse width
    min_angle_rad=-2.617,
    max_angle_rad=2.617,
    inverted=False,      # Reverse direction
    offset_rad=0.0       # Calibration offset
)
```

### MoveIt Configuration

- Kinematics: `config/moveit/kinematics.yaml`
- Joint limits: `config/moveit/joint_limits.yaml`
- Planning: `config/moveit/ompl_planning.yaml`
- Controllers: `config/moveit/controllers.yaml`

## Troubleshooting

### I2C Connection Issues

```bash
# Check I2C devices
i2cdetect -y 1

# Check permissions
sudo chmod 666 /dev/i2c-1
# Or add user to i2c group
sudo usermod -aG i2c $USER
```

### Servo Not Moving

1. Check power supply (servos need 5V, 2A minimum)
2. Verify I2C address (default 0x40)
3. Check channel assignments in configuration

### MoveIt Planning Failures

1. Ensure robot is not in self-collision
2. Check joint limits in URDF match SRDF
3. Try different planners (RRTConnect, PRM, etc.)

## File Structure

```
servoarm_description/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   ├── servoarm.srdf
│   ├── ros2_controllers.yaml
│   └── moveit/
│       ├── controllers.yaml
│       ├── joint_limits.yaml
│       ├── kinematics.yaml
│       ├── moveit.yaml
│       └── ompl_planning.yaml
├── launch/
│   ├── bringup.launch.py
│   ├── display.launch.py
│   ├── moveit.launch.py
│   └── robot.launch.py
├── rviz/
│   ├── display.rviz
│   ├── moveit.rviz
│   └── robot.rviz
├── scripts/
│   ├── arm_controller_node.py
│   ├── joint_state_publisher_node.py
│   └── servo_driver_node.py
├── servoarm_description/
│   ├── __init__.py
│   └── servo_hardware.py
└── urdf/
    └── servoarm.urdf.xacro
```

## License

MIT License

## Contributing

Pull requests welcome. For major changes, please open an issue first.
