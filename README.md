# ROS 2 4-DOF Robotic Arm: URDF, Gazebo Simulation & Servo Hardware Control

| Name | ID |
| :--- | :--- |
| Mohamed Alaaeldin Megahed | 9591 |
| Yousef Mohamed Shaban | 9579 |

A complete **ROS 2 Jazzy** project modelling a 4-DOF robotic arm in URDF, simulating and visualizing it simultaneously in **Gazebo (`gz sim`)** and **RViz2**, controlling it with `trajectory_msgs/msg/JointTrajectory` messages, and driving physical PWM servo motors through a microcontroller over USB serial.

---

## System Architecture

```text
  ┌─────────────────────────┐
  │ arm_gui (Tkinter GUI)   │  or  trajectory_publisher / ros2 topic pub
  └───────────┬─────────────┘
              │  trajectory_msgs/msg/JointTrajectory
              ▼
  /arm_controller/joint_trajectory
       │                                    │
       ▼                                    ▼
┌─────────────────────┐          ┌────────────────────────┐
│  trajectory_to_gz   │          │     serial_bridge      │
│ (50 Hz interpolator)│          │ (20 Hz rad → 0..180°)  │
└──────────┬──────────┘          └───────────┬────────────┘
           │ /arm/joint{1..4}/cmd_pos        │ USB Serial (115200 8N1)
           ▼                                 │ S,<j1>,<j2>,<j3>,<j4>\n
┌─────────────────────┐                      ▼
│    ros_gz_bridge    │          ┌────────────────────────┐
└────┬───────────▲────┘          │ Microcontroller        │
     │           │               │ (Arduino / ESP32 /     │
     ▼           │               │  Raspberry Pi Pico)    │
┌────────────────┴────┐          └───────────┬────────────┘
│   Gazebo (gz sim)   │                      │ 50 Hz PWM
│ JointPositionCtrl + │                      ▼
│ JointStatePublisher │          ┌────────────────────────┐
└─────────────────────┘          │  Physical Servo Motors │
                 │               └────────────────────────┘
                 │ /joint_states (via ros_gz_bridge)
                 ▼
┌─────────────────────┐          ┌────────────────────────┐
│robot_state_publisher├─────────►│         RViz2          │
└─────────────────────┘   /tf    │ (Fixed Frame:base_link)│
                                 └────────────────────────┘
```

One command published on `/arm_controller/joint_trajectory` moves the arm in **Gazebo**, **RViz2**, and the **real servo motors** at the same time.

---

## Arm Model & Dimensions

Kinematic chain:

```text
world → (world_to_base [fixed]) → base_link → joint1 → L1 → joint2 → L2 → joint3 → L3 → joint4 → end_effector
```

| Link | Dimension | Shape | Mass | Description |
| :--- | :--- | :--- | :--- | :--- |
| `base_link` | **8 cm** (0.08 m) height | Box (`0.10 × 0.10 × 0.08 m`) | 1.00 kg | Base block resting on the working plane (`z = 0`) |
| `L1` | **12 cm** (0.12 m) height | Cylinder (`r = 0.024 m, h = 0.12 m`) | 0.35 kg | Turret column rotated by `joint1` |
| `L2` | **15 cm** (0.15 m) length | Box (`0.036 × 0.036 × 0.15 m`) | 0.25 kg | Lower arm connecting `L1` to `L3` |
| `L3` | **9 cm** (0.09 m) length | Box (`0.030 × 0.030 × 0.09 m`) | 0.15 kg | Upper arm leading to the end effector |
| `end_effector` | **6 cm** (0.06 m) length | Two-finger gripper (`0.024 × 0.044 × 0.06 m`) | 0.08 kg | Gripper from `joint4` to tip |

| Joint | Type | Parent → Child | Axis | Limits (rad) | Servo Mapping |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `joint1` | `revolute` | `base_link → L1` | Z (`0 0 1`) | `[-1.5708, +1.5708]` | Servo 1 (Base yaw) |
| `joint2` | `revolute` | `L1 → L2` | Y (`0 1 0`) | `[-1.5708, +1.5708]` | Servo 2 (Shoulder pitch) |
| `joint3` | `revolute` | `L2 → L3` | Y (`0 1 0`) | `[-1.5708, +1.5708]` | Servo 3 (Elbow pitch) |
| `joint4` | `revolute` | `L3 → end_effector` | Y (`0 1 0`) | `[-1.5708, +1.5708]` | Servo 4 (Wrist pitch) |

Every physical link defines `<visual>`, `<collision>`, and physically consistent `<inertial>` tags.

---

## Repository Structure

```text
ros2_robotic_arm/
├── README.md
├── firmware/
│   ├── arduino_servo_controller/arduino_servo_controller.ino   # Arduino Uno / Nano (Primary)
│   ├── esp32_servo_controller/esp32_servo_controller.ino       # ESP32 (Bonus, LEDC PWM)
│   └── pico_servo_controller/main.py                           # Raspberry Pi Pico (Bonus, MicroPython)
└── src/
    ├── arm_description/        # URDF model, RViz2 config, display launch
    ├── arm_simulation/         # Gazebo world SDF, ros_gz_bridge YAML, sim & full-pipeline launch files
    ├── arm_controller/         # Trajectory-to-Gazebo bridge, Python publisher node, Tkinter slider GUI
    └── arm_hardware_bridge/    # ROS 2 -> microcontroller USB serial bridge node & protocol unit tests
```

---

## Dependencies

Target environment: **Ubuntu 24.04** with **ROS 2 Jazzy** and **Gazebo (`gz sim`)**.

Install required packages:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2 \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  python3-colcon-common-extensions \
  python3-serial \
  python3-tk \
  python3-pytest
```

If using a USB microcontroller on Linux, grant your user serial port access (log out and back in after running):

```bash
sudo usermod -aG dialout $USER
```

---

## Build Instructions

```bash
git clone https://github.com/mohamedsorour12/ros2-lab2.git ros2_robotic_arm
cd ros2_robotic_arm

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## Running the Project

Always source ROS 2 and the workspace in every new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

### 1. Inspect the URDF in RViz2 Only

```bash
ros2 launch arm_description display.launch.py
```

Opens RViz2 with `Fixed Frame: base_link`, `RobotModel`, `TF`, and `joint_state_publisher_gui` sliders.

### 2. Launch Gazebo (`gz sim`) + RViz2 Together

```bash
ros2 launch arm_simulation gazebo.launch.py
```

This launches:
- Gazebo (`gz sim`) with `worlds/arm_world.sdf`
- Spawns `robotic_arm.urdf` onto the working plane
- `ros_gz_bridge` bridging `/clock`, `/joint_states` (Gazebo → ROS 2), and `/arm/joint{1..4}/cmd_pos` (ROS 2 → Gazebo)
- `robot_state_publisher` and `rviz2` (automatically synced to Gazebo's `/joint_states`)
- `trajectory_to_gz` subscribing to `/arm_controller/joint_trajectory`

### 3. Command the Arm via the Python Publisher Node

In a second terminal:

```bash
# Continuous multi-waypoint demo sequence
ros2 run arm_controller trajectory_publisher

# Or publish a single target pose and exit
ros2 run arm_controller trajectory_publisher --ros-args \
  -p mode:=single \
  -p positions:="[1.0, 0.5, -0.4, 0.3]" \
  -p duration:=2.0
```

You can also publish directly from the CLI (partial `joint_names` lists are supported):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{
  joint_names: ['joint1', 'joint2'],
  points: [{positions: [1.0, 0.5], time_from_start: {sec: 2, nanosec: 0}}]
}"
```

Both **Gazebo** and **RViz2** move smoothly together in response to the single message.

### 4. Run the Hardware Bridge Node

First upload the firmware (see [Hardware Communication](#hardware-communication) below), then run:

```bash
# Live microcontroller over USB serial (adjust serial_port as needed: /dev/ttyACM0 or /dev/ttyUSB0)
ros2 run arm_hardware_bridge serial_bridge --ros-args \
  -p serial_port:=/dev/ttyACM0 \
  -p baud_rate:=115200

# Dry-run mode (test without hardware connected; logs outgoing serial frames)
ros2 run arm_hardware_bridge serial_bridge --ros-args -p dry_run:=true
```

### 5. Full Pipeline Demo (GUI → Gazebo + RViz2 + Real Servos)

Launch everything in one command:

```bash
# Simulation + RViz2 + Slider GUI + Real Hardware
ros2 launch arm_simulation full_pipeline.launch.py \
  launch_hardware:=true \
  serial_port:=/dev/ttyACM0

# Or simulation + RViz2 + Slider GUI + Dry-Run Hardware Bridge
ros2 launch arm_simulation full_pipeline.launch.py \
  launch_hardware:=true \
  dry_run:=true
```

Or run the slider GUI standalone in a separate terminal:

```bash
ros2 run arm_controller arm_gui
```

Moving any slider or clicking a preset button publishes a `JointTrajectory` on `/arm_controller/joint_trajectory` that simultaneously drives **Gazebo**, **RViz2**, and the **real servo motors**.

---

## Hardware Communication

### Chosen Transport & Message Format

- **Transport:** USB Serial via `pyserial` (`115200` baud, 8 data bits, no parity, 1 stop bit — `8N1`).
  - Chosen for universal cross-board compatibility (Arduino, ESP32, Raspberry Pi Pico), deterministic low latency, and zero network configuration.
- **Message Format:** Newline-terminated ASCII CSV frame prefixed with `S,`:

  ```text
  S,<servo1_deg>,<servo2_deg>,<servo3_deg>,<servo4_deg>\n
  ```

  - Example: `S,147,119,90,90\n`
  - Every value is an integer clamped to `[0, 180]` degrees before transmission.
  - The microcontroller validates the `S,` header and integer tokens, clamps values defensively to `[0, 180]`, updates the servo PWM outputs, and replies `OK,<j1>,<j2>,<j3>,<j4>\n`.
  - Frames with 2 angles (`S,<j1>,<j2>\n`) are also accepted when testing manually in the Serial Monitor.

- **Angle Conversion & Clamping:**
  - Each URDF joint ranges over `[-π/2, +π/2]` radians with `0.0 rad` as the neutral pose.
  - Conversion formula:

    $$\theta_{\text{servo}} = \operatorname{clamp}\!\Big(\operatorname{round}\big(90.0 + \operatorname{deg}(\theta_{\text{rad}})\big),\; 0,\; 180\Big)$$

  - Per-joint offsets (`zero_offsets_deg`) and direction inversion (`invert_joints`) can be customized via ROS 2 parameters on `serial_bridge`.

### Wiring & Pin Mapping

> **Power Note:** Power the servos from an external **5 V** supply rated for the servo stall current (e.g. 5 V / 2 A+ for 2–4 servos). Always connect the **external supply GND** and the **microcontroller GND** together (common ground).

#### Primary Target: Arduino Uno / Nano (`firmware/arduino_servo_controller/arduino_servo_controller.ino`)

Upload directly from the Arduino IDE (uses only the built-in `Servo.h` library).

| Board Pin | Connects To | Joint | Required |
| :--- | :--- | :--- | :--- |
| **D9** | Servo 1 signal wire (Base rotation) | `joint1` | Yes |
| **D10** | Servo 2 signal wire (Shoulder / L2 pitch) | `joint2` | Yes |
| **D11** | Servo 3 signal wire (Elbow / L3 pitch) | `joint3` | Optional |
| **D6** | Servo 4 signal wire (Wrist / Gripper pitch) | `joint4` | Optional |
| **GND** | Common ground with external 5 V servo power supply | — | Yes |

#### Alternative Board: ESP32 (`firmware/esp32_servo_controller/esp32_servo_controller.ino`)

Uses built-in LEDC 50 Hz hardware PWM (no external libraries required).

| Board Pin | Connects To | Joint |
| :--- | :--- | :--- |
| **GPIO 13** | Servo 1 signal wire (Base rotation) | `joint1` |
| **GPIO 12** | Servo 2 signal wire (Shoulder / L2 pitch) | `joint2` |
| **GPIO 14** | Servo 3 signal wire (Elbow / L3 pitch) | `joint3` |
| **GPIO 27** | Servo 4 signal wire (Wrist / Gripper pitch) | `joint4` |
| **GND** | Common ground with external 5 V servo power supply | — |

#### Alternative Board: Raspberry Pi Pico (`firmware/pico_servo_controller/main.py`)

Copy `main.py` to a Pico running MicroPython (50 Hz `machine.PWM`).

| Board Pin | Connects To | Joint |
| :--- | :--- | :--- |
| **GP2** | Servo 1 signal wire (Base rotation) | `joint1` |
| **GP3** | Servo 2 signal wire (Shoulder / L2 pitch) | `joint2` |
| **GP4** | Servo 3 signal wire (Elbow / L3 pitch) | `joint3` |
| **GP5** | Servo 4 signal wire (Wrist / Gripper pitch) | `joint4` |
| **GND** | Common ground with external 5 V servo power supply | — |

---

## Running Tests

Run the unit tests for trajectory interpolation and the hardware bridge protocol:

```bash
colcon test --packages-select arm_controller arm_hardware_bridge
colcon test-result --verbose
```

Or run directly with `pytest`:

```bash
PYTHONPATH=src/arm_controller:src/arm_hardware_bridge pytest src/arm_controller/test src/arm_hardware_bridge/test
```
