# ROS 2 4-DOF Robotic Arm: URDF, Gazebo Simulation & Servo Hardware Control

| Name | ID |
| :--- | :--- |
| Mohamed Alaaeldin Megahed | 9591 |
| Yousef Mohamed Shaban | 9579 |

A complete **ROS 2 Jazzy** project modelling a 4-DOF robotic arm in URDF, simulating and visualizing it simultaneously in **Gazebo (`gz sim`)** and **RViz2**, controlling it with `trajectory_msgs/msg/JointTrajectory` messages, and driving **2 physical PWM servo motors** through an **Arduino Nano** over USB serial.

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
           ▼                                 │ S,<j1>,<j2>\n
┌─────────────────────┐                      ▼
│    ros_gz_bridge    │          ┌────────────────────────┐
└────┬───────────▲────┘          │      Arduino Nano      │
     │           │               │    (D9 & D10 PWM)      │
     ▼           │               └───────────┬────────────┘
┌────────────────┴────┐                      │ 50 Hz PWM
│   Gazebo (gz sim)   │                      ▼
│ JointPositionCtrl + │          ┌────────────────────────┐
│ JointStatePublisher │          │    2 Servo Motors      │
└─────────────────────┘          │ (Base + Shoulder/L2)   │
                 │               └────────────────────────┘
                 │ /joint_states (via ros_gz_bridge)
                 ▼
┌─────────────────────┐          ┌────────────────────────┐
│robot_state_publisher├─────────►│         RViz2          │
└─────────────────────┘   /tf    │ (Fixed Frame:base_link)│
                                 └────────────────────────┘
```

One command published on `/arm_controller/joint_trajectory` moves all 4 joints in **Gazebo** and **RViz2** while simultaneously driving the **2 real servo motors** (`joint1` and `joint2`) via the Arduino Nano.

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

| Joint | Type | Parent → Child | Axis | Limits (rad) | Hardware Mapping |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `joint1` | `revolute` | `base_link → L1` | Z (`0 0 1`) | `[-1.5708, +1.5708]` | **Servo 1 — Arduino Nano `D9`** (Base rotation) |
| `joint2` | `revolute` | `L1 → L2` | Y (`0 1 0`) | `[-1.5708, +1.5708]` | **Servo 2 — Arduino Nano `D10`** (Shoulder / L2 pitch) |
| `joint3` | `revolute` | `L2 → L3` | Y (`0 1 0`) | `[-1.5708, +1.5708]` | Simulation only |
| `joint4` | `revolute` | `L3 → end_effector` | Y (`0 1 0`) | `[-1.5708, +1.5708]` | Simulation only |

Every physical link defines `<visual>`, `<collision>`, and physically consistent `<inertial>` tags.

---

## Repository Structure

```text
ros2_robotic_arm/
├── README.md
├── firmware/
│   └── arduino_servo_controller/
│       └── arduino_servo_controller.ino   # Arduino Nano 2-servo firmware (Servo.h)
└── src/
    ├── arm_description/                   # URDF model, RViz2 config, display launch
    ├── arm_simulation/                    # Gazebo world SDF, ros_gz_bridge YAML, sim & full-pipeline launch files
    ├── arm_controller/                    # Trajectory-to-Gazebo bridge, Python publisher node, Tkinter slider GUI
    └── arm_hardware_bridge/               # ROS 2 -> Arduino Nano USB serial bridge node & protocol unit tests
```

---

## Dependencies

Supports both **ROS 2 Jazzy (Ubuntu 24.04 + Gazebo Harmonic)** and **ROS 2 Humble (Ubuntu 22.04 + Gazebo Fortress)** — the launch file detects your ROS 2 / Gazebo version automatically.

Install required packages (uses your active `$ROS_DISTRO`, e.g. `jazzy` or `humble`):

```bash
sudo apt update
sudo apt install -y \
  ros-$ROS_DISTRO-robot-state-publisher \
  ros-$ROS_DISTRO-joint-state-publisher \
  ros-$ROS_DISTRO-joint-state-publisher-gui \
  ros-$ROS_DISTRO-rviz2 \
  ros-$ROS_DISTRO-ros-gz \
  ros-$ROS_DISTRO-ros-gz-sim \
  ros-$ROS_DISTRO-ros-gz-bridge \
  python3-colcon-common-extensions \
  python3-serial \
  python3-tk \
  python3-pytest
```

Grant your Linux user access to the Arduino Nano USB serial port (log out and back in after running):

```bash
sudo usermod -aG dialout $USER
```

---

## Build Instructions

```bash
git clone https://github.com/mohamedsorour12/ros2-lab2.git ros2_robotic_arm
cd ros2_robotic_arm

# Source your installed ROS 2 distro (/opt/ros/jazzy/setup.bash or /opt/ros/humble/setup.bash)
source /opt/ros/$ROS_DISTRO/setup.bash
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

You can also publish directly from the CLI:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{
  joint_names: ['joint1', 'joint2'],
  points: [{positions: [1.0, 0.5], time_from_start: {sec: 2, nanosec: 0}}]
}"
```

Both **Gazebo** and **RViz2** move smoothly together in response to the single message.

### 4. Run the Arduino Nano Hardware Bridge Node

First upload `firmware/arduino_servo_controller/arduino_servo_controller.ino` to your Arduino Nano, then run:

```bash
# Live Arduino Nano over USB serial (typically /dev/ttyUSB0 on Linux)
ros2 run arm_hardware_bridge serial_bridge --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p baud_rate:=115200

# Dry-run mode (test without hardware connected; logs outgoing serial frames)
ros2 run arm_hardware_bridge serial_bridge --ros-args -p dry_run:=true
```

### 5. Full Pipeline Demo (GUI → Gazebo + RViz2 + 2 Real Servos)

Launch everything in one command:

```bash
# Simulation + RViz2 + Slider GUI + Arduino Nano (2 servos)
ros2 launch arm_simulation full_pipeline.launch.py \
  launch_hardware:=true \
  serial_port:=/dev/ttyUSB0

# Or with dry-run hardware bridge (no Arduino connected)
ros2 launch arm_simulation full_pipeline.launch.py \
  launch_hardware:=true \
  dry_run:=true
```

Or run the slider GUI standalone in a separate terminal:

```bash
ros2 run arm_controller arm_gui
```

Moving any slider or clicking a preset button publishes a `JointTrajectory` on `/arm_controller/joint_trajectory` that simultaneously drives **Gazebo**, **RViz2**, and the **2 real servo motors** on the Arduino Nano.

---

## Hardware Communication (Arduino Nano + 2 Servos)

### Chosen Transport & Message Format

- **Microcontroller:** Arduino Nano (ATmega328P)
- **Actuators:** 2 PWM Servo Motors (`joint1` base rotation + `joint2` shoulder/L2 arm joint)
- **Transport:** USB Serial via `pyserial` (`115200` baud, 8 data bits, no parity, 1 stop bit — `8N1`).
- **Message Format:** Newline-terminated ASCII CSV frame prefixed with `S,`:

  ```text
  S,<servo1_deg>,<servo2_deg>\n
  ```

  - Example: `S,147,119\n`
  - Both values are integers clamped to `[0, 180]` degrees before sending.
  - The Arduino Nano firmware validates the `S,` header and integer tokens, clamps values defensively to `[0, 180]`, updates the two PWM servo outputs via `Servo.h`, and replies `OK,<servo1_deg>,<servo2_deg>\n`.

- **Angle Conversion & Clamping:**
  - Each URDF joint ranges over `[-π/2, +π/2]` radians with `0.0 rad` as the neutral pose (`90°` on the servo).
  - Conversion formula:

    $$\theta_{\text{servo}} = \operatorname{clamp}\!\Big(\operatorname{round}\big(90.0 + \operatorname{deg}(\theta_{\text{rad}})\big),\; 0,\; 180\Big)$$

  - Per-joint offsets (`zero_offsets_deg`, default `[90.0, 90.0]`) and direction inversion (`invert_joints`, default `[False, False]`) can be adjusted via ROS 2 parameters on `serial_bridge`.

### Uploading the Firmware

1. Open `firmware/arduino_servo_controller/arduino_servo_controller.ino` in the **Arduino IDE** (uses only the built-in `Servo.h` library — no extra libraries required).
2. Select **Tools → Board → Arduino Nano**.
3. Select **Tools → Processor → ATmega328P** *(for most Nano clones with a CH340 USB chip, select **ATmega328P (Old Bootloader)** if upload fails)*.
4. Select the serial port (typically `/dev/ttyUSB0` on Linux or `COMx` on Windows) and click **Upload**.

### Wiring & Pin Mapping (Arduino Nano)

| Board Pin | Connects To | Joint |
| :--- | :--- | :--- |
| **D9** | Servo 1 signal wire (Base rotation) | `joint1` |
| **D10** | Servo 2 signal wire (Arm joint — Shoulder / L2) | `joint2` |
| **GND** | Common ground shared with external 5 V servo power supply | — |

> **Power Note:** Power both servos from an external **5 V** power supply (e.g. 5 V / 2 A) rather than the Arduino Nano's 5 V pin so servo current spikes do not brown-out or reset the Nano. Always connect the **external 5 V supply GND** to the **Arduino Nano GND** (common ground).

---

## Running Tests

Run the unit tests for trajectory interpolation and the Arduino Nano serial protocol:

```bash
colcon test --packages-select arm_controller arm_hardware_bridge
colcon test-result --verbose
```

Or run directly with `pytest`:

```bash
PYTHONPATH=src/arm_controller:src/arm_hardware_bridge pytest src/arm_controller/test src/arm_hardware_bridge/test
```
