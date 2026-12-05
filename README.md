# ROS 2 Assignment 1: Robotic Arm (URDF, Simulation and Hardware Control)

A 4-DOF robotic arm modelled in URDF and simulated in **Gazebo (gz sim)** with **ros2_control**. It is shown in **RViz2** and drives **real servos through an Arduino Uno**. All three are commanded from the same topic, `/arm_controller/joint_trajectory`.

```
GUI / publisher node ──► /arm_controller/joint_trajectory ──┬──► arm_controller (gz sim) ──► /joint_states ──► RViz2
                                                            └──► hardware_bridge ──USB serial──► Arduino Uno ──PWM──► servos
```

Tested on **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**.

---

## Repository layout

```
.
├── README.md
├── arduino/ 
│       └── arm_servo_firmware.ino      # Arduino Uno sketch
└── src/
    ├── arm_description/                # URDF (xacro), RViz config, display launch
    │   ├── urdf/arm.urdf.xacro
    │   ├── urdf/arm.ros2_control.xacro
    │   ├── rviz/display.rviz
    │   └── launch/display.launch.py
    ├── arm_gazebo/                     # gz sim world, controllers, simulation launch
    │   ├── worlds/arm_world.sdf
    │   ├── config/controllers.yaml
    │   └── launch/sim.launch.py
    └── arm_control/                    # Python nodes
        └── arm_control/
            ├── trajectory_publisher.py # demo JointTrajectory publisher
            └── hardware_bridge.py      # ROS 2 -> Arduino serial bridge
```

| Package | Type | Purpose |
|---|---|---|
| `arm_description` | ament_cmake | Robot model (links, joints, inertia), RViz view |
| `arm_gazebo` | ament_cmake | Gazebo world, `gz_ros2_control` setup, `arm_controller` |
| `arm_control` | ament_python | `trajectory_publisher` and `hardware_bridge` nodes |

---

## The robot model

The dimensions come from Section 1 of the assignment. Links are simple boxes and cylinders, and every link has `<visual>`, `<collision>` and `<inertial>`.

| Link | Shape | Size |
|---|---|---|
| `base_link` | box | 10 × 10 × 8 cm (8 cm high) |
| `L1` | cylinder | length 12 cm, radius 1.5 cm |
| `L2` | cylinder | length 15 cm, radius 1.5 cm |
| `L3` | cylinder | length 9 cm, radius 1.5 cm |
| `end_effector` | box | 3 × 2 × 6 cm |

Kinematic chain: `base_link → joint1 → L1 → joint2 → L2 → joint3 → L3 → joint4 → end_effector`

| Joint | Type | Axis | Motion | Limits |
|---|---|---|---|---|
| `joint1` | revolute | Z | base rotation | −π/2 … +π/2 rad |
| `joint2` | revolute | Y | shoulder pitch | −π/2 … +π/2 rad |
| `joint3` | revolute | Y | elbow pitch | −π/2 … +π/2 rad |
| `joint4` | revolute | Y | wrist pitch | −π/2 … +π/2 rad |

In the zero pose (all joints at 0 rad) the arm points straight up. In simulation only, `base_link` is attached to a `world` link with a fixed joint so the arm stays on the ground.

---

## Dependencies

```bash
sudo apt update
sudo apt install \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2 \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-controller-manager \
  ros-jazzy-rqt-joint-trajectory-controller \
  python3-serial

# Allow your user to open the Arduino serial port (log out and back in afterwards)
sudo usermod -aG dialout $USER
```

To upload the firmware you also need the **Arduino IDE** (or `arduino-cli`). The sketch only uses the built-in `Servo` library.

---

## Build

```bash
git clone https://github.com/mariambeshrr/Lab2_ROS2.git 
cd Lab2_ROS2
colcon build
source install/setup.bash
```

---

## Run

### 1. View the model only (RViz2 + sliders)

```bash
ros2 launch arm_description display.launch.py
```

### 2. Simulation: Gazebo + RViz2 + controllers

```bash
ros2 launch arm_gazebo sim.launch.py
```

This launch file:
- starts gz sim with `arm_world.sdf` and spawns the arm from `/robot_description`,
- bridges `/clock` from Gazebo to ROS 2 with `ros_gz_bridge`,
- starts `robot_state_publisher`, which publishes the robot description and TF,
- loads `joint_state_broadcaster` and `arm_controller` (a `joint_trajectory_controller`) through `gz_ros2_control`,
- opens RViz2 with the fixed frame set to `base_link`.

To check that both controllers are `active`:

```bash
ros2 control list_controllers
```

**How RViz2 follows Gazebo:** `arm_controller` moves the joints in Gazebo. `joint_state_broadcaster` reads the simulated joint positions back and publishes them on `/joint_states`, and `robot_state_publisher` turns them into TF for RViz2. So one message on `/arm_controller/joint_trajectory` moves the arm in both.

### 3. Publisher node

In a second terminal:

```bash
source install/setup.bash
ros2 run arm_control trajectory_publisher
# optional: ros2 run arm_control trajectory_publisher --ros-args -p period:=2.0 -p move_time:=1.0
```

It publishes `trajectory_msgs/msg/JointTrajectory` messages to `/arm_controller/joint_trajectory`, moving through 4 demo poses in a loop.

A single command can also be sent by hand:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint1, joint2, joint3, joint4],
  points: [{positions: [1.0, 0.5, 0.6, 0.3], time_from_start: {sec: 2}}]}"
```

### 4. Hardware

1. Wire the servos as shown in [Wiring](#wiring--pin-mapping).
2. Open `firmware/arm_servo_firmware/arm_servo_firmware.ino` in the Arduino IDE, select **Arduino Uno**, and upload it.
3. Close the Serial Monitor, because only one program can use the port at a time.
4. Start the simulation (step 2), then start the bridge:

```bash
ros2 run arm_control hardware_bridge --ros-args -p port:=/dev/ttyACM0
```

| Parameter | Default | Meaning |
|---|---|---|
| `port` | `/dev/ttyACM0` | Serial port of the Uno (`/dev/ttyUSB0` on CH340 clones). Find it with `ls /dev/ttyACM* /dev/ttyUSB*` |
| `baud` | `115200` | Must match the firmware |
| `invert` | `[false,false,false,false]` | Reverses a joint's direction if the real servo turns the opposite way, e.g. `-p invert:="[false,true,false,false]"` |

### 5. Full pipeline demo (GUI → simulation + servos)

With `sim.launch.py` and `hardware_bridge` running:

```bash
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
```

Select controller manager `/controller_manager` and controller `arm_controller`, then press the power button. Each slider publishes to `/arm_controller/joint_trajectory`, so moving a slider moves the arm in **Gazebo**, **RViz2** and on the **real servos** at the same time.

---

## Hardware communication

### Architecture

```
ROS 2 PC ──USB serial (115200 baud)──► Arduino Uno ──PWM──► servo motors
```

1. `hardware_bridge` subscribes to `/arm_controller/joint_trajectory`.
2. For each message it takes the **last** trajectory point and converts each joint angle from radians to servo degrees:
   `deg = 90 + rad · 180/π`, **clamped to 0…180**.
   So −π/2 → 0°, 0 rad → 90°, +π/2 → 180°. The arm's home pose is the servo's middle position.
3. Joints that are missing from a message keep their last value, so partial goals work.
4. The bridge sends one text line to the Uno over USB serial.
5. The Uno parses the line and moves the servos **smoothly (linear interpolation)** to the target over the requested time, so the servos move at the same speed as Gazebo.

### Transport

**USB serial** over the same cable used to program the Uno (`pyserial` on the PC, `Serial` on the Arduino), at **115200 baud, 8N1**. Opening the port resets the Uno, so the bridge waits 2 s before sending.

### Message format

Plain ASCII text, one message per line:

```
<a1,a2,a3,a4,t>\n
```

| Field | Meaning | Range |
|---|---|---|
| `a1` … `a4` | target angle of `joint1` … `joint4` in degrees | 0 – 180 (integer) |
| `t` | move time in milliseconds (the trajectory point's `time_from_start`) | ≥ 0 |

Example: `<147,119,124,107,2000>` means "reach these angles in 2 seconds".

`<` marks the start of a message and `>` the end, so partial or corrupted data is thrown away.

Arduino replies:

| Reply | When |
|---|---|
| `READY` | after boot |
| `OK a1,a2,a3,a4,t` | message accepted |
| `ERR expected 5 values` / `ERR message too long` | invalid message |

The firmware can be tested without ROS: open the Serial Monitor at 115200 baud with "Newline" selected and type `<90,90,90,90,1000>`.

---

## Wiring / pin mapping

| Arduino Uno pin | Connects to |
|---|---|
| D3 | Servo 1 signal wire: `joint1` (base rotation) |
| D5 | Servo 2 signal wire: `joint2` (shoulder) |
| D6 | Servo 3 signal wire: `joint3` (elbow), optional |
| D9 | Servo 4 signal wire: `joint4` (wrist), optional |
| GND | All servo GND wires **and** the external supply GND (common ground) |
| 5V (or external 5V supply) | Servo power (red) wires, see below |

At least 2 servos are required (`joint1` and `joint2`). Pins with no servo connected are simply ignored.

**Power:** two small servos (e.g. SG90) can run from the Uno's 5V pin for testing. For 3–4 servos or larger ones (e.g. MG996R), power the servos from an **external 5–6 V supply (≥ 2 A)** and connect its GND to the Uno's GND.

---

## Checklist

- [x] URDF with 4 revolute joints (base + 3 arm segments), using the dimensions from Section 1
- [x] All links have `<visual>`, `<collision>` and `<inertial>`
- [x] Robot displays correctly in RViz2
- [x] Robot loads and is visible in gz sim
- [x] Python publisher node publishes to `/arm_controller/joint_trajectory`; the arm moves in gz sim and RViz2
- [x] ROS 2 hardware bridge node
- [x] Arduino firmware drives ≥ 2 servos
- [x] Full pipeline: GUI → `/arm_controller/joint_trajectory` → USB serial → servos, together with Gazebo and RViz2

---

## Troubleshooting

| Problem | Fix |
|---|---|
| Spawner stuck on `waiting for service /controller_manager/...` | `gz_ros2_control` is not installed: `sudo apt install ros-jazzy-gz-ros2-control` |
| RViz: `No transform from [L1] to [base_link]` | Controllers are not running, see the row above |
| `Cannot open /dev/ttyACM0` | Wrong port, the Serial Monitor is still open, or your user is not in `dialout` |
| A servo turns the wrong way | Use the bridge's `invert` parameter |
| Old Gazebo window still running | `pkill -f "gz sim"` |
