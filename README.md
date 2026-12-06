# Lab 3 – Autonomous Pick and Place (ROS 2)

Robotics course – Advanced ROS 2

**Team**
- Shahd Taha Awad Mohammed (9374)
- Mariam Beshr
- Nour Tamer

**Repositories:** [Lab 3](https://github.com/shahd-taha/Lab3) · [Lab 2](https://github.com/mariambeshrr/Lab2_ROS2)

## About the project

In Lab 2, we controlled the arm by sending joint angles manually. In this lab, we added a ROS 2 action server that performs a pick-and-place sequence from two target poses.

The server:
1. Moves the arm to the pick position.
2. Closes the gripper.
3. Moves to the drop position.
4. Opens the gripper.

We implemented forward kinematics (FK) and inverse kinematics (IK) in `kinematics.py`. The server uses IK to calculate the joint angles needed to reach each position. It uses FK with the values received on `/joint_states` to check how close the arm is to the target.

The project is based on Lab 2. We added a fifth joint for the gripper and updated the URDF, controllers, hardware bridge and Arduino code to support it.


## Build

Clone the repository and build the workspace:

```bash
git clone https://github.com/shahd-taha/Lab3.git
cd Lab3
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

For every new terminal, source both setup files from the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Lab3/install/setup.bash
```

## Run the simulation

### Start Gazebo, the controllers and RViz:

```bash
ros2 launch arm_gazebo sim.launch.py
```

Check that the controllers are active:

```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
```

The joint states should include `joint1` through `joint5`.

## Run pick and place

In a second terminal, start the action server:

```bash
ros2 run arm_control pick_and_place_server
```

In a third terminal, send a goal:

```bash
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
"{pick_pose: {position: {x: 0.15, y: 0.0, z: 0.03}, orientation: {w: 1.0}},
  drop_pose: {position: {x: 0.12, y: 0.08, z: 0.03}, orientation: {w: 1.0}}}" --feedback
```

Positions are in metres in the `base_link` frame: x is forward, y is left and z is up. The origin is on the working plane below the base.

Start with the arm at its home position (all joints at 0). The feedback shows the current phase and the distance from the tool tip to the target. A successful run ends with:

```text
Result: success: true
Goal finished with status: SUCCEEDED
```

You can test another reachable position by changing the values in `pick_pose` and `drop_pose`. If a target is outside the workspace, the server rejects the goal before moving the arm.

## How the nodes communicate

The action client sends the two poses to `/pick_and_place`. The action server calculates the joint angles and publishes a trajectory on `/arm_controller/joint_trajectory`.

The Gazebo controller and the hardware bridge receive the trajectory. Gazebo publishes the measured joint positions on `/joint_states`, which the action server uses for arrival checking. The hardware bridge sends the same joint commands to the Arduino over serial.

| Name | Type | Purpose |
|---|---|---|
| `/pick_and_place` | Action | Receives the pick and drop poses |
| `/arm_controller/joint_trajectory` | `JointTrajectory` | Sends joint commands |
| `/joint_states` | `JointState` | Provides the current joint positions |


## Arm model

The arm has four movement joints and one gripper joint. The main link dimensions used in the model are:

| Part | Length |
|---|---:|
| Base height | 7.1 cm |
| L1 | 10 cm |
| L2 | 12.8 cm |
| L3 | 7 cm |
| End effector | 11 cm |

All five joints are revolute joints. The movement joints (`joint1`–`joint4`) control the arm, while `joint5` controls the gripper. The URDF joint limits are -90° to +90°.

The `tool_tip` frame is fixed at the end of the end effector. FK and IK use this point as the arm's target position.

## Kinematics

The FK and IK functions are in `src/arm_control/arm_control/kinematics.py`.

- **Forward kinematics:** takes the four arm joint angles and calculates the tool tip position `(x, y, z)`.
- **Inverse kinematics:** takes a target position and returns the joint angles needed to reach it. It returns `None` if it cannot find a valid solution within the joint limits.

Angles are in radians and lengths are in metres. The IK uses the preferred tool pitch to keep the gripper pointing down when possible. The orientation field in the action goal is not used; the target position is what matters.

The arm has a limited workspace because each joint can only rotate through 180°. For the example goals above, the target positions are within the reachable area.

## Action definition

The custom action is `arm_interfaces/action/PickAndPlace.action`.

- **Goal:** `pick_pose` and `drop_pose`
- **Result:** `success`
- **Feedback:** `distance` in millimetres and `status`

The status values are:

| Status | Operation |
|---:|---|
| 0 | Moving to the pick position |
| 1 | Closing the gripper |
| 2 | Moving to the drop position |
| 3 | Opening the gripper |

Before moving, the server checks that both poses are reachable. During movement, it checks `/joint_states` using FK and publishes feedback. The goal is aborted if a pose cannot be reached or if a movement times out. A goal can also be cancelled by the client.

## Real arm setup

For the real arm, we used an Arduino Uno connected to five servos. Four servos control the arm joints, and the fifth one controls the gripper.

The servo connections are:

| Arduino pin | Joint |
|---|---|
| D3 | `joint1` |
| D5 | `joint2` |
| D6 | `joint3` |
| D9 | `joint4` |
| D10 | `joint5` (gripper) |

The servos need an external 5–6 V power supply. We connected the power supply ground to the Arduino GND instead of powering all five servos directly from the Uno.

To set up the Arduino:

1. Open `arduino/arm_servo.ino` in the Arduino IDE.
2. Select Arduino Uno and choose the correct port.
3. Upload the code to the board.
4. Close the Serial Monitor before running the ROS 2 bridge.

After uploading the code, keep Gazebo running and start the hardware bridge:

```bash
ros2 run arm_control hardware_bridge --ros-args -p port:=/dev/ttyACM0
```

The bridge sends the joint commands from ROS 2 to the Arduino, which controls the servos.

If one of the servos moves in the wrong direction, you can change its value in the `invert` parameter:

```bash
ros2 run arm_control hardware_bridge --ros-args \
  -p port:=/dev/ttyACM0 -p invert:="[false,true,false,false,false]"
```

The serial port might be different on your computer. You can check it using:

```bash
ls /dev/ttyACM* /dev/ttyUSB*
```

If you get a permission error when accessing the Arduino, add your user to the `dialout` group:

```bash
sudo usermod -aG dialout $USER
```

Log out and back in for the change to take effect.

## Tests

The project includes two test scripts.

### Kinematics test

This test does not need ROS to be running:

```bash
python3 tests/test_kinematics.py
```

It checks the FK results, compares FK with the DH calculation, and tests IK by checking whether the returned joint angles reach the requested position.

### Simulation and trajectory check

With Gazebo running (`ros2 launch arm_gazebo sim.launch.py`), run:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint1,joint2,joint3,joint4], points: [{positions: [0.3,0.5,0.8,0.4], time_from_start: {sec: 3}}]}"

# Gripper only (joint5)
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint5], points: [{positions: [0.8], time_from_start: {sec: 1}}]}"
