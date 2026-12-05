# Lab 3 – applying the changes to Mariam's repo

This folder mirrors the repo layout (`src/...`, `arduino/...`). Files that already exist in her repo
are **patched copies of her real files** (I kept her code and only made the edits listed below).

```bash
git clone https://github.com/mariambeshrr/Lab2_ROS2.git && cd Lab2_ROS2
git checkout -b lab3
# copy src/ and arduino/ from this folder over the repo (overwrite when asked):
cp -r /path/to/lab3_files/src/. src/
cp /path/to/lab3_files/arduino/arm_servo_firmware/arm_servo_firmware.ino <wherever her .ino lives>
colcon build && source install/setup.bash
```
(`tests/test_kinematics.py` is optional; copy it to the repo root if you want to show the FK/IK validation.)

## What changed, file by file

| File | Change |
|---|---|
| `arm_description/urdf/arm.urdf.xacro` | Lab 3 dimensions (7.1 / 10 / 12.8 / 7 / 11 cm); new `gripper_finger` link + `joint5`; `tool_tip` marker link at the end of the 11 cm end effector |
| `arm_description/urdf/arm.ros2_control.xacro` | +1 line: `<xacro:arm_joint_if name="joint5"/>` |
| `arm_gazebo/config/controllers.yaml` | +1 line: `joint5` in `arm_controller` joints |
| `arm_control/hardware_bridge.py` | `JOINT_NAMES` gets `joint5`; `invert` default has 5 entries (a 4-entry list still works) |
| `arduino/.../arm_servo_firmware.ino` | 5 servos, pin D10 = gripper, message `<a1,a2,a3,a4,a5,t>`, error text "expected 6 values" |
| `arm_control/setup.py`, `package.xml` | entry point `pick_and_place_server`; deps `arm_interfaces`, `sensor_msgs`, `geometry_msgs` |
| NEW `arm_interfaces/` | `PickAndPlace.action` package |
| NEW `arm_control/kinematics.py`, `pick_and_place_server.py` | FK / IK, state machine, action server |

### Firmware bug fixed
The original sketch declared `int servo_num = 4;` and then `Servo servos[servo_num];` /
`int servo_pin[servo_num]`. Array sizes must be compile-time constants in Arduino C++, so this does
not compile. It is now `const int servo_num = 5;`.

### Gripper convention
`joint5 = 0 rad` is closed (finger flush with the end effector), positive is open. The server uses
open = 0.8 rad, closed = 0.0 rad (parameters `gripper_open` / `gripper_closed`). On the real servo
0 rad = 90°, 0.8 rad ≈ 136°. Tune both once the physical gripper is mounted; flip direction with
`-p invert:="[false,false,false,false,true]"` if it moves the wrong way.

### Wiring table (update the README)
D3 joint1, D5 joint2, D6 joint3, D9 joint4, **D10 joint5 (gripper)**, GND common, servos on an external 5-6 V supply (5 servos: use an external supply, not the Uno's 5 V pin).
Serial format: `<a1,a2,a3,a4,a5,t>\n` (degrees 0-180, t in ms).

## Run
```bash
ros2 launch arm_gazebo sim.launch.py                                   # T1
ros2 run arm_control hardware_bridge --ros-args -p port:=/dev/ttyACM0  # T2
ros2 run arm_control pick_and_place_server                             # T3
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
"{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2}, orientation: {w: 1.0}},
  drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}, orientation: {w: 1.0}}}" --feedback   # T4
```
Table-height example: pick `(0.15, 0.0, 0.03)`, drop `(0.12, 0.08, 0.03)`. Unreachable test: `x: 0.5` -> aborted.

## Verify FK against Gazebo/RViz (2 minutes)
Your URDF confirms the assumptions behind `kinematics.py`: `base_link` frame is on the working plane,
joint1 at 0.071, joint2 +0.10, joint3 +0.128, joint4 +0.07, tip +0.11, zero pose points up,
joints 2-4 pitch about +Y. Quick check anyway:
```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint1,joint2,joint3,joint4], points: [{positions: [0.3,0.5,0.8,0.4], time_from_start: {sec: 2}}]}"
ros2 run tf2_ros tf2_echo base_link tool_tip
python3 -c "from arm_control.kinematics import fk; print(fk([0.3,0.5,0.8,0.4]))"
```
Both xyz outputs should agree within a millimetre (this works because the controller accepts partial joint goals).

## Bonus write-up: DH parameters and IK
H = 0.071 + 0.10 = 0.171 m (shoulder height).

| i | θ_i | d_i | a_i | α_i |
|---|---|---|---|---|
| 1 | q1 | 0.171 | 0 | −90° |
| 2 | q2 − 90° | 0 | 0.128 | 0 |
| 3 | q3 | 0 | 0.070 | 0 |
| 4 | q4 | 0 | 0.110 | 0 |

T = T01·T12·T23·T34, with T_i = Rz(θ)·Tz(d)·Tx(a)·Rx(α). The −90° in θ2 is because q = 0 points straight up
while DH measures θ from the x-axis. Home check: tip = (0, 0, 0.479 m). Closed form (a2=q2, a3=q2+q3, a4=q2+q3+q4):

    r = L2 sin a2 + L3 sin a3 + L4 sin a4          x = r cos q1
    z = H + L2 cos a2 + L3 cos a3 + L4 cos a4      y = r sin q1

IK: (1) q1 = atan2(y, x), r = √(x²+y²). (2) pick the tool pitch a4 (180° = pointing down); wrist point
wx = r − L4 sin a4, wz = (z − H) − L4 cos a4. (3) cos q3 = (wx² + wz² − L2² − L3²)/(2 L2 L3); if |cos q3| > 1
the target is out of reach (r > L2 + L3) -> abort with success=False; q3 = ±acos(·) are the two elbow solutions.
(4) q2 = atan2(wx, wz) − atan2(L3 sin q3, L2 + L3 cos q3), q4 = a4 − q2 − q3. (5) Reject solutions outside ±90°
and retry other pitches (closest to the preferred one first).
Validated in `tests/test_kinematics.py`: closed-form FK equals the DH matrix product (1000 random poses) and
FK(IK(FK(q))) = FK(q) (2000 random poses).
