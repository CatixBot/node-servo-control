# Servo node

ROS 2 Jazzy node for commanding the eight CatixBot servos. The same input is
used for simulation and PCA9685 output. When a command replaces a move, planning
starts from the position expected at that time along the previous trajectory.

## Servo order

Top view, front at the top (`+X`), left is `+Y`. Legs run clockwise, with the
upper joint first in each pair.

| Indices | Leg | Joint names |
| --- | --- | --- |
| 0, 1 | Front left | `front_left_hip_joint`, `front_left_knee_joint` |
| 2, 3 | Front right | `front_right_hip_joint`, `front_right_knee_joint` |
| 4, 5 | Rear right | `rear_right_hip_joint`, `rear_right_knee_joint` |
| 6, 7 | Rear left | `rear_left_hip_joint`, `rear_left_knee_joint` |

## Usage

From `docker-compose` on your workstation, start Gazebo and wait for the model
to settle in its initial pose.

```bash
./run.sh sim
```

With locomotion stopped, open another terminal in `docker-compose` and move
servo 0 (the front left upper joint) to 0.03 radians (about 1.7°).

```bash
./run.sh client ros2 topic pub --once /Catix/Servo catix_messages/msg/ServoState \
  "{servo_index: 0, rotate_angle: 0.03}"
```

Watch the joint in Gazebo. Repeat the command with `0.0` to return the joint to
zero. Press `Ctrl+C` in the simulation terminal to close Gazebo when finished.

For several joints or a chosen movement time, publish
`trajectory_msgs/msg/JointTrajectory` to `/servo_control/joint_trajectory`.
With Gazebo running, use this example to give both front hip joints a
one-second move.

```bash
./run.sh client ros2 topic pub --once /servo_control/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [front_left_hip_joint, front_right_hip_joint], points: [{positions: [0.03, -0.03], time_from_start: {sec: 1}}]}"
```

Each angle is in radians and matches the joint name in the same position in
the list. Replace `positions: [0.03, -0.03]` with `positions: [0.0, 0.0]` and
run the command again to return both joints to zero.

Use positions and increasing times only. Invalid commands are rejected with a
reason in the launching terminal. A valid command replaces the current movement;
omitted joints keep their last commanded positions.

The model and the node read the configured speed of 0.1 rad/s from
[servos.yaml](servo_node/config/servos.yaml). Gazebo uses the model's joint stops,
and each physical servo uses its calibrated PWM range.
`ServoState` calculates the movement time from the angle to travel and the
speed limit, with a minimum of 20 ms. Set `command_duration` to a longer minimum
for slower moves. Timing is estimated from the commanded trajectory.
The node caps the configured speed at the nominal
[MG90S speed at 4.8 V](https://towerpro.com.tw/product/mg90s-3/).

For hardware, run `ros2 launch servo_node servo.launch.py backend:=hardware`
in a ROS 2 environment with access to `/dev/i2c-1`. The adapter uses PCA9685 at
`0x40`, nominally 60 Hz. Configure `channels` for the actual wiring and supply
calibration for every servo before commanding movement. Hardware output is
compiled and tested with a fake signaling channel; it has not been tested on a
physical robot.

## Standing pose

Once the CatixBot model has settled in Gazebo or the calibrated hardware node
has started, run this from `docker-compose` in the same ROS domain as `servo_node`.

```bash
./run.sh client ros2 service call /servo_node/stand std_srvs/srv/Trigger '{}'
```

The service sends one trajectory for all eight joints. It plans the move from
the last commanded trajectory. The move takes at least `standing_pose_duration`
seconds (16 by default) and extends if needed to respect the speed limit.
`standing_pose` lists joint angles in radians in `joints` order. [Servo configuration](servo_node/config/servos.yaml)

On hardware, the service rejects the request if any servo lacks calibration or
a target falls outside its calibrated range.
A successful response confirms that the node accepted the trajectory.

## Calibration

The existing calibration interfaces are retained in ROS 2. `Catix/Servo` uses
`ServoState` (`servo_index`, `rotate_angle` in radians).
`Catix/SignalingChannel` sets PWM for calibration; `Catix/SignalingDrop` disables
hardware PWM (in simulation it holds the last commanded pose).

`Catix/CalibrationFirstPoint` and `Catix/CalibrationSecondPoint` accept
`CalibrationPointValue`; `Catix/CalibrationLowerLimit` and
`Catix/CalibrationUpperLimit` accept `CalibrationLimitValue`. Types are provided
by the `catix_messages` package in `Messages`.

Each servo uses ROS 2 parameters under `servo_0` through `servo_7`:
`FirstPointAngle`, `FirstPointPercentage`, `SecondPointAngle`,
`SecondPointPercentage`, `LowerLimit`, `UpperLimit`. The two points define the
angle-to-PWM conversion, and the limits restrict its output. Percentages refer
to the PWM duty cycle.
Use [ServoCalibrationTool](https://github.com/CatixBot/ServoCalibrationTool) to
find and apply the calibration values from the desktop.

The hardware node exposes `/servo_node/save_calibration` when you configure a
destination. The service saves the values after all eight servos are calibrated.
The [Docker launcher](https://github.com/CatixBot/docker-compose#on-the-robot)
sets the destination and reloads the file on startup. When launching directly
with ROS 2, pass `backend:=hardware calibration_file:=/path/to/calibration.yaml`
to `servo.launch.py` to save to and load from that file.
