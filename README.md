# sas_robot_kinematics

The connection over ROS 2 between a node that calculates the kinematics of a robot and the nodes that use it.
`RobotKinematicsServer` belongs in the first one and `RobotKinematicsClient` in the others. Both take the node and the
same topic prefix, and exist in C++ and in Python.

| Topic | Type | Direction | Methods |
|---|---|---|---|
| `<topic_prefix>/get/pose` | `geometry_msgs/msg/PoseStamped` | server to client | `send_pose()`, `get_pose()` |
| `<topic_prefix>/get/reference_frame` | `geometry_msgs/msg/PoseStamped` | server to client | `send_reference_frame()`, `get_reference_frame()` |
| `<topic_prefix>/set/desired_pose` | `geometry_msgs/msg/PoseStamped` | client to server | `send_desired_pose()`, `get_desired_pose()` |
| `<topic_prefix>/set/desired_interpolator_speed` | `sas_msgs/msg/Float64` | client to server | `send_desired_interpolator_speed()`, `get_desired_interpolator_speed()` |

`is_enabled()` says whether the object has received the poses that it needs. Before that, `get_pose()`,
`get_reference_frame()` and `get_desired_pose()` throw an exception.

## Example

Both sides in one Python script, `scripts/sas_robot_kinematics_interface_example.py`:

```bash
ros2 run sas_robot_kinematics sas_robot_kinematics_interface_example.py
```

## Dependencies

- `libeigen3-dev`
- `libdqrobotics` and, for Python, `dqrobotics` from PyPI
- `sas_common`, `sas_conversions`, `sas_core` and `sas_msgs`
