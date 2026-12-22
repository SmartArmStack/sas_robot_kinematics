# sas_robot_kinematics

A library encapsulating the communication over ROS of a node that provides kinematic information (should inherit from `RobotKinematicsServer`) and a node that reads that kinematic information (should compose `RobotKinematicsClient`).

## Requirements

### System-wide packages
- `libeigen3-dev`
- `libdqrobotics`

### ROS:
- `geometry_msgs`

### Rosilo:
- `sas_conversions`
