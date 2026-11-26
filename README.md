# Advanced Robotics – Lab 3: ROS 2 / Kinematics

Building a tower of 1 to 4 cubes with a custom 4-joint Poppy Ergo Jr arm (ROS 2 Humble).

Authors: Valeria ALCAZAR GONZALES, Fabio Adrián GARCIA MEZA OLMOS – ECAM LaSalle, EENG4

## Packages
- `advrobotics_lab3_interfaces`: messages `Joints`, `Gripper` and service `Invkin`.
- `advrobotics_lab3_ros2`: nodes `poppy_core`, `ik_server`, `ik_client` and `build_tower`.

## Build
```bash
cd ~/ros2_ws/src
git clone <this repository>
cd ~/ros2_ws
colcon build --packages-select advrobotics_lab3_interfaces
source install/setup.bash
colcon build --packages-select advrobotics_lab3_ros2
source install/setup.bash
```

## Run
```bash
ros2 run advrobotics_lab3_ros2 poppy_core     # terminal 1
ros2 run advrobotics_lab3_ros2 ik_server      # terminal 2
# terminal 3: cube positions (1 to 4 cubes) then tower position, in cm
ros2 run advrobotics_lab3_ros2 build_tower 10 8.4 0  10 -8.4 0  2.3 11 0  2.3 -11 0  12 0 0
```
Each cube must be rotated on the table by the angle printed by the node. Each trial is appended to
`experiment_results.csv` (number of cubes, positions, duration, success, comment).
