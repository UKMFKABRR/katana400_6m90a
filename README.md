# Katana 400 6M90G on ROS 2 Humble

This branch is a pure ROS 2 (Humble, Ubuntu 22.04) workspace: **the repository root is the colcon
workspace**. It is a port of the ROS 1 `katana_driver` stack (github.com/uos/katana_driver, commit 84b0ff3)
with the local Katana 400 6M90G changes and the `auto_try1` scripts. The old ROS 1 package
`katana400_6m90a` is still on the `master` branch.

## Install and build (fresh folder)

```bash
sudo apt install python3-colcon-common-extensions python3-rosdep python3-tk
source /opt/ros/humble/setup.bash
git clone -b ros2-humble https://github.com/UKMFKABRR/katana400_6m90a ~/katana_ros2_ws
cd ~/katana_ros2_ws
rosdep update && rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Clone into an **empty** folder and run `colcon build` in the repository root (the folder with `src/`).
Do not clone it inside another workspace's `src/`, and do not keep a ROS 1 `katana_ws` inside this folder:
colcon would then find every package twice. If an earlier attempt failed, delete `build/ install/ log/` first.

See **run_katana_ros2-usb.txt** for the step-by-step run commands (same steps as the ROS 1 file).

## Packages

| Package | ROS 1 → ROS 2 |
|---|---|
| `kni` | Katana Native Interface 4.3.0 C++ library, now built with ament_cmake. Contains one small compile fix for newer compilers (newmat6.cpp). |
| `katana_msgs` | `JointMovement.action`, `GripperControllerState.msg`. **The field `jointGoal` is now `joint_goal`**, because ROS 2 requires snake_case field names. |
| `katana_description` | URDF/xacro + meshes, including your `katana_400_6m90G` model. `display.launch.py` shows the arm in RViz2 with sliders. |
| `katana` | The driver node (C++, rclcpp). Same topics, actions and services as before, and the same KNI code paths. |
| `katana_teleop` | Keyboard teleop (C++, rclcpp). |
| `auto_try1` | `try3` and `katana_ripe_approach` (ament_python, rclpy). |
| `katana_gui` | New: control panel, one slider per motor plus end-effector XYZ targets (IK). `ros2 launch katana_gui katana_gui.launch.py` |
| `katana_motion` | New: motion programs (circle, figure 8, square) and teach & playback with brake release. `ros2 launch katana_motion katana_motion.launch.py` |

## Interfaces of the `katana` node (same names as in ROS 1)

| Name | Type |
|---|---|
| `/joint_states` | topic `sensor_msgs/msg/JointState` |
| `/katana_arm_controller/joint_movement_action` | action `katana_msgs/action/JointMovement` |
| `/katana_arm_controller/follow_joint_trajectory` | action `control_msgs/action/FollowJointTrajectory` (for MoveIt 2) |
| `/gripper_grasp_posture_controller` | action `control_msgs/action/GripperCommand` |
| `/katana_arm_controller/state` | topic `control_msgs/msg/JointTrajectoryControllerState` |
| `/katana_arm_controller/query_state`, `/gripper_grasp_status` | service `control_msgs/srv/QueryTrajectoryState` |
| `/switch_motors_on`, `/switch_motors_off`, `/test_speed` | service `std_srvs/srv/Empty` |

Parameters: `katana_type` (defaults to `$KATANA_TYPE`), `simulation`, `ip` (192.168.1.1), `port` (5566),
`use_serial`, `serial_port`, `config_file_path`, `robot_description`, `katana_joints`, `katana_gripper_joints`,
`goal_threshold`, `constraints.<joint>.goal`.

## What changed compared to ROS 1

* **Scripts:** ROS 1 scripts published `JointMovementActionGoal` on `.../joint_movement_action/goal`.
  ROS 2 actions have no goal topic, so the scripts now use an `ActionClient` (see `auto_try1/katana_arm.py`).
  As before, a new goal replaces the running one.
* **Global parameters:** ROS 2 has no global parameter server. The launch file passes `robot_description`, the
  joint lists (`config/katana_arm_controllers.yaml`) and the KNI config file straight to the node.
* **Simulation mode** (`simulation:=true`) now also supports the joint-movement and gripper actions, so `try3`,
  teleop and RViz work on a laptop without the arm. This is useful for the course.
* **Connection errors:** if the arm can't be reached, the node stops with a clear message. In ROS 1 it kept running and crashed later.
* **Dropped:** the PR2-style `joint_trajectory_action` and the untested `command` topic (MoveIt 2 uses
  `follow_joint_trajectory`), the `katana_arm_kinematics` IK/FK node, `katana_300_6m180` support, and the Gazebo,
  ikfast and tutorial packages. `katana_400_6m90a` was left out because it is the same model as 6M90G.

## Tested

Everything here was built with colcon against ROS 2 Humble and run in simulation mode: the joint-movement action
(including preemption and clamping to joint limits), the gripper action, FollowJointTrajectory, `try3` and teleop.
**Not yet tested on the real arm** or with the RealSense camera.
