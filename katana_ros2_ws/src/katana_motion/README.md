# katana_motion: motion programs and teach & playback

| Shapes | Teach & playback |
|---|---|
| ![](motion_shapes.png) | ![](motion_teach.png) |

A new package and launch file. The existing packages and launch files are unchanged; this launch file
includes `katana.launch.py` and adds the GUI.

## Run

```bash
cd ~/katana_ros2_ws
colcon build --symlink-install --packages-select katana_gui katana_motion   # first time only
source install/setup.bash
export KATANA_TYPE=katana_400_6m90G

ros2 launch katana_motion katana_motion.launch.py simulation:=true   # classroom, no robot
ros2 launch katana_motion katana_motion.launch.py                    # real arm (USB-Ethernet 192.168.1.2 first)
```
You need Tk on Ubuntu: `sudo apt install python3-tk`. This package uses the IK from `katana_gui`, so build both.
The red **STOP** button is always visible: it cancels the running program and holds the arm where it is.

## Tab "Shapes"
1. Choose the motion (**Circle**, **Figure 8**, **Square**) and the plane (horizontal X-Y, vertical Y-Z or X-Z).
2. Set the size (mm), the time per loop and the number of loops.
3. **Center = current gripper position** puts the shape around the gripper. You can also type a center (mm, in `katana_base_link`).
4. **Check path** runs the inverse kinematics for the whole path without moving and reports whether it can be reached.
   **Run motion** moves to the start point and then follows the shape smoothly.

The path is turned into joint angles point by point (IK from the URDF) and sent as one smooth
`FollowJointTrajectory` to the driver. If the time per loop is too short for the motors, the motion is slowed
down automatically. The Katana's buffer holds 16 spline segments, so each loop is one trajectory and the arm
pauses briefly between loops.

## Tab "Teach & playback"
1. **Release brake** switches all motors off (`/switch_motors_off`) so you can move the arm by hand.
   **Hold the arm first: it will sag.** **Brake ON** switches the motors on again (`/switch_motors_on`).
   In simulation there are no motors to switch, so pose the arm with the **Jog** buttons instead (they work on the real arm too).
2. **RECORD point** stores the current joint angles and whether the gripper is open or closed.
   **Start continuous recording** stores a point whenever the arm has moved (checked 5 times a second). This works well
   while you guide the arm by hand.
3. **PLAY** moves to point 1 and then through all points. You can set the speed (%) and the number of repeats.
   *Smooth* passes through the points without stopping; untick it to stop at every point. The gripper
   opens or closes at the points where you changed it while teaching.
4. **Save... / Load...** keep a program as a `.json` file. **Go to selected** and **Delete** work on single points.

Before any motion the GUI switches the motors on, so playback never starts with the brake released.

## Safety on the real arm
* Try every new program in simulation first, then on the arm at a low speed.
* The IK knows only the joint limits. It doesn't know about the table, the camera or the arm's own body.
* Releasing the brake drops the arm, so keep a hand on it.
