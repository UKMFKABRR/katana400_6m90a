# katana_gui: Katana control panel

![screenshot](katana_gui_screenshot.png)

A new launch file that starts the Katana driver, RViz2 and a control panel GUI. The existing
`katana.launch.py` and the other packages are unchanged; this launch file just includes them.

## Run

```bash
cd ~/katana_ros2_ws
colcon build --symlink-install --packages-select katana_gui   # first time only
source install/setup.bash
export KATANA_TYPE=katana_400_6m90G

ros2 launch katana_gui katana_gui.launch.py simulation:=true   # classroom, no robot
ros2 launch katana_gui katana_gui.launch.py                    # real arm (USB-Ethernet set to 192.168.1.2 first)
ros2 launch katana_gui katana_gui.launch.py rviz:=false        # without RViz
```

To run only the GUI next to an already running driver: `ros2 run katana_gui katana_gui`.
On Ubuntu you need Tk: `sudo apt install python3-tk` (`rosdep install` installs it).

## Panel 1: Move each motor
* One slider per motor (M1 to M5 plus the gripper M6). The slider limits come from the URDF joint limits.
* **Move** sends just that motor. **Move all motors** sends M1 to M5 together.
* Tick **Move when a slider is released** to move as soon as you let go of a slider.
* **Sliders = robot** copies the actual angles back onto the sliders.
* **Stop (hold here)** sends the current angles, so the arm stops where it is.

## Panel 2: Move the end effector
* Shows the current gripper-tip position (`katana_gripper_tool_frame` in `katana_base_link`, in mm)
  and its pitch. Pitch is the tool angle above the horizontal: -90 means pointing straight down.
* Type a target X/Y/Z and press **Go to target**. **Solve IK only** shows the solution on the sliders
  without moving.
* **fix pitch** also holds the tool angle. With only 5 joints the Katana can't reach every position
  *and* orientation, so leave it off if a target is reported as unreachable.
* **Jog** moves the tip by the step (mm) along X, Y or Z and keeps the current pitch.

The inverse kinematics are computed from `/robot_description` with damped least squares on all 5 joints,
within the URDF joint limits (`katana_gui/kinematics.py`, numpy only). That keeps the code short enough
to walk through in class. If a target can't be reached, nothing is sent to the arm.

**Safety on the real arm:** start with small jog steps (10 to 20 mm). The IK only knows the joint
limits. It doesn't know about the table, the camera or the arm's own body.
