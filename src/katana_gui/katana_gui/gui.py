#!/usr/bin/env python3
"""Katana control panel (Tkinter): move each motor on its own, or send the gripper to an XYZ target.

    ros2 launch katana_gui katana_gui.launch.py simulation:=true     # no robot
    ros2 launch katana_gui katana_gui.launch.py                      # real arm

Uses the actions of the katana node:
    /katana_arm_controller/joint_movement_action   katana_msgs/action/JointMovement
    /gripper_grasp_posture_controller              control_msgs/action/GripperCommand
End-effector targets are solved with inverse kinematics computed from /robot_description
(see kinematics.py) and then sent as one JointMovement goal.
"""
import math
import threading
import tkinter as tk
from tkinter import ttk

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from control_msgs.action import GripperCommand
from katana_msgs.action import JointMovement

from katana_gui.kinematics import KatanaKinematics

GRIPPER_OPEN = 0.30
GRIPPER_CLOSED = -0.44


class KatanaGuiNode(Node):
    """ROS side: joint states in, action goals out. Runs in a background thread."""

    def __init__(self):
        super().__init__('katana_gui')
        self.joint_names = self.declare_parameter('katana_joints', [
            'katana_motor1_pan_joint', 'katana_motor2_lift_joint', 'katana_motor3_lift_joint',
            'katana_motor4_lift_joint', 'katana_motor5_wrist_roll_joint']).value
        self.gripper_joint_names = self.declare_parameter('katana_gripper_joints', [
            'katana_r_finger_joint', 'katana_l_finger_joint']).value
        self.base_link = self.declare_parameter('base_link', 'katana_base_link').value
        self.tip_link = self.declare_parameter('tip_link', 'katana_gripper_tool_frame').value

        self.lock = threading.Lock()
        self.positions = {}          # joint name -> current angle
        self.kinematics = None       # created when /robot_description arrives
        self.status = 'Waiting for the katana node...'

        self.create_subscription(JointState, 'joint_states', self._on_joint_states, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self._on_description, latched)

        self.move_client = ActionClient(self, JointMovement, 'katana_arm_controller/joint_movement_action')
        self.gripper_client = ActionClient(self, GripperCommand, 'gripper_grasp_posture_controller')

    # ---------------------------------------------------------------- inputs
    def _on_joint_states(self, msg):
        with self.lock:
            for name, pos in zip(msg.name, msg.position):
                self.positions[name] = pos

    def _on_description(self, msg):
        if self.kinematics is not None:
            return
        try:
            self.kinematics = KatanaKinematics(msg.data, self.joint_names, self.base_link, self.tip_link)
            self.get_logger().info(f'Kinematics ready ({self.base_link} -> {self.tip_link})')
        except Exception as e:  # noqa: BLE001 - show any URDF problem in the GUI
            self.set_status(f'Cannot use robot_description for IK: {e}')

    def arm_positions(self):
        with self.lock:
            if not all(n in self.positions for n in self.joint_names):
                return None
            return [self.positions[n] for n in self.joint_names]

    def gripper_position(self):
        with self.lock:
            return self.positions.get(self.gripper_joint_names[0])

    def set_status(self, text):
        with self.lock:
            self.status = text
        self.get_logger().info(text)

    def get_status(self):
        with self.lock:
            return self.status

    # ---------------------------------------------------------------- outputs
    def move_joints(self, names, positions, label):
        if not self.move_client.server_is_ready():
            self.set_status('katana node not running (joint_movement_action not found)')
            return
        goal = JointMovement.Goal()
        goal.joint_goal.name = list(names)
        goal.joint_goal.position = [float(p) for p in positions]
        self.set_status(f'{label}: moving...')
        future = self.move_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response(f, label))

    def move_gripper(self, position, label):
        if not self.gripper_client.server_is_ready():
            self.set_status('katana node not running (gripper action not found)')
            return
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        self.set_status(f'{label}: moving...')
        future = self.gripper_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response(f, label))

    def _on_goal_response(self, future, label):
        handle = future.result()
        if not handle.accepted:
            self.set_status(f'{label}: rejected')
            return
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, label))

    def _on_result(self, future, label):
        names = {4: 'done', 5: 'canceled', 6: 'aborted (replaced by a newer command, or a motor problem)'}
        self.set_status(f'{label}: {names.get(future.result().status, "finished")}')


class KatanaGui:
    """Tkinter side. Runs in the main thread."""

    def __init__(self, node):
        self.node = node
        self.root = tk.Tk()
        self.root.title('Katana control panel')
        self.root.protocol('WM_DELETE_WINDOW', self.root.quit)
        self.sliders = []
        self.ik_busy = False
        self.ready = False

        main = ttk.Frame(self.root, padding=8)
        main.grid(sticky='nsew')
        self._build_joint_frame(main).grid(row=0, column=0, sticky='nsew', padx=4, pady=4)
        self._build_cartesian_frame(main).grid(row=0, column=1, sticky='nsew', padx=4, pady=4)

        self.status_var = tk.StringVar()
        ttk.Label(main, textvariable=self.status_var, foreground='#1f4e79').grid(
            row=1, column=0, columnspan=2, sticky='w', padx=4, pady=(6, 0))
        self.root.after(100, self._refresh)

    # ------------------------------------------------------------ joint panel
    def _build_joint_frame(self, parent):
        frame = ttk.LabelFrame(parent, text=' 1. Move each motor ', padding=8)
        ttk.Label(frame, text='Motor').grid(row=0, column=0, sticky='w')
        ttk.Label(frame, text='Target [rad]').grid(row=0, column=1)
        ttk.Label(frame, text='Actual').grid(row=0, column=2)

        labels = ['M1 base pan', 'M2 shoulder', 'M3 elbow', 'M4 wrist pitch', 'M5 wrist roll']
        for i, name in enumerate(self.node.joint_names):
            self._add_slider(frame, i + 1, labels[i] if i < len(labels) else name, name, -3.1, 3.1)
        self._add_slider(frame, len(self.node.joint_names) + 1, 'M6 gripper', 'gripper',
                         GRIPPER_CLOSED, GRIPPER_OPEN)

        row = len(self.sliders) + 1
        buttons = ttk.Frame(frame)
        buttons.grid(row=row, column=0, columnspan=4, pady=(8, 0), sticky='w')
        ttk.Button(buttons, text='Move all motors', command=self._move_all).pack(side='left', padx=2)
        ttk.Button(buttons, text='Sliders = robot', command=self._sync_sliders).pack(side='left', padx=2)
        ttk.Button(buttons, text='Stop (hold here)', command=self._stop).pack(side='left', padx=2)
        grip = ttk.Frame(frame)
        grip.grid(row=row + 1, column=0, columnspan=4, pady=(4, 0), sticky='w')
        ttk.Button(grip, text='Open gripper', command=lambda: self.node.move_gripper(GRIPPER_OPEN, 'Open gripper')).pack(side='left', padx=2)
        ttk.Button(grip, text='Close gripper', command=lambda: self.node.move_gripper(GRIPPER_CLOSED, 'Close gripper')).pack(side='left', padx=2)
        self.live_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(frame, text='Move when a slider is released', variable=self.live_var).grid(
            row=row + 2, column=0, columnspan=4, sticky='w', pady=(6, 0))
        return frame

    def _add_slider(self, frame, row, label, name, lo, hi):
        var = tk.DoubleVar(value=0.0)
        actual = tk.StringVar(value='-')
        ttk.Label(frame, text=label).grid(row=row, column=0, sticky='w')
        scale = tk.Scale(frame, variable=var, from_=lo, to=hi, resolution=0.01, orient='horizontal', length=260)
        scale.grid(row=row, column=1)
        scale.bind('<ButtonRelease-1>', lambda _e, i=len(self.sliders): self._on_release(i))
        ttk.Label(frame, textvariable=actual, width=8).grid(row=row, column=2)
        ttk.Button(frame, text='Move', width=6, command=lambda i=len(self.sliders): self._move_one(i)).grid(row=row, column=3)
        self.sliders.append({'name': name, 'var': var, 'actual': actual, 'scale': scale, 'label': label})

    def _set_slider_limits(self):
        k = self.node.kinematics
        for i, s in enumerate(self.sliders[:len(self.node.joint_names)]):
            s['scale'].configure(from_=round(k.lower[i], 2), to=round(k.upper[i], 2))

    def _move_one(self, i):
        s = self.sliders[i]
        if s['name'] == 'gripper':
            self.node.move_gripper(s['var'].get(), s['label'])
        else:
            self.node.move_joints([s['name']], [s['var'].get()], s['label'])

    def _on_release(self, i):
        if self.live_var.get():
            self._move_one(i)

    def _move_all(self):
        n = len(self.node.joint_names)
        self.node.move_joints(self.node.joint_names, [s['var'].get() for s in self.sliders[:n]], 'All motors')

    def _sync_sliders(self):
        q = self.node.arm_positions()
        if q is None:
            return
        for s, v in zip(self.sliders, q):
            s['var'].set(round(v, 2))
        g = self.node.gripper_position()
        if g is not None:
            self.sliders[-1]['var'].set(round(g, 2))

    def _stop(self):
        q = self.node.arm_positions()
        if q is not None:
            self.node.move_joints(self.node.joint_names, q, 'Stop')
            self._sync_sliders()

    # -------------------------------------------------------- cartesian panel
    def _build_cartesian_frame(self, parent):
        frame = ttk.LabelFrame(parent, text=' 2. Move the end effector (gripper tip) ', padding=8)
        ttk.Label(frame, text=f'Frame: {self.node.base_link}  ->  {self.node.tip_link}',
                  foreground='#555').grid(row=0, column=0, columnspan=4, sticky='w')

        ttk.Label(frame, text='').grid(row=1, column=0)
        ttk.Label(frame, text='Current').grid(row=1, column=1)
        ttk.Label(frame, text='Target').grid(row=1, column=2)
        self.cur_vars, self.target_vars = [], []
        for r, axis in enumerate(['X [mm]', 'Y [mm]', 'Z [mm]', 'Pitch [deg]']):
            ttk.Label(frame, text=axis).grid(row=r + 2, column=0, sticky='w')
            cur = tk.StringVar(value='-')
            ttk.Label(frame, textvariable=cur, width=9).grid(row=r + 2, column=1)
            tgt = tk.StringVar(value='0')
            ttk.Entry(frame, textvariable=tgt, width=9).grid(row=r + 2, column=2, padx=2)
            self.cur_vars.append(cur)
            self.target_vars.append(tgt)
        self.use_pitch = tk.BooleanVar(value=False)
        ttk.Checkbutton(frame, text='fix pitch\n(-90 = down)', variable=self.use_pitch).grid(row=5, column=3, sticky='w')

        buttons = ttk.Frame(frame)
        buttons.grid(row=6, column=0, columnspan=4, pady=(8, 0), sticky='w')
        ttk.Button(buttons, text='Target = current', command=self._copy_current).pack(side='left', padx=2)
        self.preview_btn = ttk.Button(buttons, text='Solve IK only', command=lambda: self._solve(send=False))
        self.preview_btn.pack(side='left', padx=2)
        self.go_btn = ttk.Button(buttons, text='Go to target', command=lambda: self._solve(send=True))
        self.go_btn.pack(side='left', padx=2)

        jog = ttk.LabelFrame(frame, text=' Jog ', padding=6)
        jog.grid(row=7, column=0, columnspan=4, sticky='we', pady=(10, 0))
        ttk.Label(jog, text='step [mm]').grid(row=0, column=0)
        self.step_var = tk.StringVar(value='20')
        ttk.Entry(jog, textvariable=self.step_var, width=5).grid(row=0, column=1, padx=4)
        for c, (axis, idx) in enumerate([('X', 0), ('Y', 1), ('Z', 2)]):
            ttk.Button(jog, text=f'{axis}+', width=4, command=lambda i=idx: self._jog(i, +1)).grid(row=0, column=2 + 2 * c)
            ttk.Button(jog, text=f'{axis}-', width=4, command=lambda i=idx: self._jog(i, -1)).grid(row=0, column=3 + 2 * c)

        self.ik_var = tk.StringVar(value='')
        ttk.Label(frame, textvariable=self.ik_var, wraplength=330, justify='left').grid(
            row=8, column=0, columnspan=4, sticky='w', pady=(8, 0))
        return frame

    def _current_pose(self):
        q = self.node.arm_positions()
        if q is None or self.node.kinematics is None:
            return None
        T = self.node.kinematics.fk(q)
        return list(T[:3, 3] * 1000.0) + [math.degrees(self.node.kinematics.pitch_of(T))]

    def _copy_current(self):
        pose = self._current_pose()
        if pose:
            for var, v in zip(self.target_vars, pose):
                var.set(f'{v:.1f}')

    def _jog(self, axis, sign):
        pose = self._current_pose()
        if pose is None:
            return
        try:
            step = float(self.step_var.get())
        except ValueError:
            return
        pose[axis] += sign * step
        for var, v in zip(self.target_vars, pose):
            var.set(f'{v:.1f}')
        self.use_pitch.set(True)  # jogging keeps the current tool angle
        self._solve(send=True)

    def _solve(self, send):
        if self.ik_busy:
            return
        k, q = self.node.kinematics, self.node.arm_positions()
        if k is None or q is None:
            self.ik_var.set('No robot_description / joint_states yet.')
            return
        try:
            x, y, z, pitch = (float(v.get()) for v in self.target_vars)
        except ValueError:
            self.ik_var.set('Please enter numbers for X, Y, Z and pitch.')
            return
        target = np.array([x, y, z]) / 1000.0
        target_pitch = math.radians(pitch) if self.use_pitch.get() else None
        self.ik_busy = True
        self.ik_var.set('Solving IK...')
        threading.Thread(target=self._ik_worker, args=(k, q, target, target_pitch, send), daemon=True).start()

    def _ik_worker(self, k, q, target, target_pitch, send):
        sol, _err, ok = k.ik(target, q, target_pitch)
        T = k.fk(sol)
        pos_miss = float(np.linalg.norm(T[:3, 3] - target)) * 1000.0
        pitch_miss = abs(math.degrees(k.pitch_of(T) - target_pitch)) if target_pitch is not None else 0.0
        self.root.after(0, lambda: self._ik_done(sol, ok, pos_miss, pitch_miss, send))

    def _ik_done(self, sol, ok, pos_miss, pitch_miss, send):
        self.ik_busy = False
        text = ', '.join(f'{v:.2f}' for v in sol)
        if not ok:
            self.ik_var.set(f'Target not reachable: best solution misses by {pos_miss:.0f} mm'
                            + (f' and {pitch_miss:.0f} deg pitch' if self.use_pitch.get() else '')
                            + '. Nothing was sent.\nTry a closer point, or switch "fix pitch" off.')
            return
        for s, v in zip(self.sliders, sol):
            s['var'].set(round(float(v), 2))
        if send:
            self.node.move_joints(self.node.joint_names, sol, 'Go to target')
            self.ik_var.set(f'IK solution sent [rad]: {text}')
        else:
            self.ik_var.set(f'IK solution [rad] (copied to the sliders, not sent): {text}')

    # ------------------------------------------------------------ refresh
    def _refresh(self):
        q = self.node.arm_positions()
        if q is not None:
            for s, v in zip(self.sliders, q):
                s['actual'].set(f'{v:+.2f}')
            g = self.node.gripper_position()
            if g is not None:
                self.sliders[-1]['actual'].set(f'{g:+.2f}')
        if not self.ready and q is not None and self.node.kinematics is not None:
            self.ready = True
            self._set_slider_limits()
            self._sync_sliders()
            self._copy_current()
            self.node.set_status('Ready.')
        pose = self._current_pose()
        if pose:
            for var, v in zip(self.cur_vars, pose):
                var.set(f'{v:.1f}')
        self.status_var.set('Status: ' + self.node.get_status())
        self.root.after(100, self._refresh)

    def run(self):
        self.root.mainloop()


def main():
    rclpy.init()
    node = KatanaGuiNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        KatanaGui(node).run()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
