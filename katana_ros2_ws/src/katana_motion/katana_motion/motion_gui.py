#!/usr/bin/env python3
"""Katana motion GUI (Tkinter): shapes (circle, figure 8, square) and teach & playback.

    ros2 launch katana_motion katana_motion.launch.py simulation:=true   # no robot
    ros2 launch katana_motion katana_motion.launch.py                    # real arm

Teach & playback on the real arm: press "Release brake" (switches the motors off, HOLD THE ARM,
it will sag), move the arm by hand, press "Record point" at each pose (or use continuous
recording), press "Brake ON", then "Play". In simulation there are no motors to switch off,
so pose the arm with the jog buttons instead.
"""
import json
import math
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor

from katana_gui.kinematics import KatanaKinematics
from katana_motion import paths
from katana_motion.robot import GRIPPER_CLOSED, GRIPPER_OPEN, KatanaRobot, StopRequested

GRIPPER_MID = (GRIPPER_OPEN + GRIPPER_CLOSED) / 2.0
JOINT_LABELS = ['M1 base pan', 'M2 shoulder', 'M3 elbow', 'M4 wrist pitch', 'M5 wrist roll']


class MotionGui:
    def __init__(self, robot):
        self.robot = robot
        self.kin = None
        self.worker = None
        self.points = []            # taught points: {'q': [5 floats], 'gripper': 'open'|'closed'}
        self.recording = False
        self.brake_released = False

        self.root = tk.Tk()
        self.root.title('Katana motion programs')
        self.root.protocol('WM_DELETE_WINDOW', self.root.quit)
        main = ttk.Frame(self.root, padding=8)
        main.grid(sticky='nsew')

        top = ttk.Frame(main)
        top.grid(row=0, column=0, sticky='we')
        self.pose_var = tk.StringVar(value='Waiting for the katana node...')
        ttk.Label(top, textvariable=self.pose_var, width=70).pack(side='left')
        tk.Button(top, text='STOP', bg='#c0392b', fg='white', activebackground='#e74c3c', width=10,
                  font=('TkDefaultFont', 11, 'bold'), command=self.stop).pack(side='right')

        notebook = self.notebook = ttk.Notebook(main)
        notebook.grid(row=1, column=0, sticky='nsew', pady=6)
        notebook.add(self._build_shapes_tab(notebook), text='  Shapes  ')
        notebook.add(self._build_teach_tab(notebook), text='  Teach & playback  ')

        self.status_var = tk.StringVar(value='')
        ttk.Label(main, textvariable=self.status_var, foreground='#1f4e79', wraplength=640,
                  justify='left').grid(row=2, column=0, sticky='w')
        self.root.after(200, self._refresh)

    # ================================================================ helpers
    def status(self, text):
        self.root.after(0, lambda: self.status_var.set(text))
        self.robot.get_logger().info(text)

    def current_tip(self):
        q = self.robot.arm_positions()
        if q is None or self.kin is None:
            return None, None
        T = self.kin.fk(q)
        return T[:3, 3], self.kin.pitch_of(T)

    def run_job(self, name, job):
        """Run a motion program in a worker thread (the GUI stays responsive)."""
        if self.worker is not None and self.worker.is_alive():
            self.status('Busy. Press STOP first.')
            return
        self.robot.stop_event.clear()

        def wrapper():
            try:
                if self.robot.has_motor_services():
                    self.robot.motors_on()      # make sure the brake is on before moving
                    self.brake_released = False
                message = job()
                self.status(message or f'{name}: finished.')
            except StopRequested:
                self.status(f'{name}: stopped.')
            except Exception as e:  # noqa: BLE001 - report every problem in the GUI
                self.status(f'{name}: {e}')

        self.status(f'{name}: running...')
        self.worker = threading.Thread(target=wrapper, daemon=True)
        self.worker.start()

    def stop(self):
        self.robot.stop()
        self.recording = False
        self.rec_btn.configure(text='Start continuous recording')
        self.status('STOP: holding the current position.')

    # ================================================================ shapes tab
    def _build_shapes_tab(self, parent):
        tab = ttk.Frame(parent, padding=10)

        ttk.Label(tab, text='Motion').grid(row=0, column=0, sticky='w')
        self.shape_var = tk.StringVar(value='Circle')
        ttk.Combobox(tab, textvariable=self.shape_var, values=list(paths.SHAPES), state='readonly',
                     width=18).grid(row=0, column=1, sticky='w')
        ttk.Label(tab, text='Plane').grid(row=1, column=0, sticky='w')
        self.plane_var = tk.StringVar(value='Horizontal (X-Y)')
        ttk.Combobox(tab, textvariable=self.plane_var, values=list(paths.PLANES), state='readonly',
                     width=18).grid(row=1, column=1, sticky='w')

        self.size_var = tk.StringVar(value='100')
        self.loop_time_var = tk.StringVar(value='8')
        self.loops_var = tk.StringVar(value='2')
        for r, (label, var) in enumerate([('Size [mm]', self.size_var),
                                          ('Time per loop [s]', self.loop_time_var),
                                          ('Loops', self.loops_var)], start=2):
            ttk.Label(tab, text=label).grid(row=r, column=0, sticky='w')
            ttk.Entry(tab, textvariable=var, width=8).grid(row=r, column=1, sticky='w')

        center = ttk.LabelFrame(tab, text=' Center of the shape [mm] (base frame) ', padding=6)
        center.grid(row=0, column=2, rowspan=5, sticky='nw', padx=(20, 0))
        self.center_vars = [tk.StringVar(value='0') for _ in range(3)]
        for c, axis in enumerate('XYZ'):
            ttk.Label(center, text=axis).grid(row=0, column=2 * c)
            ttk.Entry(center, textvariable=self.center_vars[c], width=7).grid(row=0, column=2 * c + 1, padx=(2, 8))
        ttk.Button(center, text='Center = current gripper position',
                   command=self._center_from_current).grid(row=1, column=0, columnspan=6, pady=(6, 0), sticky='w')
        self.keep_pitch = tk.BooleanVar(value=False)
        ttk.Checkbutton(center, text='Keep tool angle constant (smaller reachable area)',
                        variable=self.keep_pitch).grid(row=2, column=0, columnspan=6, sticky='w', pady=(6, 0))

        buttons = ttk.Frame(tab)
        buttons.grid(row=6, column=0, columnspan=3, sticky='w', pady=(12, 0))
        ttk.Button(buttons, text='Check path (no motion)', command=lambda: self._shape(run=False)).pack(side='left', padx=2)
        ttk.Button(buttons, text='Run motion', command=lambda: self._shape(run=True)).pack(side='left', padx=2)
        ttk.Label(tab, text='The arm first moves to the start point of the shape, then follows it smoothly.',
                  foreground='#555').grid(row=7, column=0, columnspan=3, sticky='w', pady=(8, 0))
        return tab

    def _center_from_current(self):
        xyz, _ = self.current_tip()
        if xyz is not None:
            for var, v in zip(self.center_vars, xyz * 1000.0):
                var.set(f'{v:.0f}')

    def _shape(self, run):
        if self.kin is None or self.robot.arm_positions() is None:
            self.status('No robot_description / joint_states yet.')
            return
        try:
            center = np.array([float(v.get()) for v in self.center_vars]) / 1000.0
            size = float(self.size_var.get()) / 1000.0
            loop_time = float(self.loop_time_var.get())
            loops = max(1, int(self.loops_var.get()))
        except ValueError:
            self.status('Please enter numbers for size, time, loops and center.')
            return
        shape, plane = self.shape_var.get(), self.plane_var.get()
        _, pitch_now = self.current_tip()
        pitch = pitch_now if self.keep_pitch.get() else None

        def job():
            self.status(f'{shape}: solving inverse kinematics for the path...')
            xyz = paths.SHAPES[shape](center, size, plane)
            joints, error = paths.solve_path(self.kin, xyz, self.robot.arm_positions(), pitch)
            if error:
                raise RuntimeError(error)
            durations = paths.segment_durations(joints, total_time=loop_time)
            actual = sum(durations)
            note = '' if actual <= loop_time * 1.05 else f' (slowed down to {actual:.1f} s per loop to respect motor speeds)'
            if not run:
                return f'{shape}: path OK, {len(joints)} points, {actual:.1f} s per loop{note}. Press "Run motion".'
            self.status(f'{shape}: moving to the start point...')
            self.robot.move_joints(joints[0])
            for k in range(loops):
                self.status(f'{shape}: loop {k + 1} of {loops}{note}')
                self.robot.follow(joints, durations)

        self.run_job(shape, job)

    # ================================================================ teach tab
    def _build_teach_tab(self, parent):
        tab = ttk.Frame(parent, padding=10)

        brake = ttk.LabelFrame(tab, text=' 1. Motor brake ', padding=6)
        brake.grid(row=0, column=0, sticky='nwe')
        tk.Button(brake, text='Release brake\n(motors OFF, move by hand)', bg='#f5b041', width=24,
                  command=self._release_brake).grid(row=0, column=0, padx=2)
        tk.Button(brake, text='Brake ON\n(motors ON, hold position)', bg='#58d68d', width=24,
                  command=self._brake_on).grid(row=0, column=1, padx=2)
        self.brake_var = tk.StringVar(value='')
        ttk.Label(brake, textvariable=self.brake_var, wraplength=420).grid(row=1, column=0, columnspan=2, sticky='w', pady=(4, 0))

        jog = ttk.LabelFrame(tab, text=' Jog (also works in simulation) ', padding=6)
        jog.grid(row=1, column=0, sticky='nwe', pady=(8, 0))
        self.jog_joint = tk.StringVar(value=JOINT_LABELS[0])
        ttk.Combobox(jog, textvariable=self.jog_joint, values=JOINT_LABELS, state='readonly', width=15).grid(row=0, column=0)
        self.jog_step = tk.StringVar(value='5')
        ttk.Entry(jog, textvariable=self.jog_step, width=4).grid(row=0, column=1, padx=(6, 0))
        ttk.Label(jog, text='deg').grid(row=0, column=2)
        ttk.Button(jog, text='-', width=3, command=lambda: self._jog(-1)).grid(row=0, column=3, padx=2)
        ttk.Button(jog, text='+', width=3, command=lambda: self._jog(+1)).grid(row=0, column=4, padx=2)
        ttk.Button(jog, text='Open gripper', command=lambda: self._gripper(GRIPPER_OPEN)).grid(row=1, column=0, pady=(6, 0), sticky='w')
        ttk.Button(jog, text='Close gripper', command=lambda: self._gripper(GRIPPER_CLOSED)).grid(row=1, column=1, columnspan=4, pady=(6, 0), sticky='w')

        rec = ttk.LabelFrame(tab, text=' 2. Record ', padding=6)
        rec.grid(row=0, column=1, rowspan=3, sticky='nsew', padx=(10, 0))
        tk.Button(rec, text='RECORD point', fg='#c0392b', width=18, command=self._record_point).grid(row=0, column=0, sticky='w')
        self.rec_btn = ttk.Button(rec, text='Start continuous recording', command=self._toggle_recording)
        self.rec_btn.grid(row=0, column=1, sticky='w', padx=4)
        self.listbox = tk.Listbox(rec, height=10, width=58, font=('TkFixedFont', 9))
        self.listbox.grid(row=1, column=0, columnspan=2, pady=4)
        row = ttk.Frame(rec)
        row.grid(row=2, column=0, columnspan=2, sticky='w')
        for text, cmd in [('Go to selected', self._goto_selected), ('Delete', self._delete_selected),
                          ('Clear all', self._clear), ('Save...', self._save), ('Load...', self._load)]:
            ttk.Button(row, text=text, command=cmd).pack(side='left', padx=1)

        play = ttk.LabelFrame(tab, text=' 3. Playback ', padding=6)
        play.grid(row=2, column=0, sticky='nwe', pady=(8, 0))
        ttk.Label(play, text='Speed %').grid(row=0, column=0, sticky='w')
        self.speed_var = tk.IntVar(value=50)
        tk.Scale(play, variable=self.speed_var, from_=10, to=100, resolution=10, orient='horizontal',
                 length=150).grid(row=0, column=1, columnspan=2, sticky='w')
        ttk.Label(play, text='Repeat').grid(row=1, column=0, sticky='w')
        self.repeat_var = tk.StringVar(value='1')
        ttk.Entry(play, textvariable=self.repeat_var, width=4).grid(row=1, column=1, sticky='w')
        self.smooth_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(play, text='Smooth (pass through points)\noff = stop at every point',
                        variable=self.smooth_var).grid(row=2, column=0, columnspan=3, sticky='w')
        tk.Button(play, text='PLAY', bg='#5dade2', width=12, command=self._play).grid(row=3, column=0, columnspan=3, pady=(6, 0), sticky='w')
        return tab

    def _release_brake(self):
        if not self.robot.has_motor_services():
            self.brake_var.set('Simulation: there are no motors to switch off. Use the jog buttons to pose the arm.')
            return
        if not messagebox.askyesno('Release brake', 'All motors will switch OFF and the arm will sag.\n\n'
                                   'Hold the arm with your hand before pressing Yes.\n\nSwitch motors off?'):
            return
        if self.robot.motors_off():
            self.brake_released = True
            self.brake_var.set('Brake RELEASED: move the arm by hand and press "Record point". '
                               'Press "Brake ON" before letting go.')
        else:
            self.brake_var.set('Could not switch the motors off (service switch_motors_off failed).')

    def _brake_on(self):
        if not self.robot.has_motor_services():
            self.brake_var.set('Simulation: the arm always holds its position.')
            return
        if self.robot.motors_on():
            self.brake_released = False
            self.brake_var.set('Brake ON: motors hold the current position.')
        else:
            self.brake_var.set('Could not switch the motors on (service switch_motors_on failed).')

    def _jog(self, sign):
        q = self.robot.arm_positions()
        if q is None:
            return
        if self.brake_released:
            self.status('Press "Brake ON" before jogging.')
            return
        try:
            step = math.radians(float(self.jog_step.get()))
        except ValueError:
            return
        i = JOINT_LABELS.index(self.jog_joint.get())
        q = list(q)
        q[i] = float(np.clip(q[i] + sign * step, self.kin.lower[i], self.kin.upper[i])) if self.kin else q[i] + sign * step
        self.run_job('Jog', lambda: self.robot.move_joints(q))

    def _gripper(self, position):
        self.run_job('Gripper', lambda: self.robot.set_gripper(position))

    def _snapshot(self):
        q = self.robot.arm_positions()
        g = self.robot.gripper_position()
        if q is None:
            return None
        return {'q': [round(v, 4) for v in q], 'gripper': 'open' if (g is None or g > GRIPPER_MID) else 'closed'}

    def _point_text(self, i, p):
        xyz = ''
        if self.kin is not None:
            x, y, z = self.kin.fk(p['q'])[:3, 3] * 1000.0
            xyz = f'({x:5.0f},{y:5.0f},{z:5.0f}) mm  '
        return f'{i + 1:3d}  {xyz}gripper {p["gripper"]}'

    def _redraw_list(self):
        self.listbox.delete(0, 'end')
        for i, p in enumerate(self.points):
            self.listbox.insert('end', self._point_text(i, p))
        self.listbox.see('end')

    def _record_point(self):
        p = self._snapshot()
        if p:
            self.points.append(p)
            self._redraw_list()
            self.status(f'Recorded point {len(self.points)}.')

    def _toggle_recording(self):
        self.recording = not self.recording
        self.rec_btn.configure(text='Stop continuous recording' if self.recording else 'Start continuous recording')
        if self.recording:
            self.status('Recording: a point is stored whenever the arm has moved (5 times per second).')
            self._record_tick()

    def _record_tick(self):
        if not self.recording:
            return
        p = self._snapshot()
        if p:
            last = self.points[-1] if self.points else None
            if last is None or last['gripper'] != p['gripper'] or \
                    np.max(np.abs(np.array(last['q']) - np.array(p['q']))) > 0.03:
                self.points.append(p)
                self._redraw_list()
        self.root.after(200, self._record_tick)

    def _selected(self):
        sel = self.listbox.curselection()
        return sel[0] if sel else None

    def _goto_selected(self):
        i = self._selected()
        if i is not None:
            p = self.points[i]
            self.run_job(f'Go to point {i + 1}', lambda: (self.robot.move_joints(p['q']), self._set_gripper_state(p)))

    def _delete_selected(self):
        i = self._selected()
        if i is not None:
            del self.points[i]
            self._redraw_list()

    def _clear(self):
        if self.points and messagebox.askyesno('Clear', f'Delete all {len(self.points)} recorded points?'):
            self.points = []
            self._redraw_list()

    def _save(self):
        name = filedialog.asksaveasfilename(defaultextension='.json', filetypes=[('Katana program', '*.json')])
        if name:
            with open(name, 'w') as f:
                json.dump({'joint_names': self.robot.joint_names, 'points': self.points}, f, indent=1)
            self.status(f'Saved {len(self.points)} points to {name}')

    def _load(self):
        name = filedialog.askopenfilename(filetypes=[('Katana program', '*.json')])
        if name:
            with open(name) as f:
                self.points = json.load(f)['points']
            self._redraw_list()
            self.status(f'Loaded {len(self.points)} points from {name}')

    def _set_gripper_state(self, p):
        g = self.robot.gripper_position()
        want = GRIPPER_OPEN if p['gripper'] == 'open' else GRIPPER_CLOSED
        if g is None or abs(g - want) > 0.1:
            self.robot.set_gripper(want)

    def _play(self):
        if len(self.points) < 1:
            self.status('Record some points first.')
            return
        try:
            repeat = max(1, int(self.repeat_var.get()))
        except ValueError:
            repeat = 1
        speed = self.speed_var.get() / 100.0
        smooth = self.smooth_var.get()
        pts = [dict(p) for p in self.points]

        def job():
            for r in range(repeat):
                self.status(f'Playback {r + 1}/{repeat}: moving to point 1...')
                self.robot.move_joints(pts[0]['q'])
                self._set_gripper_state(pts[0])
                i = 0
                while i < len(pts) - 1:
                    # run up to the next gripper change (or one point at a time if not smooth)
                    j = i + 1
                    if smooth:
                        while j < len(pts) - 1 and pts[j + 1]['gripper'] == pts[i]['gripper']:
                            j += 1
                    waypoints = [p['q'] for p in pts[i:j + 1]]
                    self.status(f'Playback {r + 1}/{repeat}: points {i + 1} to {j + 1} of {len(pts)}')
                    self.robot.follow(waypoints, paths.segment_durations(waypoints, speed=speed))
                    self._set_gripper_state(pts[j])
                    i = j

        self.run_job('Playback', job)

    # ================================================================ refresh
    def _refresh(self):
        if self.kin is None and self.robot.urdf:
            try:
                self.kin = KatanaKinematics(self.robot.urdf, self.robot.joint_names)
                self._center_from_current()
            except Exception as e:  # noqa: BLE001
                self.status(f'Cannot use robot_description: {e}')
        xyz, pitch = self.current_tip()
        if xyz is not None:
            g = self.robot.gripper_position()
            mode = 'BRAKE RELEASED' if self.brake_released else ('real arm' if self.robot.has_motor_services() else 'simulation')
            self.pose_var.set(f'Gripper tip: X {xyz[0] * 1000:5.0f}  Y {xyz[1] * 1000:5.0f}  Z {xyz[2] * 1000:5.0f} mm   '
                              f'pitch {math.degrees(pitch):4.0f} deg   gripper {"open" if g is None or g > GRIPPER_MID else "closed"}'
                              f'   [{mode}]')
        self.root.after(200, self._refresh)

    def run(self):
        self.root.mainloop()


def main():
    rclpy.init()
    robot = KatanaRobot()
    executor = MultiThreadedExecutor()
    executor.add_node(robot)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        MotionGui(robot).run()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
