"""Forward and inverse kinematics of the Katana, computed from the URDF (robot_description).

No MoveIt or KDL needed: the joint chain from base_link to tip_link is read from the URDF,
forward kinematics multiplies the joint transforms, and inverse kinematics uses damped
least squares (a Jacobian method) on the 5 arm joints, respecting the URDF joint limits.

The Katana has only 5 joints, so it can't reach every position *and* every orientation.
Two IK modes are offered:
  * position only (x, y, z): the solver picks the tool orientation,
  * position + pitch: also fixes the tool angle in the vertical plane
    (e.g. -90 deg = gripper pointing straight down), which 5 joints can do.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np


def _rot_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def _rot_axis(axis, angle):
    x, y, z = axis
    c, s, C = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def _homogeneous(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


class KatanaKinematics:
    def __init__(self, urdf_xml, joint_names, base_link='katana_base_link',
                 tip_link='katana_gripper_tool_frame'):
        self.joint_names = list(joint_names)
        self.base_link = base_link
        self.tip_link = tip_link
        root = ET.fromstring(urdf_xml)

        joints_by_child = {}
        for j in root.findall('joint'):
            origin = j.find('origin')
            xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
            rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
            axis_el = j.find('axis')
            axis = np.array([float(v) for v in (axis_el.get('xyz') if axis_el is not None else '1 0 0').split()])
            limit = j.find('limit')
            joints_by_child[j.find('child').get('link')] = {
                'name': j.get('name'),
                'type': j.get('type'),
                'parent': j.find('parent').get('link'),
                'origin': _homogeneous(_rot_rpy(*rpy), xyz),
                'axis': axis / np.linalg.norm(axis),
                'lower': float(limit.get('lower', '-3.14')) if limit is not None else -math.pi,
                'upper': float(limit.get('upper', '3.14')) if limit is not None else math.pi,
            }

        # walk from the tip back to the base
        chain = []
        link = tip_link
        while link != base_link:
            if link not in joints_by_child:
                raise ValueError(f'{tip_link} is not connected to {base_link} in the URDF')
            chain.append(joints_by_child[link])
            link = joints_by_child[link]['parent']
        self.chain = list(reversed(chain))

        movable = [j['name'] for j in self.chain if j['type'] in ('revolute', 'continuous')]
        missing = [n for n in self.joint_names if n not in movable]
        if missing:
            raise ValueError(f'joints {missing} are not between {base_link} and {tip_link}')
        self.lower = np.array([joints_by_child_by_name(joints_by_child, n)['lower'] for n in self.joint_names])
        self.upper = np.array([joints_by_child_by_name(joints_by_child, n)['upper'] for n in self.joint_names])

    # ------------------------------------------------------------------ FK
    def fk(self, q):
        """4x4 pose of tip_link in base_link for the arm joint angles q (len 5)."""
        values = dict(zip(self.joint_names, q))
        T = np.eye(4)
        for j in self.chain:
            T = T @ j['origin']
            if j['type'] in ('revolute', 'continuous'):
                T = T @ _homogeneous(_rot_axis(j['axis'], values.get(j['name'], 0.0)), [0, 0, 0])
        return T

    @staticmethod
    def pitch_of(T):
        """Angle of the tool z axis (approach direction) above the horizontal plane, in rad."""
        z = T[:3, 2]
        return math.atan2(z[2], math.hypot(z[0], z[1]))

    # ------------------------------------------------------------------ IK
    def _error(self, q, target_xyz, target_pitch):
        T = self.fk(q)
        err = list(np.asarray(target_xyz) - T[:3, 3])
        if target_pitch is not None:
            # weight: 1 rad of pitch error counts like 10 cm of position error
            err.append(0.1 * (target_pitch - self.pitch_of(T)))
        return np.array(err)

    def ik(self, target_xyz, q_start, target_pitch=None, tolerance=0.002, max_iterations=300, restarts=20, seed=0):
        """Damped-least-squares IK. Returns (q, error_norm, success).

        q_start: current joint angles (the solution closest to them is tried first).
        target_pitch: None for position-only IK, otherwise the tool pitch in rad.
        """
        # all 5 joints are used: in the katana_400_6m90G URDF the tool frame is offset
        # sideways from the wrist axis, so motor 5 also moves the tool position.
        rng = np.random.default_rng(seed)
        best_q, best_err = np.array(q_start, dtype=float), float('inf')
        starts = [np.clip(np.array(q_start, dtype=float), self.lower, self.upper)]
        starts += [rng.uniform(self.lower, self.upper) for _ in range(restarts)]
        for q in starts:
            q = q.copy()
            damping = 0.05
            for _ in range(max_iterations):
                e = self._error(q, target_xyz, target_pitch)
                if np.linalg.norm(e) < tolerance:
                    break
                # numeric Jacobian (5 joints -> cheap)
                J = np.zeros((len(e), len(q)))
                h = 1e-6
                for i in range(len(q)):
                    dq = q.copy()
                    dq[i] += h
                    J[:, i] = (self._error(q, target_xyz, target_pitch) - self._error(dq, target_xyz, target_pitch)) / h
                step = J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(len(e)), e)
                q = np.clip(q + step, self.lower, self.upper)
            err = float(np.linalg.norm(self._error(q, target_xyz, target_pitch)))
            if err < best_err - 1e-9:
                best_q, best_err = q, err
            if best_err < tolerance:
                break
        return best_q, best_err, best_err < tolerance * 2.5


def joints_by_child_by_name(joints_by_child, name):
    for j in joints_by_child.values():
        if j['name'] == name:
            return j
    raise KeyError(name)
