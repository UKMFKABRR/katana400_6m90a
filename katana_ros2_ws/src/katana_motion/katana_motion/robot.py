"""Blocking ROS 2 client for the katana node, used by the motion GUI from a worker thread.

All calls block until the robot has finished (or until stop() is called), so motion programs
can be written as simple sequential Python code.
"""
import threading
import time

from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory, GripperCommand
from katana_msgs.action import JointMovement
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Empty
from trajectory_msgs.msg import JointTrajectoryPoint

GRIPPER_OPEN = 0.30
GRIPPER_CLOSED = -0.44

# The KNI move buffer holds 16 spline segments; longer paths are sent in pieces.
MAX_SEGMENTS = 15


class StopRequested(Exception):
    pass


class KatanaRobot(Node):
    def __init__(self):
        super().__init__('katana_motion')
        self.joint_names = self.declare_parameter('katana_joints', [
            'katana_motor1_pan_joint', 'katana_motor2_lift_joint', 'katana_motor3_lift_joint',
            'katana_motor4_lift_joint', 'katana_motor5_wrist_roll_joint']).value
        self.gripper_joint_names = self.declare_parameter('katana_gripper_joints', [
            'katana_r_finger_joint', 'katana_l_finger_joint']).value

        self._lock = threading.Lock()
        self._positions = {}
        self.urdf = None
        self.stop_event = threading.Event()
        self._active_goal = None

        self.create_subscription(JointState, 'joint_states', self._on_joint_states, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self._on_description, latched)

        self.move_client = ActionClient(self, JointMovement, 'katana_arm_controller/joint_movement_action')
        self.traj_client = ActionClient(self, FollowJointTrajectory, 'katana_arm_controller/follow_joint_trajectory')
        self.gripper_client = ActionClient(self, GripperCommand, 'gripper_grasp_posture_controller')
        self.motors_off_client = self.create_client(Empty, 'switch_motors_off')
        self.motors_on_client = self.create_client(Empty, 'switch_motors_on')

    # -------------------------------------------------------------- state
    def _on_joint_states(self, msg):
        with self._lock:
            for n, p in zip(msg.name, msg.position):
                self._positions[n] = p

    def _on_description(self, msg):
        self.urdf = msg.data

    def arm_positions(self):
        with self._lock:
            if not all(n in self._positions for n in self.joint_names):
                return None
            return [self._positions[n] for n in self.joint_names]

    def gripper_position(self):
        with self._lock:
            return self._positions.get(self.gripper_joint_names[0])

    def connected(self):
        return self.move_client.server_is_ready()

    # -------------------------------------------------------------- motors / brake
    def has_motor_services(self):
        """False in simulation (the simulated katana has no motors to switch)."""
        return self.motors_off_client.service_is_ready()

    def motors_off(self):
        return self._call_empty(self.motors_off_client)

    def motors_on(self):
        return self._call_empty(self.motors_on_client)

    def _call_empty(self, client):
        if not client.service_is_ready():
            return False
        future = client.call_async(Empty.Request())
        return self._wait(future, timeout=5.0) is not None

    # -------------------------------------------------------------- blocking moves
    def stop(self):
        """Cancel whatever runs and hold the arm where it is."""
        self.stop_event.set()
        goal = self._active_goal
        if goal is not None:
            goal.cancel_goal_async()
        q = self.arm_positions()
        if q is not None:
            g = JointMovement.Goal()
            g.joint_goal.name = list(self.joint_names)
            g.joint_goal.position = [float(v) for v in q]
            self.move_client.send_goal_async(g)

    def move_joints(self, q, timeout=60.0):
        goal = JointMovement.Goal()
        goal.joint_goal.name = list(self.joint_names)
        goal.joint_goal.position = [float(v) for v in q]
        return self._run_goal(self.move_client, goal, timeout, 'move')

    def set_gripper(self, position, timeout=15.0):
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        return self._run_goal(self.gripper_client, goal, timeout, 'gripper')

    def follow(self, waypoints, durations, timeout_extra=10.0):
        """Smooth motion through joint waypoints. waypoints[0] should be the current position.

        durations[i] = time from waypoints[i] to waypoints[i+1]. Long paths are split into
        pieces of MAX_SEGMENTS segments (the arm briefly stops between pieces).
        """
        i = 0
        while i < len(waypoints) - 1:
            j = min(i + MAX_SEGMENTS, len(waypoints) - 1)
            current = self.arm_positions()
            pts = [current] + [list(w) for w in waypoints[i + 1:j + 1]]
            durs = durations[i:j]
            self._follow_piece(pts, durs, sum(durs) + timeout_extra)
            i = j

    def _follow_piece(self, pts, durs, timeout):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.joint_names)
        t = 0.0
        for k, p in enumerate(pts):
            if k > 0:
                t += durs[k - 1]
            point = JointTrajectoryPoint()
            point.positions = [float(v) for v in p]
            if len(pts) == 2:  # a single segment: give zero velocities (stop at both ends)
                point.velocities = [0.0] * len(p)
            point.time_from_start = Duration(seconds=t).to_msg()
            goal.trajectory.points.append(point)
        self._run_goal(self.traj_client, goal, timeout, 'trajectory')

    def _run_goal(self, client, goal, timeout, what):
        if self.stop_event.is_set():
            raise StopRequested()
        if not client.wait_for_server(timeout_sec=2.0):
            raise RuntimeError('katana node not running')
        handle = self._wait(client.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            raise RuntimeError(f'{what} goal rejected')
        self._active_goal = handle
        try:
            result = self._wait(handle.get_result_async(), timeout)
        finally:
            self._active_goal = None
        if self.stop_event.is_set():
            raise StopRequested()
        if result is None:
            handle.cancel_goal_async()
            raise RuntimeError(f'{what} timed out')
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'{what} failed (status {result.status}); is the target within reach?')
        return result.result

    def _wait(self, future, timeout):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                return None
            time.sleep(0.02)
        return future.result()
