"""Small helper shared by the auto_try1 scripts.

ROS 1 scripts published a JointMovementActionGoal on
/katana_arm_controller/joint_movement_action/goal. ROS 2 actions have no "goal" topic,
so we use an rclpy ActionClient instead. Like before, sending a new goal while the arm
is still moving replaces (preempts) the old goal.
"""
import threading

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from katana_msgs.action import JointMovement

# joint_1..joint_6 of the scripts -> Katana joint names
JOINT_NAMES = [
    'katana_motor1_pan_joint',
    'katana_motor2_lift_joint',
    'katana_motor3_lift_joint',
    'katana_motor4_lift_joint',
    'katana_motor5_wrist_roll_joint',
    'katana_r_finger_joint',  # the gripper (both fingers are driven by motor 6)
]


class KatanaArm:
    def __init__(self, node):
        self._node = node
        self._client = ActionClient(node, JointMovement, '/katana_arm_controller/joint_movement_action')

    def wait_for_server(self, timeout_sec=30.0):
        self._node.get_logger().info('Waiting for the katana node (joint_movement_action)...')
        ok = self._client.wait_for_server(timeout_sec=timeout_sec)
        if not ok:
            self._node.get_logger().error(
                'katana node not found. Start it first: ros2 launch katana katana.launch.py')
        return ok

    def move_to(self, joint_positions):
        """Send joint positions (joint_1, joint_2, ...) without waiting for the movement to end."""
        goal = JointMovement.Goal()
        goal.joint_goal.name = JOINT_NAMES[:len(joint_positions)]
        goal.joint_goal.position = [float(p) for p in joint_positions]
        return self._client.send_goal_async(goal)


def spin_in_background(node):
    """Spin the node in a thread so the script's own loop (input(), camera, ...) can block."""
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    return executor
