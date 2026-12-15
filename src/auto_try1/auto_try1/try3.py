#!/usr/bin/env python3
"""Move the Katana to fixed joint positions A-D from the keyboard (ROS 2 port of try3.py).

    ros2 run auto_try1 try3
"""
import rclpy
from rclpy.node import Node

from auto_try1.katana_arm import KatanaArm, spin_in_background


class KatanaTeleopKey(Node):
    def __init__(self):
        super().__init__('katana_try3')
        self.arm = KatanaArm(self)

        self.position_a = [-2.964169, 2.128878, -2.155649, -2.931880, -2.89218, 0.289218]  # Joint positions for Position A
        self.position_b = [-2.005738, 0.556759, -1.609733, -1.063955, -2.979372, 0.289218]  # Joint positions for Position B
        self.position_c = [-2.005738, 0.556759, -1.609733, -1.063955, -2.979372, -0.374267]  # Joint positions for Position C
        self.position_d = [-2.005738, 1.056759, -1.609733, -1.063955, -2.979372, -0.374267]  # Joint positions for Position D

    def move_arm_to_position(self, joint_positions):
        self.arm.move_to(joint_positions)
        self.get_logger().info('Sent goal to move the arm to the specified position.')

    def keyboard_loop(self):
        positions = {'1': ('A', self.position_a), '2': ('B', self.position_b),
                     '3': ('C', self.position_c), '4': ('D', self.position_d)}
        while rclpy.ok():
            user_input = input("Press '1' for Position A, '2' for Position B, '3' for Position C, "
                               "'4' for Position D, or 'q' to quit: ").strip()
            if user_input in positions:
                name, joints = positions[user_input]
                self.get_logger().info(f'Moving to Position {name}...')
                self.move_arm_to_position(joints)
            elif user_input == 'q':
                self.get_logger().info('Quitting the Katana Teleoperation node...')
                break
            else:
                self.get_logger().warn("Invalid input. Press '1', '2', '3', '4', or 'q'.")


def main():
    rclpy.init()
    node = KatanaTeleopKey()
    executor = spin_in_background(node)
    try:
        if node.arm.wait_for_server():
            node.keyboard_loop()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
