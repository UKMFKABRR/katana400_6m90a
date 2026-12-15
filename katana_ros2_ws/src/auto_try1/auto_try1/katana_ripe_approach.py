#!/usr/bin/env python3
"""Track a ripe FFB with a RealSense camera + YOLOv8 and move the Katana towards it.

ROS 2 port of katana_ripe_approach.py. The detection and tracking logic is unchanged;
only the ROS parts were replaced (rospy -> rclpy, goal topic -> action client).

    ros2 run auto_try1 katana_ripe_approach
    ros2 run auto_try1 katana_ripe_approach --ros-args -p model_path:=/path/to/best.pt

Keys in the image window: r = reset tracker, q or Esc = quit.
"""
import os

import rclpy
from rclpy.node import Node
import pyrealsense2 as rs
import numpy as np
import cv2
from ultralytics import YOLO
import cvzone
import math

from auto_try1.katana_arm import KatanaArm, spin_in_background

DEFAULT_MODEL = "/home/danielroe1/YOLOv8/weights/1stBatch.pt"
classNames = ["FFB STALK", "FROND", "RIPE FFB", "UNRIPE FFB"]

class KatanaObjectTracker(Node):
    def __init__(self):
        super().__init__('katana_object_tracker')
        self.arm = KatanaArm(self)  # joint_1..joint_6 -> katana joint names, see katana_arm.py
        self.model_path = self.declare_parameter('model_path', os.environ.get('KATANA_YOLO_MODEL', DEFAULT_MODEL)).value

        self.tracker_position1 = 0.0  # Initial horizontal tracker position
        self.tracker_position2 = 0.0  # Initial vertical tracker position
        self.tracker_position3 = 0.0  # Additional vertical tracker position if needed
        self.tracker_position4 = 0.0  # Additional vertical tracker position if needed
        self.tracker_position6 = 0.0  # Additional vertical tracker position if needed

    def calculate_joint_positions(self):
        self.get_logger().info("Tracker positions: {}, {}, {}, {}".format(self.tracker_position1, self.tracker_position2, self.tracker_position3, self.tracker_position4))
        joint_positions = [-2.079860 + self.tracker_position1, 2.167976 + self.tracker_position2,
                           -2.155649 + self.tracker_position3, -1.638769 + self.tracker_position4, -2.89218, 0.289218 + self.tracker_position6]
        self.get_logger().info("Calculated joint positions: {}".format(joint_positions))
        return joint_positions

    def move_arm_to_object(self):
        joint_positions = self.calculate_joint_positions()
        self.arm.move_to(joint_positions)
        self.get_logger().info("Moving the arm to track the object.")


def main():
    rclpy.init()
    tracker = KatanaObjectTracker()
    executor = spin_in_background(tracker)
    if not tracker.arm.wait_for_server():
        return

    # Initialize RealSense pipeline and configuration
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    pipe.start(cfg)

    tracker.get_logger().info(f'Loading YOLO model {tracker.model_path}')
    model = YOLO(tracker.model_path)
    try:
        track(tracker, pipe, model)
    finally:
        pipe.stop()
        cv2.destroyAllWindows()
        executor.shutdown()
        tracker.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def track(tracker, pipe, model):


    while rclpy.ok():
        # Capture frames from the RealSense camera
        frames = pipe.wait_for_frames()
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()

        # Convert frames to NumPy arrays
        color_image = np.asanyarray(color_frame.get_data())
        depth_image = np.asanyarray(depth_frame.get_data())
        depth_cm = cv2.applyColorMap(cv2.convertScaleAbs(depth_image, alpha=0.5), cv2.COLORMAP_JET)
        
        rows, cols, _ = color_image.shape

        center = int(cols / 2)
        y_center = int(rows/2)
    
    
        RightFrame = center + 100
        LeftFrame = center - 100
        UpperFrame = y_center - 165
        LowerFrame = y_center + 150

        # Use color_image for YOLO predictions
        result = model.predict(source=color_image, stream=True, iou=0.5, conf=0.4, device='cpu')
        detections = np.empty((0, 6))

        for r in result:
            boxes = r.boxes
            for box in boxes:
                x1, y1, x2, y2 = box.xyxy[0]
                x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)

                w, h = x2 - x1, y2 - y1
                if classNames[int(box.cls[0])] == "RIPE FFB":
                    conf = math.ceil((box.conf[0] * 100)) / 100
                    cls = int(box.cls[0])
                    currentClass = classNames[cls]
                    rx, ry = x2 - x1, y2 - y1
                    area = rx * ry
                    cx, cy = x1 + rx // 2, y1 + ry // 2

                    # Calculate distance from the center of the image
                    distance = math.sqrt((cx - color_frame.width / 2) ** 2 + (cy - color_frame.height / 2) ** 2)

                    cv2.line(color_image, (cx, 0), (cx, color_frame.height), (0, 0, 255), 2)
                    cv2.line(color_image, (0, cy), (color_frame.width, cy), (0, 0, 255), 2)
                    print("ID:", str(currentClass), "x pos:", cx, "and", "y pos:", cy, "Distance:", distance)
                    cvzone.putTextRect(color_image, f'{currentClass} {conf}', (max(0, x1), max(-15, y1)),scale=0.6, thickness=1, offset=1, colorR=(0, 0, 255))

                    currentArray = np.array([x1, y1, x2, y2, conf, distance])
                    detections = np.vstack((detections, currentArray))

        # Sort detections based on distance
        sorted_detections = detections[detections[:, 5].argsort()]
        object_detected = False
        # Process the nearest object first
        for det in sorted_detections:
            x1, y1, x2, y2, conf, distance = det[:6]

            # Example of obtaining depth value at the center of the image
            center_pixel = (color_frame.width // 2, color_frame.height // 2)
            depth_value = depth_frame.get_distance(center_pixel[0], center_pixel[1])

            # Use depth_value as needed
            print(f"Depth value at center: {depth_value} meters")

            # Get the size of the bounding box
            box_size = max(x2 - x1, y2 - y1)

            # Adjust threshold based on depth and size
            print("Area:", box_size)
            if depth_value >= 0.3:  # Adjust as needed
                cv2.circle(color_image, (int(cx), int(cy)), 20, (0, 0, 255), 3)
                tracker.tracker_position2 -= 0.015
                tracker.tracker_position3 += 0.01
                object_detected = True
            elif depth_value <= 0.3:
                cv2.circle(color_image, (int(cx), int(cy)), 20, (0, 255, 0), 3)
                tracker.tracker_position6 -= 0.129184
                object_detected = True
            else:
                print("no object detected")
            
            # Move the arm based on the object's position
            if cx < LeftFrame:
                tracker.tracker_position1 += 0.01
                tracker.get_logger().info("moving to the left")
            elif cx > RightFrame:
                tracker.tracker_position1 -= 0.01
                tracker.get_logger().info("moving to the right")
            #elif x_medium >= LeftFrame and x_medium <= RightFrame:
                #tracker.tracker_position =0
                #tracker.get_logger().info("object is center")
            
            if cy < UpperFrame:
                tracker.tracker_position3 += 0.02
                tracker.tracker_position4 += 0.006
                tracker.get_logger().info("Upper")
            elif cy > LowerFrame:
                tracker.tracker_position2 += 0.006
                tracker.tracker_position3 -= 0.02
                tracker.tracker_position4 -= 0.06
                tracker.get_logger().info("Lower")
            elif cy >= UpperFrame and cy <= LowerFrame:
                tracker.get_logger().info("Center y")    

            tracker.move_arm_to_object()

        key = cv2.waitKey(1)
        if key == ord('r'):  # ord('r') returns the Unicode code point for 'r'
            tracker.tracker_position1 = 0.0
            tracker.tracker_position2 = 0.0
            tracker.tracker_position3 = 0.0
            tracker.tracker_position4 = 0.0
            tracker.tracker_position6 = 0.0
            tracker.get_logger().info("Tracker position reset to 0.")
            tracker.move_arm_to_object()

            
        if key == 27:
            break           

        # Display images
        cv2.imshow('Color Image', color_image)
        cv2.imshow('Depth Image', depth_cm)

        if cv2.waitKey(1) == ord('q'):
            break

if __name__ == '__main__':
    main()
