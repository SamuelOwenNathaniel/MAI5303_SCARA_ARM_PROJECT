#!/usr/bin/env python3
"""
SCARA vision → IK controller (FINAL)

Uses YOUR calibration:
  (u=320, v=240)  -> (x=0, y=0)
  x = Sx * (v - 240)
  y = Sy * (u - 320)

Fixes:
- Correct pixel→world mapping
- Filters noisy detections
- Requires stability before commanding
- CLAMPS target to reachable workspace (no IK spam)
"""

import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from cv_bridge import CvBridge
import time




class ScaraBrain(Node):
    def __init__(self):
        super().__init__("scara_brain")

        # ---------------- ROS ----------------
        self.cmd_pub = self.create_publisher(
            JointTrajectory,
            "/arm_position_controller/joint_trajectory",
            10
        )

        self.sub = self.create_subscription(
            Image,
            "/camera/image",
            self.image_callback,
            10
        )

        self.br = CvBridge()

        # ------------- Robot geometry -------------
        self.L1 = 0.25
        self.L2 = 0.20
        self.max_reach = self.L1 + self.L2 - 0.01  # safety margin

        # ------------- YOUR CALIBRATION -------------
        self.u0 = 320.0
        self.v0 = 240.0

        # Scales (slightly corrected to match workspace)
        self.scale_x = -0.00318   # Pixel V → World X
        self.scale_y = -0.00316   # Pixel U → World Y

        # ------------- Detection -------------
        self.lower_red1 = np.array([0, 100, 100])
        self.upper_red1 = np.array([10, 255, 255])
        self.lower_red2 = np.array([170, 100, 100])
        self.upper_red2 = np.array([180, 255, 255])
        self.min_area = 500

        # ------------- Control gating -------------
        self.min_send_period = 0.5  # seconds
        self.last_send_time = self.get_clock().now()

        self.alpha = 0.2
        self.filtered_xy = None

        self.stable_eps = 0.005
        self.stable_needed = 5
        self.stable_count = 0
        self.last_goal = None
        self.first_motion = True ###to pause at start.
        self.z_command = 0.05

        self.get_logger().info("SCARA vision controller running.")

    # ---------------- Pixel → World ----------------
    def pixel_to_world(self, u, v):
        x = self.scale_x * (v - self.v0)
        y = self.scale_y * (u - self.u0)
        return x, y

    # ---------------- IK ----------------
    def calculate_ik(self, x, y):
        d = math.hypot(x, y)

        if d > self.max_reach:
            scale = self.max_reach / d
            x *= scale
            y *= scale

        cos_q2 = (x*x + y*y - self.L1*self.L1 - self.L2*self.L2) / (2*self.L1*self.L2)
        cos_q2 = max(-1.0, min(1.0, cos_q2))

        q2 = math.acos(cos_q2)
        alpha = math.atan2(y, x)
        beta = math.atan2(self.L2 * math.sin(q2), self.L1 + self.L2 * math.cos(q2))
        q1 = alpha - beta

        return q1, q2, x, y

    # ---------------- Command ----------------
    def send_command(self, q1, q2):
        msg = JointTrajectory()
        msg.joint_names = ["joint1", "joint2", "joint3"]

        pt = JointTrajectoryPoint()
        pt.positions = [q1, q2, self.z_command]
        pt.time_from_start.sec = 1

        msg.points.append(pt)
        self.cmd_pub.publish(msg)

    # ---------------- Callback ----------------
    def image_callback(self, msg):
        frame = self.br.imgmsg_to_cv2(msg, "bgr8")
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        mask = (
            cv2.inRange(hsv, self.lower_red1, self.upper_red1) |
            cv2.inRange(hsv, self.lower_red2, self.upper_red2)
        )

        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

        best = None
        best_area = 0
        for c in contours:
            area = cv2.contourArea(c)
            if area > self.min_area and area > best_area:
                best_area = area
                best = c

        if best is None:
            self.stable_count = max(0, self.stable_count - 1)
            return

        M = cv2.moments(best)
        if M["m00"] == 0:
            return

        u = M["m10"] / M["m00"]
        v = M["m01"] / M["m00"]

        x, y = self.pixel_to_world(u, v)

        # ---- Low-pass filter ----
        meas = np.array([x, y])
        if self.filtered_xy is None:
            self.filtered_xy = meas
        else:
            self.filtered_xy = (1 - self.alpha) * self.filtered_xy + self.alpha * meas

        fx, fy = self.filtered_xy

        # ---- Stability gate ----
        if self.last_goal is None:
            self.last_goal = (fx, fy)

        if math.hypot(fx - self.last_goal[0], fy - self.last_goal[1]) < self.stable_eps:
            self.stable_count += 1
        else:
            self.stable_count = 0
            self.last_goal = (fx, fy)

        now = self.get_clock().now()
        dt = (now - self.last_send_time).nanoseconds * 1e-9

        # ---- Debug overlay ----
        cv2.circle(frame, (int(u), int(v)), 5, (0,255,0), -1)
        cv2.putText(
            frame,
            f"pix=({int(u)},{int(v)}) world=({fx:.3f},{fy:.3f}) stable={self.stable_count}/{self.stable_needed}",
            (10,30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,255,255), 2
        )

        if self.stable_count >= self.stable_needed and dt >= self.min_send_period:
            q1, q2, rx, ry = self.calculate_ik(fx, fy)
            self.send_command(q1, q2)
            self.last_send_time = now
            self.stable_count = 0

        cv2.imshow("Detection Feed", frame)
        cv2.imshow("Mask Debug", mask)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = ScaraBrain()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
