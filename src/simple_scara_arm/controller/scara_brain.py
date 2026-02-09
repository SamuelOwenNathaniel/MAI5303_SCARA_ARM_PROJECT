#!/usr/bin/env python3

import math
import time
import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Empty
from ros_gz_interfaces.msg import EntityFactory

from cv_bridge import CvBridge
from sensor_msgs.msg import JointState


class ScaraBrain(Node):

    def wait_for_joint_states(self):
        self.get_logger().info("Waiting for joint_states...")
        while self.current_joint_positions is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info("Joint states received.")


  
    def go_home(self):
        self.get_logger().info("Homing robot (Z → XY)...")

        # STEP 1: Raise Z ONLY

        traj = JointTrajectory()
        traj.joint_names = ["joint1", "joint2", "joint3"]

        pt = JointTrajectoryPoint()
        q1_cur, q2_cur, z_cur = self.current_joint_positions

        pt.positions = [q1_cur, q2_cur, self.Z_HOME]
        pt.time_from_start.sec = 2
        traj.points.append(pt)

        self.cmd_pub.publish(traj)
        time.sleep(2.2)

        # STEP 2: Rotate XY to home
       
        traj = JointTrajectory()
        traj.joint_names = ["joint1", "joint2", "joint3"]

        pt = JointTrajectoryPoint()
        pt.positions = [0.0, 0.0, self.Z_HOME]
        pt.time_from_start.sec = 2
        traj.points.append(pt)

        self.cmd_pub.publish(traj)
        time.sleep(2.2)

        self.get_logger().info("Home position reached.")



    def __init__(self):
        super().__init__("scara_brain")

        self.current_joint_positions = None

        self.Z_TOP = 0.15   # SAME as initial safe height when robot is spawned


        self.get_logger().info("SCARA vision controller running.")


        # ROS interfaces
     
        self.cmd_pub = self.create_publisher(
            JointTrajectory,
            "/arm_position_controller/joint_trajectory",
            10
        )

        self.image_sub = self.create_subscription(
            Image,
            "/camera/image",
            self.image_callback,
            10
        )


        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            10
        )


        # EntityFactory attach/detach
        self.attach_pub = self.create_publisher(
            EntityFactory,
            #Empty,
            "/scara/attach",
            10
        )

        self.detach_pub = self.create_publisher(
            Empty,
            "/scara/detach",
            10
        )

        self.bridge = CvBridge()

        # -------------------------------------------------
        # Robot geometry
        # -------------------------------------------------
        self.L1 = 0.25
        self.L2 = 0.20

        # -------------------------------------------------
        # Camera calibration
        # -------------------------------------------------
        self.u0 = 320.0
        self.v0 = 240.0
        self.scale_x = -0.00318  
        self.scale_y = -0.00316

        # -------------------------------------------------
        # Detection parameters
        # -------------------------------------------------
        self.lower_red1 = np.array([0, 100, 100])
        self.upper_red1 = np.array([10, 255, 255])
        self.lower_red2 = np.array([170, 100, 100])
        self.upper_red2 = np.array([180, 255, 255])
        self.min_area = 500

        # -------------------------------------------------
        # Stability filtering
        # -------------------------------------------------
        self.alpha = 0.2
        self.filtered_xy = None
        self.last_goal = None
        self.stable_eps = 0.005
        self.stable_needed = 5
        self.stable_count = 0

        # -------------------------------------------------
        # Pick & place parameters
        # -------------------------------------------------
        self.Z_HOVER = 0.05
        self.Z_PICK  = 0.145
        self.Z_DROP  = 0.145
        self.Z_HOME  = self.Z_TOP #0.05

        self.BIN_X = 0.00
        self.BIN_Y = -0.40

        # -------------------------------------------------
        # Execution gating
        # -------------------------------------------------
        self.is_busy = False
        self.pick_done = False

        # Ensure clean start (detach once after startup)
        #self.create_timer(1.0, self.detach_object)
       
       
        #self._startup_detach_done = False
        #self.create_timer(1.0, self._startup_detach_once)

        # ------------------------------------
        # HARD RESET Z ON EVERY NODE START
        # ------------------------------------
        self.is_busy = True

        self.wait_for_joint_states()
        self.wait_for_controller()   #  ADD THIS
        self.force_z_top()            #  NOW IT WILL EXECUTE

        self.is_busy = False



    # =================================================
    # Utility functions
    # =================================================

    def wait_for_controller(self):
        self.get_logger().info("Waiting for arm_position_controller...")
        while True:
            topics = self.get_topic_names_and_types()
            if any("/arm_position_controller/joint_trajectory" in t for t, _ in topics):
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        time.sleep(0.5)
        self.get_logger().info("Controller is ready.")



    def force_z_top(self):
        self.get_logger().info("Forcing Z to top position...")

        traj = JointTrajectory()
        traj.joint_names = ["joint1", "joint2", "joint3"]

        q1_cur, q2_cur, z_cur = self.current_joint_positions

        pt = JointTrajectoryPoint()
        pt.positions = [q1_cur, q2_cur, self.Z_TOP]
        pt.time_from_start.sec = 2

        traj.points.append(pt)
        self.cmd_pub.publish(traj)

        time.sleep(2.2)

    
    def joint_state_callback(self, msg):
        if not msg.position:
            return
        self.current_joint_positions = msg.position



    def pixel_to_world(self, u, v):
        x = self.scale_x * (v - self.v0)
        y = self.scale_y * (u - self.u0)
        return x, y

    def calculate_ik(self, x, y):
        r = math.hypot(x, y)
        r = min(r, self.L1 + self.L2 - 1e-3)

        cos_q2 = (r*r - self.L1*self.L1 - self.L2*self.L2) / (2*self.L1*self.L2)
        cos_q2 = max(-1.0, min(1.0, cos_q2))

        q2 = math.acos(cos_q2)
        q1 = math.atan2(y, x) - math.atan2(
            self.L2 * math.sin(q2),
            self.L1 + self.L2 * math.cos(q2)
        )

        return q1, q2

    """def move_robot(self, q1, q2, z):
        traj = JointTrajectory()
        traj.joint_names = ["joint1", "joint2", "joint3"]

        pt = JointTrajectoryPoint()
        pt.positions = [float(q1), float(q2), float(z)]
        pt.time_from_start.sec = 1

        traj.points.append(pt)
        self.cmd_pub.publish(traj)"""


    def move_robot(self, q1=None, q2=None, z=None, duration=1.0):
        traj = JointTrajectory()
        traj.joint_names = ["joint1", "joint2", "joint3"]

        pt = JointTrajectoryPoint()

        # Start from current state
        q1_cur, q2_cur, z_cur = self.current_joint_positions

        pt.positions = [
            q1 if q1 is not None else q1_cur,
            q2 if q2 is not None else q2_cur,
            z  if z  is not None else z_cur,
        ]

        pt.time_from_start.sec = int(duration)
        traj.points.append(pt)

        self.cmd_pub.publish(traj)



    # =================================================
    # Attach / Detach (EntityFactory)
    # =================================================

    
    def attach_object(self, model_name = "test_tube"):
        msg = EntityFactory()
        msg.name = model_name
        self.attach_pub.publish(msg)
        self.get_logger().info(f"Requested ATTACH for: {model_name}")

    def detach_object(self):
        msg = Empty()
        self.detach_pub.publish(msg)
        self.get_logger().info("DETACH requested")

    # =================================================
    # Pick & Place sequence
    # =================================================

    def execute_pick_and_place(self, x, y):
        self.is_busy = True

        q1, q2 = self.calculate_ik(x, y)

        # Hover
        self.move_robot(q1, q2, self.Z_HOVER)
        time.sleep(2.0)

        # Lower
        self.move_robot(q1, q2, self.Z_PICK)
        time.sleep(1.0)

        # Attach
        self.attach_object()
        time.sleep(1.0)

        # Lift
        self.move_robot(q1, q2, self.Z_HOVER)
        time.sleep(1.5)

        # Move to bin
        b1, b2 = self.calculate_ik(self.BIN_X, self.BIN_Y)
        self.move_robot(b1, b2, self.Z_HOVER)
        time.sleep(2.0)

        # Lower to drop
        self.move_robot(b1, b2, self.Z_DROP)
        time.sleep(1.0)

        # Detach
        self.detach_object()
        time.sleep(1.0)

        # Lift and home
        self.move_robot(b1, b2, self.Z_HOVER)
        time.sleep(1.0)
        self.move_robot(0.0, 0.0, self.Z_HOME)

        self.pick_done = True
        self.is_busy = False
        self.get_logger().info("Pick and place complete.")

    # =================================================
    # Vision callback
    # =================================================

    def image_callback(self, msg):
        if self.is_busy or self.pick_done:
            return

        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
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
                best = c
                best_area = area

        if best is None:
            self.stable_count = max(0, self.stable_count - 1)
            return

        M = cv2.moments(best)
        if M["m00"] == 0:
            return

        u = M["m10"] / M["m00"]
        v = M["m01"] / M["m00"]

        x, y = self.pixel_to_world(u, v)

        # Low-pass filter
        if self.filtered_xy is None:
            self.filtered_xy = np.array([x, y])
        else:
            self.filtered_xy = (1 - self.alpha) * self.filtered_xy + self.alpha * np.array([x, y])

        fx, fy = self.filtered_xy

        if self.last_goal is None:
            self.last_goal = (fx, fy)

        if math.hypot(fx - self.last_goal[0], fy - self.last_goal[1]) < self.stable_eps:
            self.stable_count += 1
        else:
            self.stable_count = 0
            self.last_goal = (fx, fy)

        if self.stable_count >= self.stable_needed:
            self.execute_pick_and_place(fx, fy)


def main():
    rclpy.init()
    node = ScaraBrain()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
