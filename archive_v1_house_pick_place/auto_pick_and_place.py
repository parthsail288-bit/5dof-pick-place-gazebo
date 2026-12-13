#!/usr/bin/env python3
import time
import math
import threading
import subprocess
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import Empty
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


ARM_JOINTS = [
    "base_rotation_joint",
    "shoulder_joint",
    "elbow_joint",
    "wrist_pitch_joint",
    "wrist_joint",
]
GRIPPER_JOINTS = [
    "gripper",
    "gear_arm_2_joint",
    "link_1_joint",
    "link_2_joint",
    "link_3_joint",
    "link_4_joint",
    "left_grip_tip_joint",
    "right_grip_tip_joint",
]

# Exact Calibrated Gripper & Pick-and-Place Parameters
OPEN_ANGLE = 0.5500
CLOSE_ANGLE = -0.2094

BOX_START_X = 0.0210
BOX_START_Y = -0.2103
BOX_START_Z = 0.7890
BOX_YAW = 0.0815

# Brown Basket placed on opposite/right side of the green cube
# Brown Basket placed on opposite side of the green cube
BASKET_X = 0.1850
BASKET_Y = -0.1750
BASKET_Z = 0.7700
DROP_BASE_ANGLE = 0.1500

qz_val = math.sin(BOX_YAW / 2.0)
qw_val = math.cos(BOX_YAW / 2.0)


def make_gripper_dict(angle):
    """Drives all 8 joints of the 4-bar parallel linkage together so no link ever detaches."""
    a = float(angle)
    return {
        "gripper": a,
        "gear_arm_2_joint": -a,
        "link_1_joint": a,
        "link_2_joint": a,
        "link_3_joint": -a,
        "link_4_joint": -a,
        "left_grip_tip_joint": -a,
        "right_grip_tip_joint": a,
    }


class GreenBoxPickAndPlaceHUD(Node):
    def __init__(self):
        super().__init__("green_box_pick_and_place")

        self.live_joints = {j: 0.0 for j in ARM_JOINTS + GRIPPER_JOINTS}
        self.create_subscription(JointState, "/joint_states", self._js_cb, 10)

        self._arm_client = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        self._grip_client = ActionClient(
            self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory"
        )

        self._attach_pub = self.create_publisher(Empty, "/gripper/attach_object", 10)
        self._detach_pub = self.create_publisher(Empty, "/gripper/detach_object", 10)

        # Pseudo-Camera & HUD Telemetry State
        self.box_attached = False
        self.box_in_basket = False
        self.box_world_pos = [BOX_START_X, BOX_START_Y, BOX_START_Z]
        self.current_step_name = "0. SYSTEM INITIALIZING"
        self.current_step_idx = 0
        self.total_steps = 13
        self.is_running_cycle = False
        self.show_overlays = True

        self.get_logger().info("Waiting for '/arm_controller' and '/gripper_controller'...")
        self._arm_client.wait_for_server()
        self._grip_client.wait_for_server()

        for _ in range(30):
            rclpy.spin_once(self, timeout_sec=0.05)
            if len(self.live_joints) >= 5:
                break
        self.get_logger().info("Connected! Launching Pseudo-Camera YOLOv8 HUD & Pick-and-Place...")

    def _js_cb(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.live_joints[name] = pos

    def get_gripper_world_xy(self):
        """Computes live 3D (x, y, z) of the gripper jaws from live joint angles for the Pseudo-Cam."""
        b = self.live_joints.get("base_rotation_joint", 0.0)
        s = self.live_joints.get("shoulder_joint", 0.0)
        e = self.live_joints.get("elbow_joint", 0.0)
        w = self.live_joints.get("wrist_pitch_joint", 0.0)

        pitch_sum = s * 0.65 + e * 0.145 + w * 0.05
        reach = max(0.03, 0.2113 * math.sin(pitch_sum / 0.285 * (math.pi / 2.0))) if pitch_sum > 0.01 else 0.03
        reach = min(0.26, reach)

        # Flip sign to '+' so positive base rotation (b = +0.1500) sweeps right into (0.1850, -0.1750)
        theta = -math.pi / 2.0 + (b + 0.4500) * 1.25 + 0.0995
        gx = reach * math.cos(theta)
        gy = reach * math.sin(theta)
        gz = 0.770 + max(0.019, 0.28 - pitch_sum * 0.92)
        return gx, gy, gz

    def _send_gz_empty(self, topic_name):
        subprocess.run(
            ["gz", "topic", "-t", topic_name, "-m", "gz.msgs.Empty", "-p", ""],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    def reset_green_box(self):
        self.detach_box()
        self.box_in_basket = False
        self.box_world_pos = [BOX_START_X, BOX_START_Y, BOX_START_Z]
        time.sleep(0.35)
        req = (
            f'name: "green_box", '
            f'position: {{x: {BOX_START_X:.4f}, y: {BOX_START_Y:.4f}, z: {BOX_START_Z:.4f}}}, '
            f'orientation: {{x: 0.0, y: 0.0, z: {qz_val:.4f}, w: {qw_val:.4f}}}'
        )
        for _ in range(2):
            subprocess.run(
                [
                    "gz", "service", "-s", "/world/pick_place_world/set_pose",
                    "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                    "--timeout", "500", "--req", req,
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            time.sleep(0.15)

    def attach_box(self):
        msg = Empty()
        for _ in range(4):
            self._attach_pub.publish(msg)
            time.sleep(0.02)
        for _ in range(2):
            self._send_gz_empty("/gripper/attach_object")
            time.sleep(0.05)
        self.box_attached = True
        self.get_logger().info("   --> [GRASPED]: Green Box held snugly between blue fingers!")

    def detach_box(self):
        msg = Empty()
        for _ in range(4):
            self._detach_pub.publish(msg)
            time.sleep(0.02)
        for _ in range(2):
            self._send_gz_empty("/gripper/detach_object")
            time.sleep(0.05)
        self.box_attached = False

    def move_smooth(self, group_name, target_dict, step_name, step_idx, duration_sec=2.0, num_steps=18):
        self.current_step_name = step_name
        self.current_step_idx = step_idx
        self.get_logger().info(f"=== {step_name} ===")

        client = self._arm_client if group_name == "arm" else self._grip_client
        joint_order = ARM_JOINTS if group_name == "arm" else GRIPPER_JOINTS

        start_dict = {j: self.live_joints.get(j, 0.0) for j in joint_order}

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_order

        for i in range(1, num_steps + 1):
            alpha = i / float(num_steps)
            s = 0.5 * (1.0 - math.cos(math.pi * alpha))
            pt = JointTrajectoryPoint()
            pt.positions = [
                start_dict[j] + (float(target_dict[j]) - start_dict[j]) * s
                for j in joint_order
            ]
            pt.velocities = [0.0] * len(joint_order)
            t = duration_sec * alpha
            sec = int(t)
            nanosec = int((t - sec) * 1e9)
            pt.time_from_start = Duration(sec=sec, nanosec=nanosec)
            goal.trajectory.points.append(pt)

        send_event = threading.Event()
        gh_box = []
        fut = client.send_goal_async(goal)
        fut.add_done_callback(lambda f: (gh_box.append(f.result()), send_event.set()))
        send_event.wait(timeout=3.0)

        if not gh_box or not gh_box[0].accepted:
            self.get_logger().error(f"Goal rejected: {step_name}")
            return False

        res_event = threading.Event()
        res_fut = gh_box[0].get_result_async()
        res_fut.add_done_callback(lambda _: res_event.set())
        res_event.wait(timeout=duration_sec + 3.0)

        self.get_logger().info(f"--> DONE: {step_name}")
        time.sleep(0.25)
        return True

    def run_cycle(self):
        if self.is_running_cycle:
            return
        self.is_running_cycle = True
        try:
            # 1. Reset Arm to Home & Place Green Box at Exact Finger-Pocket Center
            self.detach_box()
            self.move_smooth("gripper", make_gripper_dict(0.0), "1. Reset Gripper Neutral", 1, 1.0)
            self.move_smooth("arm", {j: 0.0 for j in ARM_JOINTS}, "2. Move Arm to Home Pose", 2, 1.8)
            self.reset_green_box()
            time.sleep(0.4)

            # 2. Rotate Base & Hover Directly Above the Green Box
            self.move_smooth(
                "arm",
                {
                    "base_rotation_joint": -0.4500,
                    "shoulder_joint": 0.0911,
                    "elbow_joint": 0.7288,
                    "wrist_pitch_joint": 0.0202,
                    "wrist_joint": 0.0,
                },
                "3. Vision Lock -> Hover Above Green Box",
                3,
                1.8,
            )

            # 3. Open Gripper Jaws
            self.move_smooth("gripper", make_gripper_dict(OPEN_ANGLE), "4. Open Gripper Jaws", 4, 1.0)

            # 4. Bend Down to Table so Both Blue Fingers Surround the Green Box Center
            self.move_smooth(
                "arm",
                {
                    "base_rotation_joint": -0.4500,
                    "shoulder_joint": 0.1571,
                    "elbow_joint": 1.2566,
                    "wrist_pitch_joint": 0.0349,
                    "wrist_joint": 0.0,
                },
                "5. Descend to Surround Green Box",
                5,
                2.0,
            )
            time.sleep(0.3)

            # 5. Close Both Blue Fingers Snugly Onto the Green Box Sides & Lock Grasp
            self.move_smooth("gripper", make_gripper_dict(CLOSE_ANGLE), "6. Close Gripper on Green Box", 6, 1.0)
            time.sleep(0.5)
            self.attach_box()
            time.sleep(0.25)

            # 6. Lift Green Box Up Off the Table
            self.move_smooth(
                "arm",
                {
                    "base_rotation_joint": -0.4500,
                    "shoulder_joint": 0.0911,
                    "elbow_joint": 0.7288,
                    "wrist_pitch_joint": 0.0202,
                    "wrist_joint": 0.0,
                },
                "7. Lift Green Box Up Off Table",
                7,
                1.8,
            )

            # 7. Carry Green Box to Opposite-Side Brown Container Box (DROP_BASE_ANGLE = -1.0500)
            self.move_smooth(
                "arm",
                {
                    "base_rotation_joint": DROP_BASE_ANGLE,
                    "shoulder_joint": 0.0911,
                    "elbow_joint": 0.7288,
                    "wrist_pitch_joint": 0.0202,
                    "wrist_joint": 0.0,
                },
                "8. Carry Green Box to Brown Box",
                8,
                2.2,
            )

            # 8. Lower Gripper Into the Brown Box
            self.move_smooth(
                "arm",
                {
                    "base_rotation_joint": DROP_BASE_ANGLE,
                    "shoulder_joint": 0.1194,
                    "elbow_joint": 0.9550,
                    "wrist_pitch_joint": 0.0265,
                    "wrist_joint": 0.0,
                },
                "9. Lower Green Box Into Brown Box",
                9,
                1.6,
            )
            time.sleep(0.25)

            # 9. Open Gripper & Drop Green Box Inside the Brown Box
            self.detach_box()
            self.box_in_basket = True
            self.box_world_pos = [BASKET_X, BASKET_Y, BASKET_Z + 0.025]
            self.move_smooth("gripper", make_gripper_dict(OPEN_ANGLE), "10. Open Gripper (Release Box)", 10, 1.0)
            self.get_logger().info("   --> [RELEASED]: Green Box placed inside Brown Box!")
            time.sleep(0.6)

            # 10. Lift Clear, Close Gripper, and Return to Home Pose
            self.move_smooth(
                "arm",
                {
                    "base_rotation_joint": DROP_BASE_ANGLE,
                    "shoulder_joint": 0.0911,
                    "elbow_joint": 0.7288,
                    "wrist_pitch_joint": 0.0202,
                    "wrist_joint": 0.0,
                },
                "11. Lift Gripper Clear of Brown Box",
                11,
                1.4,
            )
            self.move_smooth("gripper", make_gripper_dict(0.0), "12. Close Gripper Neutral", 12, 1.0)
            self.move_smooth("arm", {j: 0.0 for j in ARM_JOINTS}, "13. Return Arm to Initial Home Pose", 13, 1.8)
            self.current_step_name = "CYCLE COMPLETE (PRESS [SPACE] TO RE-RUN)"
        finally:
            self.is_running_cycle = False


# -------------------------------------------------------------------------
# Synthetic Overhead Camera & YOLOv8 Cyber-HUD Renderer
# -------------------------------------------------------------------------
def world_to_cam_px(wx, wy):
    """Maps 3D tabletop coordinates (wx, wy) in meters to 640x480 overhead camera pixels."""
    u = int(320 + wx * 920.0)
    v = int(190 - (wy + 0.05) * 920.0)
    return u, v


def cam_px_to_world(u, v):
    wx = (u - 320) / 920.0
    wy = -0.05 - (v - 190) / 920.0
    return wx, wy


def draw_pseudo_camera_and_hud(node: GreenBoxPickAndPlaceHUD):
    win_name = "5-DOF AI Vision & YOLOv8 Virtual Camera Dashboard"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win_name, 1080, 540)

    fps_history = deque(maxlen=60)
    prev_t = time.time()
    frame_id = 0

    while rclpy.ok():
        t0 = time.time()
        frame_id += 1

        gx, gy, gz = node.get_gripper_world_xy()
        if node.box_attached:
            node.box_world_pos = [gx, gy, gz - 0.01]
        elif node.box_in_basket:
            node.box_world_pos = [BASKET_X, BASKET_Y, BASKET_Z + 0.025]
        else:
            node.box_world_pos = [BOX_START_X, BOX_START_Y, BOX_START_Z]

        bx, by, bz = node.box_world_pos

        cam_img = np.zeros((480, 640, 3), dtype=np.uint8)
        cam_img[:] = (118, 168, 202)

        if node.show_overlays:
            for x_m in np.arange(-0.30, 0.35, 0.05):
                px1, py1 = world_to_cam_px(x_m, 0.12)
                px2, py2 = world_to_cam_px(x_m, -0.42)
                cv2.line(cam_img, (px1, py1), (px2, py2), (108, 155, 188), 1)
            for y_m in np.arange(-0.40, 0.15, 0.05):
                px1, py1 = world_to_cam_px(-0.35, y_m)
                px2, py2 = world_to_cam_px(0.35, y_m)
                cv2.line(cam_img, (px1, py1), (px2, py2), (108, 155, 188), 1)

            base_u, base_v = world_to_cam_px(0.0, 0.0)
            cv2.circle(cam_img, (base_u, base_v), int(0.255 * 920), (95, 140, 170), 1, cv2.LINE_AA)

        # Draw Hollow Brown Basket at (BASKET_X, BASKET_Y)
        bu, bv = world_to_cam_px(BASKET_X, BASKET_Y)
        b_half = int(0.065 * 920)
        cv2.rectangle(cam_img, (bu - b_half + 5, bv - b_half + 5), (bu + b_half + 5, bv + b_half + 5), (70, 95, 115), -1)
        cv2.rectangle(cam_img, (bu - b_half, bv - b_half), (bu + b_half, bv + b_half), (40, 82, 135), -1)
        cv2.rectangle(cam_img, (bu - b_half + 8, bv - b_half + 8), (bu + b_half - 8, bv + b_half - 8), (30, 62, 105), -1)
        cv2.putText(cam_img, "DROP ZONE (BASKET)", (bu - 58, bv - b_half - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (40, 60, 80), 1, cv2.LINE_AA)

        # Draw Green Box at (bx, by)
        ox, oy = world_to_cam_px(bx, by)
        box_px = int(0.018 * 920)
        shadow_offset = int((bz - 0.770) * 140)
        cv2.rectangle(
            cam_img,
            (ox - box_px + shadow_offset, oy - box_px + shadow_offset),
            (ox + box_px + shadow_offset, oy + box_px + shadow_offset),
            (80, 115, 140),
            -1,
        )
        cv2.rectangle(cam_img, (ox - box_px, oy - box_px), (ox + box_px, oy + box_px), (40, 215, 45), -1)
        cv2.rectangle(cam_img, (ox - box_px, oy - box_px), (ox + box_px, oy + box_px), (25, 145, 30), 2)

        hsv = cv2.cvtColor(cam_img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([40, 100, 100]), np.array([85, 255, 255]))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        det_cx, det_cy = ox, oy
        det_wx, det_wy = bx, by
        det_conf = 0.99

        if contours:
            c = max(contours, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(c)
            det_cx, det_cy = x + w // 2, y + h // 2
            det_wx, det_wy = cam_px_to_world(det_cx, det_cy)

            pad = 8
            x1, y1, x2, y2 = x - pad, y - pad, x + w + pad, y + h + pad
            cv2.rectangle(cam_img, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(cam_img, (det_cx, det_cy), 4, (0, 0, 255), -1)

            lbl = f"green_box {det_conf:.2f}"
            (tw, th), _ = cv2.getTextSize(lbl, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            cv2.rectangle(cam_img, (x1, y1 - th - 8), (x1 + tw + 8, y1), (0, 200, 0), -1)
            cv2.putText(cam_img, lbl, (x1 + 4, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)

        base_u, base_v = world_to_cam_px(0.0, 0.0)
        gu, gv = world_to_cam_px(gx, gy)
        elbow_u, elbow_v = int(base_u * 0.45 + gu * 0.55), int(base_v * 0.45 + gv * 0.55)

        if node.show_overlays:
            cv2.line(cam_img, (gu, gv), (det_cx, det_cy), (0, 255, 255), 1, cv2.LINE_AA)
            cv2.line(cam_img, (det_cx, det_cy), (bu, bv), (255, 200, 0), 1, cv2.LINE_AA)

        cv2.circle(cam_img, (base_u, base_v), 28, (230, 230, 230), -1, cv2.LINE_AA)
        cv2.circle(cam_img, (base_u, base_v), 22, (210, 110, 25), -1, cv2.LINE_AA)
        cv2.line(cam_img, (base_u, base_v), (elbow_u, elbow_v), (215, 115, 25), 14, cv2.LINE_AA)
        cv2.line(cam_img, (elbow_u, elbow_v), (gu, gv), (225, 125, 30), 10, cv2.LINE_AA)
        cv2.circle(cam_img, (elbow_u, elbow_v), 8, (30, 30, 30), -1, cv2.LINE_AA)

        grip_ang = node.live_joints.get("gripper", 0.0)
        jaw_spread = int(14 + grip_ang * 14)
        arm_angle = math.atan2(gv - base_v, gu - base_u)
        perp_x = -math.sin(arm_angle)
        perp_y = math.cos(arm_angle)
        dir_x = math.cos(arm_angle)
        dir_y = math.sin(arm_angle)

        for sign in (-1, 1):
            f_start = (int(gu + perp_x * jaw_spread * sign), int(gv + perp_y * jaw_spread * sign))
            f_end = (int(f_start[0] + dir_x * 18), int(f_start[1] + dir_y * 18))
            cv2.line(cam_img, (gu, gv), f_start, (240, 240, 240), 4, cv2.LINE_AA)
            cv2.line(cam_img, f_start, f_end, (220, 115, 25), 5, cv2.LINE_AA)

        cv2.drawMarker(cam_img, (320, 240), (60, 60, 60), cv2.MARKER_CROSS, 20, 1)
        cv2.rectangle(cam_img, (10, 10), (275, 38), (20, 20, 20), -1)
        cv2.circle(cam_img, (24, 24), 5, (0, 0, 255) if (frame_id // 15) % 2 == 0 else (0, 120, 255), -1)
        cv2.putText(cam_img, "CAM_01: OVERHEAD_PSEUDO_FEED", (36, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (230, 230, 230), 1, cv2.LINE_AA)

        canvas = np.zeros((540, 1080, 3), dtype=np.uint8)
        canvas[:] = (18, 20, 24)

        canvas[30:510, 20:660] = cam_img
        cv2.rectangle(canvas, (20, 30), (660, 510), (70, 80, 95), 2)

        cv2.putText(
            canvas,
            f"ACTIVE TASK: {node.current_step_name}",
            (25, 530),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (0, 230, 255),
            1,
            cv2.LINE_AA,
        )

        px = 680
        cv2.rectangle(canvas, (675, 20), (1065, 520), (28, 31, 38), -1)
        cv2.rectangle(canvas, (675, 20), (1065, 520), (60, 70, 85), 1)

        cv2.putText(canvas, "5-DOF VISION & CONTROL HUD", (px + 12, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.line(canvas, (px + 12, 58), (1050, 58), (80, 90, 105), 1)

        state_str = "GRASP LOCKED (CARRYING)" if node.box_attached else ("PLACED IN BASKET" if node.box_in_basket else "TARGET LOCKED (TABLE)")
        state_col = (0, 200, 255) if node.box_attached else ((255, 180, 0) if node.box_in_basket else (0, 255, 100))
        cv2.putText(canvas, f"VISION STATUS : {state_str}", (px + 12, 84), cv2.FONT_HERSHEY_SIMPLEX, 0.45, state_col, 1, cv2.LINE_AA)
        cv2.putText(canvas, f"DETECTED CLASS: GREEN_BOX (Conf: {det_conf*100:.1f}%)", (px + 12, 108), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (210, 215, 220), 1, cv2.LINE_AA)

        cv2.putText(canvas, "3D SPATIAL COORDINATE MATRIX", (px + 12, 142), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 220, 255), 1, cv2.LINE_AA)
        cv2.line(canvas, (px + 12, 150), (1050, 150), (60, 70, 85), 1)

        err_px_x = det_cx - 320
        err_px_y = 240 - det_cy
        tcp_dist_mm = math.hypot(gx - det_wx, gy - det_wy) * 1000.0

        cv2.putText(canvas, f"Pixel Offset (dX, dY) : ({err_px_x:+d} px, {err_px_y:+d} px)", (px + 12, 172), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (190, 240, 255), 1, cv2.LINE_AA)
        cv2.putText(canvas, f"Object World (X, Y, Z): ({det_wx:+.3f}, {det_wy:+.3f}, {bz:.3f}) m", (px + 12, 194), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (190, 240, 255), 1, cv2.LINE_AA)
        cv2.putText(canvas, f"Gripper TCP  (X, Y, Z): ({gx:+.3f}, {gy:+.3f}, {gz:.3f}) m", (px + 12, 216), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (190, 240, 255), 1, cv2.LINE_AA)
        cv2.putText(canvas, f"TCP-to-Target Error   : {tcp_dist_mm:.1f} mm  | Yaw: {math.degrees(BOX_YAW):+.1f} deg", (px + 12, 238), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (100, 255, 180), 1, cv2.LINE_AA)

        cv2.putText(canvas, "LIVE 5-DOF JOINT TELEMETRY (RAD)", (px + 12, 272), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 220, 255), 1, cv2.LINE_AA)
        cv2.line(canvas, (px + 12, 280), (1050, 280), (60, 70, 85), 1)

        short_names = ["J1 Base Pan", "J2 Shoulder", "J3 Elbow   ", "J4 Wrist P ", "J5 Gripper "]
        j_keys = ["base_rotation_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "gripper"]
        for idx_j, (label_j, key_j) in enumerate(zip(short_names, j_keys)):
            val = node.live_joints.get(key_j, 0.0)
            y_row = 302 + idx_j * 22
            cv2.putText(canvas, f"{label_j}: {val:+.2f}", (px + 12, y_row), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (210, 210, 210), 1, cv2.LINE_AA)
            bar_x1, bar_x2 = px + 155, 1045
            bar_mid = (bar_x1 + bar_x2) // 2
            cv2.rectangle(canvas, (bar_x1, y_row - 10), (bar_x2, y_row - 1), (45, 50, 60), -1)
            fill_w = int(np.clip(val / 2.0, -1.0, 1.0) * ((bar_x2 - bar_x1) // 2))
            cv2.rectangle(canvas, (min(bar_mid, bar_mid + fill_w), y_row - 10), (max(bar_mid, bar_mid + fill_w), y_row - 1), (0, 200, 255), -1)

        t_now = time.time()
        dt = max(1e-4, t_now - prev_t)
        prev_t = t_now
        fps = 1.0 / dt
        latency_ms = (t_now - t0) * 1000.0
        fps_history.append(min(60.0, fps))

        cv2.putText(canvas, "COMPUTATIONAL PROFILING & FPS GRAPH", (px + 12, 422), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 180, 0), 1, cv2.LINE_AA)
        cv2.putText(canvas, f"Throughput: {fps:4.1f} FPS | Vision Latency: {latency_ms:4.1f} ms", (px + 12, 444), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (230, 230, 230), 1, cv2.LINE_AA)

        gx1, gy1, gx2, gy2 = px + 12, 452, 1050, 488
        cv2.rectangle(canvas, (gx1, gy1), (gx2, gy2), (20, 22, 28), -1)
        cv2.rectangle(canvas, (gx1, gy1), (gx2, gy2), (55, 65, 80), 1)
        if len(fps_history) > 1:
            pts = []
            for idx_f, f_val in enumerate(fps_history):
                sx = gx1 + int((idx_f / 59.0) * (gx2 - gx1))
                sy = gy2 - int((f_val / 60.0) * (gy2 - gy1 - 4)) - 2
                pts.append([sx, sy])
            cv2.polylines(canvas, [np.array(pts, dtype=np.int32)], False, (0, 255, 160), 1, cv2.LINE_AA)

        cv2.putText(canvas, "[SPACE: Re-Run Cycle | G: Toggle Grid | Q: Quit]", (px + 18, 510), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (140, 240, 140), 1, cv2.LINE_AA)

        cv2.imshow(win_name, canvas)
        key = cv2.waitKey(30) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("g"):
            node.show_overlays = not node.show_overlays
        elif key == ord(" ") and not node.is_running_cycle:
            threading.Thread(target=node.run_cycle, daemon=True).start()

    cv2.destroyAllWindows()


def main():
    rclpy.init()
    node = GreenBoxPickAndPlaceHUD()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    cycle_thread = threading.Thread(target=node.run_cycle, daemon=True)
    cycle_thread.start()

    try:
        draw_pseudo_camera_and_hud(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
