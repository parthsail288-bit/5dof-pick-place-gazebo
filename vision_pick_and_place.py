#!/usr/bin/env python3
import os
import time
import math
import random
import threading
import subprocess
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import Empty
from sensor_msgs.msg import Image, JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False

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
    "left_grip_tip_joint",
    "right_grip_tip_joint",
]

# Camera & Table Geometry (Matches pick_place_world.sdf)
TABLE_Z = 0.770
BALL_RADIUS = 0.018
CAM_X, CAM_Y, CAM_Z = 0.0, -0.20, 1.35
IMG_W, IMG_H = 640, 480
HFOV = 1.04719755  # 60 deg
FOCAL_PX = (IMG_W / 2.0) / math.tan(HFOV / 2.0)  # 554.256 px

BASKET_X, BASKET_Y, BASKET_Z = -0.12, -0.18, 0.770


def make_gripper_dict(angle):
    return {
        "gripper": float(angle),
        "gear_arm_2_joint": float(-angle),
        "left_grip_tip_joint": float(-angle),
        "right_grip_tip_joint": float(angle),
    }


# -------------------------------------------------------------------------
# Exact URDF Forward & Numerical Inverse Kinematics Solver
# -------------------------------------------------------------------------
class UrdfKinematics:
    def __init__(self, urdf_path):
        tree = ET.parse(urdf_path)
        root = tree.getroot()
        self.joints_map = {}
        for j in root.findall("joint"):
            jname = j.attrib["name"]
            jtype = j.attrib["type"]
            parent = j.find("parent").attrib["link"]
            child = j.find("child").attrib["link"]
            orig = j.find("origin")
            xyz = [float(x) for x in orig.attrib.get("xyz", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            rpy = [float(x) for x in orig.attrib.get("rpy", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            ax_el = j.find("axis")
            axis = [float(x) for x in ax_el.attrib.get("xyz", "0 0 1").split()] if ax_el is not None else [0.0, 0.0, 1.0]
            self.joints_map[child] = (jname, jtype, parent, xyz, rpy, axis)

        self.chain = [
            "base_link", "shoulder_link", "upper_arm_link", "forearm_link",
            "wrist_link", "gripper_base_link", "gear_arm_1_link", "gear_arm_2_link",
            "left_finger_link", "right_finger_link",
        ]
        self.T_orig = {}
        for lname in self.chain:
            _, _, _, xyz, rpy, _ = self.joints_map[lname]
            self.T_orig[lname] = self._make_T(self._rpy_to_mat(*rpy), xyz)

    @staticmethod
    def _rpy_to_mat(r, p, y):
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(y), math.sin(y)
        return np.array([
            [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
            [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
            [-sp,   cp*sr,            cp*cr],
        ], dtype=float)

    @staticmethod
    def _axis_angle_to_mat(axis, theta):
        ax = np.array(axis, dtype=float)
        n = np.linalg.norm(ax)
        if n < 1e-9:
            return np.eye(3)
        x, y, z = ax / n
        c, s = math.cos(theta), math.sin(theta)
        v = 1.0 - c
        return np.array([
            [x*x*v + c,   x*y*v - z*s, x*z*v + y*s],
            [y*x*v + z*s, y*y*v + c,   y*z*v - x*s],
            [z*x*v - y*s, z*y*v + x*s, z*z*v + c],
        ], dtype=float)

    @staticmethod
    def _make_T(R, xyz):
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = xyz
        return T

    def forward_kinematics(self, q_vec):
        """
        q_vec: [base_rotation, shoulder, elbow, wrist_pitch, wrist]
        Returns: (grasp_center_xyz, jaw_dir_unit_vec, wrist_z, forearm_z)
        """
        q_dict = {
            "base_rotation_joint": q_vec[0],
            "shoulder_joint": q_vec[1],
            "elbow_joint": q_vec[2],
            "wrist_pitch_joint": q_vec[3],
            "wrist_joint": q_vec[4],
        }
        T = {"world": np.eye(4)}
        for lname in self.chain:
            jname, jtype, parent, _, _, axis = self.joints_map[lname]
            th = q_dict.get(jname, 0.0) if jtype == "revolute" else 0.0
            Tr = self._make_T(self._axis_angle_to_mat(axis, th), [0, 0, 0])
            T[lname] = T[parent] @ self.T_orig[lname] @ Tr

        p_gb = T["gripper_base_link"][:3, 3]
        p_lg = T["left_finger_link"][:3, 3]
        p_rg = T["right_finger_link"][:3, 3]
        mid_knuckle = 0.5 * (p_lg + p_rg)
        v_dir = mid_knuckle - p_gb
        norm = np.linalg.norm(v_dir)
        u_dir = v_dir / (norm if norm > 1e-9 else 1.0)
        # Fingertip grasp center is 2.6cm ahead of the finger knuckles
        grasp_pt = mid_knuckle + u_dir * 0.026
        return grasp_pt, u_dir, T["wrist_link"][2, 3], T["forearm_link"][2, 3]

    def solve_ik(self, target_xyz, prefer_downward=True):
        """
        Multi-start Damped Least Squares (Levenberg-Marquardt) IK solver on exact URDF geometry.
        Finds joint angles [base, shoulder, elbow, wrist_pitch, 0.0] that place grasp_pt at target_xyz.
        """
        target = np.array(target_xyz, dtype=float)
        # Compute analytical initial guess for base_rotation_joint
        base_guess = math.atan2(target[0], -target[1])

        seeds = [
            np.array([base_guess, -0.95, -0.35, -0.45, 0.0]),
            np.array([base_guess, -1.25, 0.25, -0.60, 0.0]),
            np.array([base_guess, 1.35, -0.40, 1.20, 0.0]),
            np.array([base_guess + 0.2, -0.80, -0.60, -0.20, 0.0]),
        ]

        best_q = seeds[0]
        best_err = 999.0

        for seed in seeds:
            q = seed.copy()
            for _ in range(90):
                p_cur, u_dir, z_wr, z_fa = self.forward_kinematics(q)
                pos_err = target - p_cur
                # Encourage gripper to angle downward (u_dir[2] < -0.4) and keep wrist above table
                down_err = (-0.65 - u_dir[2]) * 0.04 if (prefer_downward and u_dir[2] > -0.65) else 0.0
                err_vec = np.array([pos_err[0], pos_err[1], pos_err[2], down_err])

                if np.linalg.norm(pos_err) < 0.002 and z_wr > TABLE_Z + 0.04 and z_fa > TABLE_Z + 0.06:
                    break

                # Numerical Jacobian over the first 4 joints
                J = np.zeros((4, 4))
                eps = 1e-4
                for idx in range(4):
                    q_pert = q.copy()
                    q_pert[idx] += eps
                    p2, u2, _, _ = self.forward_kinematics(q_pert)
                    d_err2 = (-0.65 - u2[2]) * 0.04 if (prefer_downward and u2[2] > -0.65) else 0.0
                    f2 = np.array([p2[0] - p_cur[0], p2[1] - p_cur[1], p2[2] - p_cur[2], d_err2 - down_err])
                    J[:, idx] = f2 / eps

                # Damped Least Squares step
                lam = 0.015
                dq = J.T @ np.linalg.solve(J @ J.T + (lam**2) * np.eye(4), err_vec)
                dq = np.clip(dq, -0.18, 0.18)
                q[:4] += dq
                q[:4] = np.clip(q[:4], -2.6, 2.6)

            p_final, _, z_wr, z_fa = self.forward_kinematics(q)
            final_err = np.linalg.norm(target - p_final)
            if z_wr < TABLE_Z + 0.03 or z_fa < TABLE_Z + 0.04:
                final_err += 0.50
            if final_err < best_err:
                best_err = final_err
                best_q = q.copy()

        return {
            "base_rotation_joint": float(best_q[0]),
            "shoulder_joint": float(best_q[1]),
            "elbow_joint": float(best_q[2]),
            "wrist_pitch_joint": float(best_q[3]),
            "wrist_joint": 0.0,
        }, best_err


# -------------------------------------------------------------------------
# Integrated Vision + Pick-and-Place ROS 2 Node
# -------------------------------------------------------------------------
class VisionPickAndPlaceNode(Node):
    def __init__(self):
        super().__init__("vision_pick_and_place")

        urdf_path = os.path.expanduser("~/sw_arm_ws/src/sw_arm_description/urdf/sw_arm.urdf.xacro")
        self.kin = UrdfKinematics(urdf_path)

        # Load YOLOv8n model
        self.model = YOLO("yolov8n.pt") if YOLO_AVAILABLE else None

        self.latest_frame = None
        self.live_joints = {}
        self.is_executing = False
        self.detected_world_xyz = None
        self.auto_trigger_counter = 0

        self.create_subscription(Image, "/overhead_camera/image_raw", self._img_cb, 10)
        self.create_subscription(JointState, "/joint_states", self._js_cb, 10)

        self._arm_client = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self._grip_client = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self._attach_pub = self.create_publisher(Empty, "/gripper/attach_object", 10)
        self._detach_pub = self.create_publisher(Empty, "/gripper/detach_object", 10)

        self.unpause_gazebo()
        self.get_logger().info("Waiting for Gazebo controllers...")
        self._arm_client.wait_for_server()
        self._grip_client.wait_for_server()
        self.get_logger().info("Controllers connected! Launching 5-DOF Vision Control Dashboard...")

        # Performance log matching your script
        self.log_file = open("vision_performance_log.txt", "w")
        self.log_file.write("=========================================================\n")
        self.log_file.write(f"5-DOF VISION BENCHMARK REPORT | Generated: {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        self.log_file.write("Camera Device: Gazebo Overhead Sim Camera 640x480 @ 30FPS\n")
        self.log_file.write("=========================================================\n")
        self.log_file.write(f"{'Frame_ID':<10} | {'System_FPS':<12} | {'Inference_Latency (ms)':<22}\n")
        self.log_file.write("---------------------------------------------------------\n")

    def _js_cb(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.live_joints[name] = pos

    def _img_cb(self, msg):
        # Convert ROS 2 RGB8 Image message directly to OpenCV BGR numpy array
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        self.latest_frame = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)

    def unpause_gazebo(self):
        subprocess.run(
            ["gz", "service", "-s", "/world/pick_place_world/control",
             "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
             "--timeout", "400", "--req", "pause: false"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )

    def move_object_in_gazebo(self, x, y, z=None):
        if z is None:
            z = TABLE_Z + BALL_RADIUS
        self.detach_object()
        req = f'name: "target_object", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, orientation: {{w: 1.0}}'
        subprocess.run(
            ["gz", "service", "-s", "/world/pick_place_world/set_pose",
             "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
             "--timeout", "400", "--req", req],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        self.get_logger().info(f"[WORLD]: Placed target_object on table at X={x:.3f}m, Y={y:.3f}m, Z={z:.3f}m")

    def attach_object(self):
        msg = Empty()
        for _ in range(6):
            self._attach_pub.publish(msg)
            time.sleep(0.03)

    def detach_object(self):
        msg = Empty()
        for _ in range(6):
            self._detach_pub.publish(msg)
            time.sleep(0.03)

    def pixel_to_table_xyz(self, u, v):
        """
        Projects 2D camera pixel (u, v) onto the 3D table plane z = TABLE_Z + BALL_RADIUS.
        Camera is at (CAM_X=0.0, CAM_Y=-0.20, CAM_Z=1.35) looking straight down (-Z).
        """
        dz = CAM_Z - (TABLE_Z + BALL_RADIUS)  # 0.562m height above ball center
        # Image u (right) -> World +X; Image v (down) -> World -Y
        wx = CAM_X + ((u - IMG_W / 2.0) / FOCAL_PX) * dz
        wy = CAM_Y - ((v - IMG_H / 2.0) / FOCAL_PX) * dz
        wz = TABLE_Z + BALL_RADIUS
        return wx, wy, wz

    def move_smooth_blocking(self, group_name, target_dict, step_name, duration_sec=1.8, num_steps=15):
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
            pt.positions = [start_dict[j] + (float(target_dict[j]) - start_dict[j]) * s for j in joint_order]
            pt.velocities = [0.0] * len(joint_order)
            t = duration_sec * alpha
            sec = int(t)
            nanosec = int((t - sec) * 1e9)
            pt.time_from_start = Duration(sec=sec, nanosec=nanosec)
            goal.trajectory.points.append(pt)

        send_done = threading.Event()
        gh_holder = []

        def _goal_cb(fut):
            gh_holder.append(fut.result())
            send_done.set()

        fut = client.send_goal_async(goal)
        fut.add_done_callback(_goal_cb)
        send_done.wait(timeout=3.0)

        if not gh_holder or not gh_holder[0].accepted:
            self.get_logger().warn(f"Retrying goal: {step_name}")
            return False

        res_done = threading.Event()
        res_fut = gh_holder[0].get_result_async()
        res_fut.add_done_callback(lambda _: res_done.set())
        res_done.wait(timeout=duration_sec + 3.0)
        time.sleep(0.2)
        return True

    def execute_vision_pick_and_place(self, target_xyz):
        """Runs in a background thread so the OpenCV YOLO Dashboard never freezes!"""
        if self.is_executing:
            return
        self.is_executing = True
        try:
            tx, ty, tz = target_xyz
            self.get_logger().info(f"\n>>> STARTING VISION-GUIDED PICK AT ({tx:.3f}, {ty:.3f}, {tz:.3f}) <<<")

            # Compute exact IK for Hover (10cm above ball), Pick (at ball), and Place (above brown box)
            q_hover, _ = self.kin.solve_ik([tx, ty, tz + 0.09])
            q_pick, err = self.kin.solve_ik([tx, ty, tz])
            q_box_hover, _ = self.kin.solve_ik([BASKET_X, BASKET_Y, BASKET_Z + 0.11])
            q_box_drop, _ = self.kin.solve_ik([BASKET_X, BASKET_Y, BASKET_Z + 0.06])

            self.get_logger().info(f"IK Solved (precision error = {err*1000:.1f} mm)")

            # 1. Open Gripper & Move to Hover Pose Above Detected Object
            self.detach_object()
            self.move_smooth_blocking("gripper", make_gripper_dict(0.75), "1. Open Gripper Wide", 0.9)
            self.move_smooth_blocking("arm", q_hover, "2. Move Above Camera-Detected Object", 1.8)

            # 2. Descend to Object on Table
            self.move_smooth_blocking("arm", q_pick, "3. Descend to Grasp Object on Table", 1.8)

            # 3. Close Gripper & Lock Grasp
            self.move_smooth_blocking("gripper", make_gripper_dict(-0.22), "4. Close Gripper (Grasp Object)", 1.0)
            self.attach_object()
            self.get_logger().info("   --> [GRASPED]: Object locked in gripper!")

            # 4. Lift Object Up
            self.move_smooth_blocking("arm", q_hover, "5. Lift Object Off Table", 1.6)

            # 5. Carry Object to Brown Box
            self.move_smooth_blocking("arm", q_box_hover, "6. Carry Object Over Brown Box", 2.0)
            self.move_smooth_blocking("arm", q_box_drop, "7. Lower Object Into Brown Box", 1.4)

            # 6. Open Gripper & Release Object into Box
            self.move_smooth_blocking("gripper", make_gripper_dict(0.75), "8. Open Gripper (Release into Box)", 1.0)
            self.detach_object()
            self.get_logger().info("   --> [PLACED]: Object dropped inside Brown Box!")
            time.sleep(0.7)

            # 7. Lift & Return Arm to Home Pose (Clear of Camera View)
            self.move_smooth_blocking("arm", q_box_hover, "9. Lift Clear of Box", 1.2)
            self.move_smooth_blocking("gripper", make_gripper_dict(0.0), "10. Close Gripper Neutral", 0.8)
            self.move_smooth_blocking(
                "arm",
                {j: 0.0 for j in ARM_JOINTS},
                "11. Return to Home Pose",
                1.8,
            )
            self.get_logger().info(">>> VISION PICK-AND-PLACE CYCLE COMPLETE! Press 'R' to spawn ball at a new random spot! <<<\n")
        finally:
            self.is_executing = False


def main():
    rclpy.init()
    node = VisionPickAndPlaceNode()

    # Spin ROS 2 callbacks in a background thread so OpenCV GUI runs at full 30 FPS
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    cv2.namedWindow("5-DOF Robotic Arm Control Dashboard", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("5-DOF Robotic Arm Control Dashboard", 960, 480)

    prev_frame_time = time.time()
    frame_count = 0

    # Move robot to initial upright Home pose at start
    threading.Thread(
        target=node.move_smooth_blocking,
        args=("arm", {j: 0.0 for j in ARM_JOINTS}, "Initial Home Pose", 1.5),
        daemon=True,
    ).start()

    while rclpy.ok():
        if node.latest_frame is None:
            # Waiting screen while Gazebo camera starts up
            wait_canvas = np.zeros((480, 960, 3), dtype=np.uint8)
            cv2.putText(
                wait_canvas,
                "Waiting for Gazebo Camera (/overhead_camera/image_raw)...",
                (140, 240),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2,
            )
            cv2.imshow("5-DOF Robotic Arm Control Dashboard", wait_canvas)
            if cv2.waitKey(30) & 0xFF == ord("q"):
                break
            continue

        frame = node.latest_frame.copy()
        frame_count += 1

        ui_canvas = np.zeros((480, 960, 3), dtype=np.uint8)
        cv2.rectangle(ui_canvas, (640, 0), (960, 480), (25, 25, 25), -1)
        cv2.line(ui_canvas, (640, 0), (640, 480), (50, 50, 50), 2)

        target_detected = False
        label = "N/A"
        cx, cy = 320, 240
        err_x, err_y = 0, 0
        z_depth = 0.0
        theta = 0.0
        world_xyz = (0.0, 0.0, 0.0)

        start_inference = time.time()

        # 1. Run YOLOv8 neural network inference (for benchmark & COCO classes)
        if node.model is not None:
            results = node.model(frame, stream=True, imgsz=480, conf=0.35, verbose=False)
            for r in results:
                for box in r.boxes:
                    cls_name = r.names[int(box.cls[0])]
                    if cls_name in ["sports ball", "apple", "orange", "cup", "Mouse"]:
                        x1, y1, x2, y2 = map(int, box.xyxy[0])
                        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                        target_detected = True
                        label = f"YOLO:{cls_name}"
                        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                        break

        # 2. Hybrid HSV/Contour Precision Object Detector for Gazebo Red Ball / Small Box
        if not target_detected:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask1 = cv2.inRange(hsv, np.array([0, 120, 80]), np.array([12, 255, 255]))
            mask2 = cv2.inRange(hsv, np.array([165, 120, 80]), np.array([180, 255, 255]))
            mask = cv2.bitwise_or(mask1, mask2)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                c = max(contours, key=cv2.contourArea)
                if cv2.contourArea(c) > 60:
                    x, y, w, h = cv2.boundingRect(c)
                    cx, cy = x + w // 2, y + h // 2
                    wx, wy, wz = node.pixel_to_table_xyz(cx, cy)
                    # Ignore if the ball is already inside the brown basket at (-0.12, -0.18)
                    dist_to_basket = math.hypot(wx - BASKET_X, wy - BASKET_Y)
                    if dist_to_basket > 0.065:
                        target_detected = True
                        label = "RED_BALL"
                        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                        cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
                        cv2.putText(
                            frame,
                            f"{label} ({wx:.2f},{wy:.2f}m)",
                            (x, max(15, y - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.48,
                            (0, 255, 0),
                            2,
                        )
                        err_x = cx - 320
                        err_y = 240 - cy
                        z_depth = (CAM_Z - wz) * 1000.0
                        theta = math.degrees(math.atan2(wx, -wy))
                        world_xyz = (wx, wy, wz)
                        node.detected_world_xyz = world_xyz

        end_inference = time.time()
        inference_latency = (end_inference - start_inference) * 1000.0

        new_frame_time = time.time()
        dt = new_frame_time - prev_frame_time
        fps = 1.0 / dt if dt > 0 else 0.0
        prev_frame_time = new_frame_time

        node.log_file.write(f"{frame_count:<10} | {fps:<12.1f} | {inference_latency:<22.1f}\n")
        if frame_count % 30 == 0:
            node.log_file.flush()

        # Draw Workspace Crosshair on Camera View
        cv2.drawMarker(frame, (320, 240), (180, 180, 180), cv2.MARKER_CROSS, 16, 1)
        ui_canvas[0:480, 0:640] = frame

        # --- TELEMETRY DASHBOARD PANEL ---
        cv2.putText(ui_canvas, "5-DOF ROBOT CONTROL PANEL", (660, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.line(ui_canvas, (660, 45), (940, 45), (100, 100, 100), 1)

        if node.is_executing:
            status_color = (0, 200, 255)
            status_text = "EXECUTING PICK & PLACE"
        elif target_detected:
            status_color = (0, 255, 0)
            status_text = "TRACKING ACTIVE"
        else:
            status_color = (0, 0, 255)
            status_text = "SCANNING TABLE..."

        cv2.putText(ui_canvas, f"STATUS: {status_text}", (660, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.48, status_color, 1)
        cv2.putText(ui_canvas, f"TARGET CLASS: {label}", (660, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        cv2.putText(ui_canvas, "SPATIAL COORDINATE MATRIX", (660, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.line(ui_canvas, (660, 160), (940, 160), (100, 100, 100), 1)

        cv2.putText(ui_canvas, f"X Offset (Base Pan): {err_x:+d} px", (660, 188), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 1)
        cv2.putText(ui_canvas, f"Y Offset (Arm Tilt): {err_y:+d} px", (660, 215), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 1)
        cv2.putText(ui_canvas, f"Table 3D (X,Y) : ({world_xyz[0]:+.2f}, {world_xyz[1]:+.2f}) m", (660, 242), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 255, 255), 1)
        cv2.putText(ui_canvas, f"Z Distance (Cam) : {z_depth:.1f} mm", (660, 269), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 1)
        cv2.putText(ui_canvas, f"Base Pan Angle   : {theta:+.1f} deg", (660, 296), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 1)

        cv2.putText(ui_canvas, "COMPUTATIONAL PROFILING", (660, 340), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.line(ui_canvas, (660, 350), (940, 165 if False else 350), (100, 100, 100), 1)

        cv2.putText(ui_canvas, f"Pipeline Throughput: {fps:.1f} FPS", (660, 378), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 150, 0), 1)
        cv2.putText(ui_canvas, f"Neural Latency     : {inference_latency:.1f} ms", (660, 405), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 150, 0), 1)

        cv2.putText(ui_canvas, "[P: Pick Now | R: Random Ball Pos | Q: Quit]", (652, 458), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (180, 255, 180), 1)

        cv2.imshow("5-DOF Robotic Arm Control Dashboard", ui_canvas)

        # Auto-trigger pick after 45 consecutive detected frames (~1.5 sec) when idle
        if target_detected and not node.is_executing:
            node.auto_trigger_counter += 1
            if node.auto_trigger_counter >= 45:
                node.auto_trigger_counter = 0
                threading.Thread(
                    target=node.execute_vision_pick_and_place,
                    args=(world_xyz,),
                    daemon=True,
                ).start()
        else:
            node.auto_trigger_counter = 0

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("p") and target_detected and not node.is_executing:
            threading.Thread(
                target=node.execute_vision_pick_and_place,
                args=(world_xyz,),
                daemon=True,
            ).start()
        elif key == ord("r") and not node.is_executing:
            # Place the ball at a new random reachable (X, Y) on the table!
            rx = random.uniform(0.05, 0.16)
            ry = random.uniform(-0.22, -0.13)
            node.move_object_in_gazebo(rx, ry)

    node.log_file.close()
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
