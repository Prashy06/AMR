#!/usr/bin/env python3
import argparse
import glob
import os
import sys
import time
import json
import select
import signal
import socket
import subprocess
import termios
import threading
import tty
import math
import cv2
import numpy as np

# Force single OpenMP thread to prevent collision with Qt
os.environ["OMP_NUM_THREADS"] = "1"

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QLabel, QHBoxLayout, QWidget, QVBoxLayout,
    QGridLayout, QFrame, QSizePolicy, QSlider, QSpinBox, QPushButton, QSpacerItem
)
from PyQt5.QtGui import QImage, QPixmap, QFont, QColor
from PyQt5.QtCore import QCoreApplication, QSocketNotifier, QThread, pyqtSignal, Qt, QTimer

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan

from trt_yolo import TensorRTYOLO
from fusion_mapper import SpatialFusionMapper
from udp_bridge import UdpBridge

CONFIG_FILE = os.path.expanduser("~/ros2_ws/amr_config.json")

# --------------------------------------------------------------
# Depth Anything V3 topics -- confirm with `ros2 topic list` if
# these ever change on the device
# --------------------------------------------------------------
DEPTH_TOPIC = "/depth_anything_v3/output/depth_image"
POINTCLOUD_TOPIC = "/depth_anything_v3/output/point_cloud"

import pyqtgraph as pg
import pyqtgraph.opengl as gl
from sensor_msgs.msg import Image as RosImage, PointCloud2
from std_msgs.msg import Header
import sensor_msgs_py.point_cloud2 as pc2
from cv_bridge import CvBridge

def _load_depth_colormap():
    for name, kwargs in [
        ("turbo", {}),
        ("turbo", {"source": "matplotlib"}),
        ("viridis", {}),
        ("CET-L17", {}),  # pyqtgraph built-in, always available
    ]:
        try:
            return pg.colormap.get(name, **kwargs)
        except Exception:
            continue
    return None

DEPTH_CMAP = _load_depth_colormap()


def _init_ros():
    """Initialize rclpy without stealing SIGINT/SIGTERM from Python/Qt."""
    if rclpy.ok():
        return
    if hasattr(rclpy, "SignalHandlerOptions"):
        rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    else:
        rclpy.init()


def _rviz_rainbow_colors(gl_pts):
    """Return RViz-style rainbow RGBA colors (N, 4) float32 based on 3D distance."""
    n = gl_pts.shape[0]
    if n == 0:
        return np.zeros((0, 4), dtype=np.float32)
    dists = np.linalg.norm(gl_pts, axis=1)
    norm = np.clip((dists - 0.3) / 5.7, 0.0, 1.0).astype(np.float32)
    if DEPTH_CMAP is not None:
        rgba = DEPTH_CMAP.map(norm, mode="float")
        return rgba.astype(np.float32)
    colors = np.ones((n, 4), dtype=np.float32)
    colors[:, 0] = 1.0 - norm
    colors[:, 1] = 1.0 - np.abs(norm - 0.5) * 2.0
    colors[:, 2] = norm
    return colors


def _publish_ros_cloud(pub, node, gl_pts, frame_id="base_scan"):
    """Publish GL points [right, forward, up] as ROS 2 REP-103 PointCloud2 [fwd, left, up]."""
    if pub is None or node is None or gl_pts.shape[0] == 0:
        return
    ros_pts = np.column_stack([gl_pts[:, 1], -gl_pts[:, 0], gl_pts[:, 2]]).astype(np.float32)
    hdr = Header()
    hdr.stamp = node.get_clock().now().to_msg()
    hdr.frame_id = frame_id
    pub.publish(pc2.create_cloud_xyz32(hdr, ros_pts.tolist()))



# ==============================================================================
# Background LiDAR & Spatial Fusion Worker (Decoupled from GUI)
# ==============================================================================
class LidarFusionWorker(QThread):
    def __init__(self, mapper):
        super().__init__()
        self.mapper = mapper
        self.running = True
        self.node = None
        self.driver_process = None
        
        self._lock = threading.Lock()
        self.latest_fusion_res = {
            'front_3d_points': [],
            'peripheral_2d_points': [],
            'detected_3d_objects': [],
            'front_offset_deg': mapper.get_front_offset_deg(),
            'safety': {
                'front': {'dist': 9.9, 'safe': False, 'warn': False},
                'back':  {'dist': 9.9, 'safe': False, 'warn': False},
                'left':  {'dist': 9.9, 'safe': False, 'warn': False},
                'right': {'dist': 9.9, 'safe': False, 'warn': False},
                'recommended_cmd': 'HALT'
            }
        }
        self.current_detections = []
        self._fusion_seq = 0
        self.last_scan_t = 0.0
        self.scan_active = False
        self._last_driver_check_t = 0.0

    def _failsafe_fusion(self):
        return {
            'front_3d_points': [],
            'peripheral_2d_points': [],
            'detected_3d_objects': [],
            'front_offset_deg': self.mapper.get_front_offset_deg(),
            'safety': {
                'front': {'dist': 9.9, 'safe': False, 'warn': False},
                'back':  {'dist': 9.9, 'safe': False, 'warn': False},
                'left':  {'dist': 9.9, 'safe': False, 'warn': False},
                'right': {'dist': 9.9, 'safe': False, 'warn': False},
                'recommended_cmd': 'HALT'
            }
        }

    def set_camera_detections(self, dets):
        with self._lock:
            self.current_detections = list(dets)

    def get_latest_fusion(self):
        with self._lock:
            return self.latest_fusion_res, self._fusion_seq, self.scan_active

    def set_front_offset_deg(self, deg):
        self.mapper.set_front_offset_deg(deg)

    def ensure_ld08_running(self):
        try:
            usb_devs = glob.glob("/dev/ttyUSB*")
            if not usb_devs:
                return
            pgrep = subprocess.run(["pgrep", "-x", "ld08_driver"], stdout=subprocess.PIPE, text=True)
            if not pgrep.stdout.strip():
                for dev in usb_devs:
                    try:
                        os.chmod(dev, 0o666)
                    except OSError:
                        pass
                print(f"[LidarFusionWorker] Auto-launching ld08_driver on {usb_devs[0]}...", flush=True)
                cmd = "source /opt/ros/humble/setup.bash && source /home/orin/ros2_ws/install/setup.bash && ros2 run ld08_driver ld08_driver"
                self.driver_process = subprocess.Popen(
                    cmd, shell=True, executable="/bin/bash",
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                )
                self._last_driver_check_t = time.monotonic()
        except Exception as e:
            print(f"[LidarFusionWorker] Driver check warning: {e}", flush=True)

    def run(self):
        self.ensure_ld08_running()
        
        if not rclpy.ok():
            _init_ros()
            
        self.node = rclpy.create_node('dashboard_fusion_worker')
        
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2
        )
        
        def scan_cb(msg):
            v_ang, v_rng, x, z = self.mapper.process_lidar_scan(
                msg.ranges, msg.angle_min, msg.angle_increment
            )
            now = time.monotonic()
            with self._lock:
                dets = self.current_detections
                res = self.mapper.fuse(v_ang, v_rng, x, z, dets, img_w=640, img_h=360)
                self.latest_fusion_res = res
                self.last_scan_t = now
                self.scan_active = True
                self._fusion_seq += 1
            l_pts = [[pt['x'], pt['z'], pt['y']] for pt in res.get('front_3d_points', [])]
            l_pts.extend([pt['x'], pt['z'], 0.0] for pt in res.get('peripheral_2d_points', []))
            if l_pts:
                _publish_ros_cloud(self.lidar_cloud_pub, self.node, np.array(l_pts, dtype=np.float32))

        self.lidar_cloud_pub = self.node.create_publisher(PointCloud2, '/amr/lidar_cloud', 1)
        self.node.create_subscription(LaserScan, 'scan', scan_cb, qos)
        print("[LidarFusionWorker] ROS 2 /scan subscription active (+ /amr/lidar_cloud).", flush=True)
        
        
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(self.node)
        while self.running and rclpy.ok():
            try:
                executor.spin_once(timeout_sec=0.03)
            except Exception:
                break
            now = time.monotonic()
            with self._lock:
                stale = self.scan_active and (now - self.last_scan_t > 1.5)
                if stale:
                    self.scan_active = False
                    self.latest_fusion_res = self._failsafe_fusion()
                    self._fusion_seq += 1
                active = self.scan_active
            if not active and (now - self._last_driver_check_t > 2.5):
                self._last_driver_check_t = now
                self.ensure_ld08_running()

    def stop(self):
        self.running = False
        if self.node:
            self.node.destroy_node()
        if self.driver_process:
            self.driver_process.terminate()


# ==============================================================================
# Background Depth Anything V3 Worker -- depth map + point cloud
# (Decoupled from GUI, same pattern as LidarFusionWorker)
# ==============================================================================
class DepthCloudWorker(QThread):
    def __init__(self, render=True, collect_points=False):
        super().__init__()
        self.running = True
        self.render = render
        self.collect_points = collect_points
        self.node = None
        self.cv_bridge = CvBridge()

        self._lock = threading.Lock()
        self.latest_depth_pixmap = None
        self.latest_depth_min = 0.0
        self.latest_depth_max = 0.0
        self.latest_points = np.zeros((0, 3), dtype=np.float32)
        self.latest_colors = None
        self._depth_seq = 0
        self._cloud_seq = 0

    def get_latest(self):
        with self._lock:
            return (self.latest_depth_pixmap, self.latest_depth_min,
                    self.latest_depth_max, self.latest_points, self.latest_colors,
                    self._depth_seq, self._cloud_seq)

    def _on_depth(self, msg):
        if not self.render:
            return
        depth = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        depth = np.nan_to_num(depth.astype(np.float32), nan=0.0, posinf=0.0, neginf=0.0)
        valid = depth[depth > 0]
        if valid.size == 0:
            d_min, d_max = 0.0, 0.0
        else:
            d_min, d_max = float(valid.min()), float(valid.max())

        # Normalize to the colormap's own 0.0-1.0 domain BEFORE mapping --
        # normalizing to 0-255 first clips every non-zero pixel to the
        # colormap's top color (a solid block, no gradient).
        norm = np.zeros_like(depth, dtype=np.float32)
        if d_max > d_min:
            norm = np.clip((depth - d_min) / (d_max - d_min), 0.0, 1.0).astype(np.float32)

        if DEPTH_CMAP is not None:
            colored = DEPTH_CMAP.map(norm, mode="byte")  # (H, W, 4) uint8 RGBA
            h, w = norm.shape
            rgb = colored.reshape(h, w, 4)[:, :, :3].copy()
        else:
            gray = (norm * 255.0).astype(np.uint8)
            rgb = np.stack([gray] * 3, axis=-1)

        h, w, ch = rgb.shape
        qimg = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888).copy()

        with self._lock:
            self.latest_depth_pixmap = qimg
            self.latest_depth_min = d_min
            self.latest_depth_max = d_max
            self._depth_seq += 1

    def run(self):
        if not rclpy.ok():
            _init_ros()

        self.node = rclpy.create_node('dashboard_depth_worker')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2
        )

        self.node.create_subscription(RosImage, DEPTH_TOPIC, self._on_depth, qos)
        print(f"[DepthCloudWorker] Subscribed to {DEPTH_TOPIC}", flush=True)

        
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(self.node)
        while self.running and rclpy.ok():
            try:
                executor.spin_once(timeout_sec=0.03)
            except Exception:
                break

    def stop(self):
        self.running = False
        if self.node:
            self.node.destroy_node()


# ==============================================================================
# Background Camera, TensorRT & VSLAM Worker (Decoupled from GUI)
# ==============================================================================
class CameraYoloWorker(QThread):
    def __init__(self, camera_id=0, engine_path='/home/orin/ros2_ws/yolov8n.engine', render=True):
        super().__init__()
        self.camera_id = camera_id
        self.engine_path = engine_path
        self.render = render
        self.running = True
        
        
        self._lock = threading.Lock()
        self.latest_qpixmap = None
        self.latest_detections = []
        self._cam_seq = 0

        self.fps = 30.0
        self.infer_ms = 4.0
        self.latest_front_3d_points = []
        self.latest_3d_objects = []

    def set_front_3d_data(self, front_pts, objs_3d):
        with self._lock:
            self.latest_front_3d_points = front_pts
            self.latest_3d_objects = objs_3d


    def get_latest_data(self):
        with self._lock:
            return self.latest_qpixmap, self.latest_detections, self.fps, self.infer_ms, self._cam_seq

    def run(self):
        detector = TensorRTYOLO(self.engine_path, conf_thresh=0.35, nms_thresh=0.45)
        
        if not rclpy.ok():
            _init_ros()
        node = rclpy.create_node('dashboard_camera_worker')
        cv_bridge = CvBridge()

        frame_holder = {'frame': None}
        frame_lock = threading.Lock()

        def _on_image(msg):
            try:
                f = cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            except Exception:
                return
            with frame_lock:
                frame_holder['frame'] = f

        node.create_subscription(RosImage, '/image_raw', _on_image, 5)
        print("[CameraYoloWorker] Subscribed to /image_raw (shared camera feed)", flush=True)

        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)

        frame_count = 0
        t_start = time.perf_counter()

        while self.running and rclpy.ok():
            try:
                executor.spin_once(timeout_sec=0.03)
            except Exception:
                break

            with frame_lock:
                frame = frame_holder['frame']
                frame_holder['frame'] = None  # consume so we don't reprocess the same frame

            if frame is None:
                continue
            frame = frame.copy()
            frame_count += 1
            if frame_count % 15 == 0:
                dt = time.perf_counter() - t_start
                if dt > 0:
                    self.fps = 15.0 / dt
                t_start = time.perf_counter()

            # 1. Run CUDA TensorRT Inference
            detections, infer_ms = detector.detect(frame)
            self.infer_ms = infer_ms

            with self._lock:
                front_pts = self.latest_front_3d_points
                objs_3d = self.latest_3d_objects

            qimg_out = None
            if self.render:
                # Draw HUD
                cv2.putText(
                    frame, f"TRT: {infer_ms:.1f}ms | {self.fps:.1f} FPS",
                    (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2
                )

                # Draw Detected Object Bounding Boxes
                for det in detections:
                    x1, y1, x2, y2 = det['box']
                    cname = det['class_name']
                    score = det['score']
                    
                    z_tag = ""
                    for obj in objs_3d:
                        bx = obj['box_2d']
                        if abs(bx[0] - x1) < 30:
                            z_tag = f" | {obj['z3d']:.2f}m"
                            break

                    label = f"{cname.upper()} {int(score*100)}%{z_tag}"
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 120), 2)
                    
                    (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
                    cv2.rectangle(frame, (x1, max(0, y1 - 20)), (x1 + tw + 6, max(0, y1)), (15, 20, 30), -1)
                    cv2.putText(frame, label, (x1 + 3, max(0, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)

                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                h, w, ch = rgb.shape
                qimg_out = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888).copy()

            with self._lock:
                self.latest_qpixmap = qimg_out
                self.latest_detections = detections
                self._cam_seq += 1

        node.destroy_node()

    def stop(self):
        self.running = False


_MOTION_CMD_MAP = {
    "FORWARD": (0.25, 0.0, "front"),
    "REVERSE": (-0.15, 0.0, "back"),
    "TURN_LEFT": (0.0, 0.6, "left"),
    "TURN_RIGHT": (0.0, -0.6, "right"),
}


def _safety_to_motion(safety):
    """Map fusion_mapper safety dict to (linear_x, angular_z, safety_state)."""
    rec = safety.get("recommended_cmd", "HALT")
    if rec not in _MOTION_CMD_MAP:
        return 0.0, 0.0, "STOP"
    lin, ang, direction = _MOTION_CMD_MAP[rec]
    dir_info = safety.get(direction, {})
    if not dir_info.get("safe", False):
        return 0.0, 0.0, "STOP"
    safety_state = "WARN" if dir_info.get("warn", False) else "SAFE"
    return lin, ang, safety_state


_MANUAL_VECTORS = {
    "UP": (0.25, 0.0),
    "DOWN": (-0.15, 0.0),
    "LEFT": (0.0, 0.6),
    "RIGHT": (0.0, -0.6),
    "w": (0.25, 0.0),
    "s": (-0.15, 0.0),
    "a": (0.0, 0.6),
    "d": (0.0, -0.6),
}


def _read_tty_token(fd):
    """Read one key or ANSI arrow key ('UP'/'DOWN'/'LEFT'/'RIGHT') from tty fd."""
    ch = os.read(fd, 1).decode(errors="ignore")
    if ch == "\x1b" and select.select([fd], [], [], 0.005)[0]:
        nxt = os.read(fd, 1).decode(errors="ignore")
        if nxt == "[" and select.select([fd], [], [], 0.005)[0]:
            code = os.read(fd, 1).decode(errors="ignore")
            return {"A": "UP", "B": "DOWN", "C": "RIGHT", "D": "LEFT"}.get(code, "")
    return ch


def _interpret_control_token(tok, current_mode):
    """Map a key token to (action, payload).

    A=AUTO, M=MANUAL, S=E-STOP, R=RESET, Space/I=IDLE, Arrows/wasd=move in MANUAL.
    In MANUAL, lowercase w/a/s/d drive the robot; Shift+A / Shift+S (or e) stay AUTO/ESTOP.
    """
    if not tok:
        return None, None
    if tok in ("q", "Q"):
        return "quit", None
    if tok in ("1", "A"):
        return "mode", "AUTO"
    if tok in ("2", "m", "M"):
        return "mode", "MANUAL"
    if tok in ("3", " ", "i", "I"):
        return "mode", "IDLE"
    if tok in ("S", "e", "E"):
        return "estop", None
    if tok in ("r", "R"):
        return "reset_estop", None
    if current_mode == "MANUAL":
        if tok in _MANUAL_VECTORS:
            return "move", _MANUAL_VECTORS[tok]
    else:
        if tok == "a":
            return "mode", "AUTO"
        if tok == "s":
            return "estop", None
    return None, None


# ==============================================================================
# Main Dashboard Application with Live AMR Front Heading Calibration & VSLAM
# ==============================================================================
def _is_remote_x11():
    disp = os.environ.get("DISPLAY", "")
    return bool(os.environ.get("SSH_CONNECTION")) or (bool(disp) and not disp.startswith(":"))


class DashboardApp(QMainWindow):
    def __init__(self, lite_mode=False):
        super().__init__()
        self.lite_mode = lite_mode
        mode_tag = " [SSH-LITE]" if self.lite_mode else ""
        self.setWindowTitle(f"Jetson Orin Nano - VSLAM Sub-3D Sensor Fusion & AMR Dashboard{mode_tag}")
        self.resize(1280 if self.lite_mode else 1420, 760 if self.lite_mode else 880)
        self.setStyleSheet("background-color: #1a1b1e; color: #c9d1d9;")

        # Load Saved AMR Configuration
        self.front_offset_deg = 0.0
        self.load_amr_config()

        self.fusion_mapper = SpatialFusionMapper(
            fov_deg=68.0, safe_dist_m=0.55, warn_dist_m=1.00,
            front_offset_deg=self.front_offset_deg
        )
        self.udp_bridge = UdpBridge().start()
        self.drive_mode = "AUTO"
        self._manual_cmd = (0.0, 0.0, 0.0)  # (linear_x, angular_z, timestamp)
        self._last_cam_seq = -1
        self._last_depth_seq = -1
        self._last_cloud_seq = -1
        self._last_fusion_seq = -1

        self.init_ui()

        # Start Background Workers
        self.lidar_worker = LidarFusionWorker(self.fusion_mapper)
        self.camera_worker = CameraYoloWorker(render=True)
        self.depth_worker = DepthCloudWorker(render=True, collect_points=False)

        self.lidar_worker.start()
        self.camera_worker.start()
        self.depth_worker.start()

        # Throttle GUI refresh over remote X11 (UdpBridge still sends at 20 Hz)
        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self.tick_gui)
        self.ui_timer.start(125 if self.lite_mode else 33)

        # Also listen to SSH terminal keys while GUI is running
        self._tty_fd = sys.stdin.fileno() if sys.stdin.isatty() else None
        self._old_tty = None
        self._tty_notifier = None
        if self._tty_fd is not None:
            try:
                self._old_tty = termios.tcgetattr(self._tty_fd)
                tty.setcbreak(self._tty_fd)
                self._tty_notifier = QSocketNotifier(self._tty_fd, QSocketNotifier.Read, self)
                self._tty_notifier.activated.connect(self._on_tty_input)
                print("[SSH Keys] A=AUTO | M=MANUAL | S=E-STOP | R=RESET | Space=IDLE | Arrows/wasd=Move(MANUAL) (Shift+A/S inside MANUAL)", flush=True)
            except Exception:
                self._tty_fd = None
                self._old_tty = None

    def load_amr_config(self):
        if os.path.exists(CONFIG_FILE):
            try:
                with open(CONFIG_FILE, 'r') as f:
                    cfg = json.load(f)
                    self.front_offset_deg = float(cfg.get('front_offset_deg', 0.0))
                    print(f"[DashboardApp] Loaded AMR front offset: {self.front_offset_deg}° from {CONFIG_FILE}")
            except Exception as e:
                print(f"[DashboardApp] Warning loading config: {e}")

    def save_amr_config(self):
        try:
            cfg = {}
            if os.path.exists(CONFIG_FILE):
                with open(CONFIG_FILE, 'r') as f:
                    cfg = json.load(f)
            cfg['front_offset_deg'] = self.front_offset_deg
            with open(CONFIG_FILE, 'w') as f:
                json.dump(cfg, f, indent=2)
            self.save_btn.setText("✓ SAVED!")
            QTimer.singleShot(1500, lambda: self.save_btn.setText("💾 SAVE CONFIG"))
            print(f"[DashboardApp] Saved AMR front offset {self.front_offset_deg}° to {CONFIG_FILE}")
        except Exception as e:
            print(f"[DashboardApp] Error saving config: {e}")

    def init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root_layout = QVBoxLayout(central)
        root_layout.setContentsMargins(14, 10, 14, 10)
        root_layout.setSpacing(8)

        # -------------------------------------------------------------
        # 1. TOP HEADER & TELEMETRY BADGES
        # -------------------------------------------------------------
        header = QFrame()
        header.setStyleSheet("background-color: #21262d; border: 1px solid #30363d; border-radius: 6px; padding: 6px 14px;")
        h_layout = QHBoxLayout(header)
        h_layout.setContentsMargins(0, 0, 0, 0)

        title_lbl = QLabel("JETSON ORIN NANO | DEPTH ANYTHING V3 & SENSOR FUSION")
        title_lbl.setFont(QFont("Monospace", 11, QFont.Bold))

        self.cuda_badge = QLabel("CUDA: TensorRT FP16 (ACTIVE)")
        self.cuda_badge.setStyleSheet("color: #3fb950; font-family: Monospace; font-weight: bold;")

        self.lidar_badge = QLabel("LiDAR: LD_08 (/dev/ttyUSB0)")
        self.lidar_badge.setStyleSheet("color: #58a6ff; font-family: Monospace;")

        self.pi_badge = QLabel("Pi Link: NO_LINK")
        self.pi_badge.setStyleSheet("color: #dc2626; font-family: Monospace; font-weight: bold;")

        h_layout.addWidget(title_lbl)
        h_layout.addStretch()
        h_layout.addWidget(self.cuda_badge)
        h_layout.addSpacing(16)
        h_layout.addWidget(self.lidar_badge)
        h_layout.addSpacing(16)
        h_layout.addWidget(self.pi_badge)
        root_layout.addWidget(header)

        # -------------------------------------------------------------
        # 2. AMR FRONT HEADING CALIBRATION & VSLAM CONTROL BAR
        # -------------------------------------------------------------
        calib_frame = QFrame()
        calib_layout = QHBoxLayout(calib_frame)
        calib_layout.setContentsMargins(4, 2, 4, 2)
        calib_layout.setSpacing(10)

        # Heading Icon & Title
        calib_title = QLabel("🧭 AMR FRONT HEADING:")
        calib_title.setFont(QFont("Monospace", 9, QFont.Bold))
        calib_layout.addWidget(calib_title)

        # Heading Slider (-180 to +180 deg)
        self.heading_slider = QSlider(Qt.Horizontal)
        self.heading_slider.setRange(-180, 180)
        self.heading_slider.setValue(int(self.front_offset_deg))
        self.heading_slider.setFixedWidth(200)
        self.heading_slider.valueChanged.connect(self.on_heading_slider_changed)
        calib_layout.addWidget(self.heading_slider)

        # Heading Spinbox for fine-tuning
        self.heading_spin = QSpinBox()
        self.heading_spin.setRange(-180, 180)
        self.heading_spin.setValue(int(self.front_offset_deg))
        self.heading_spin.setSuffix("°")
        self.heading_spin.setFont(QFont("Monospace", 9, QFont.Bold))
        self.heading_spin.valueChanged.connect(self.on_heading_spin_changed)
        calib_layout.addWidget(self.heading_spin)

        # Preset Quick Buttons
        for name, deg in [("0° FWD", 0), ("+90° R", 90), ("180° REAR", 180), ("-90° L", -90)]:
            btn = QPushButton(name)
            btn.setFont(QFont("Monospace", 8))
            btn.clicked.connect(lambda checked, d=deg: self.set_preset_heading(d))
            calib_layout.addWidget(btn)

        # Save Button
        self.save_btn = QPushButton("💾 SAVE CONFIG")
        self.save_btn.setFont(QFont("Monospace", 8, QFont.Bold))
        self.save_btn.clicked.connect(self.save_amr_config)
        calib_layout.addWidget(self.save_btn)

        calib_layout.addSpacing(15)
        calib_layout.addWidget(QFrame(frameShape=QFrame.VLine))



        calib_layout.addStretch()
        root_layout.addWidget(calib_frame)

        # -------------------------------------------------------------
        # 3. MAIN CENTER SPLIT: Depth Anything V3 | Camera | LiDAR & 3D Cloud
        # -------------------------------------------------------------
        main_split = QHBoxLayout()
        main_split.setSpacing(12)

        # Panel 1: Depth Anything V3 Depth Map
        depth_frame = QFrame()
        depth_layout = QVBoxLayout(depth_frame)
        depth_layout.setContentsMargins(8, 8, 8, 8)

        depth_title = QLabel("DEPTH ANYTHING V3 - DEPTH MAP")
        depth_title.setFont(QFont("Monospace", 9, QFont.Bold))
        depth_layout.addWidget(depth_title)

        self.depth_display = QLabel("Waiting for depth...")
        self.depth_display.setAlignment(Qt.AlignCenter)
        self.depth_display.setStyleSheet("background-color: #0d1117; border: 1px solid #30363d; border-radius: 4px; color: #8b949e;")
        self.depth_display.setScaledContents(True)
        self.depth_display.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.depth_display.setMinimumHeight(300)
        depth_layout.addWidget(self.depth_display)

        main_split.addWidget(depth_frame, 1)

        # Panel 2: Camera Video (Object Detection)
        cam_frame = QFrame()
        cam_layout = QVBoxLayout(cam_frame)
        cam_layout.setContentsMargins(8, 8, 8, 8)

        cam_title = QLabel("CAMERA POV - YOLOv8 OBJECT DETECTION")
        cam_title.setFont(QFont("Monospace", 9, QFont.Bold))
        cam_layout.addWidget(cam_title)

        self.cam_display = QLabel("Initializing Video Feed...")
        self.cam_display.setAlignment(Qt.AlignCenter)
        self.cam_display.setStyleSheet("background-color: #0d1117; border: 1px solid #30363d; border-radius: 4px;")
        self.cam_display.setScaledContents(True)
        self.cam_display.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.cam_display.setMinimumHeight(300)
        cam_layout.addWidget(self.cam_display)

        main_split.addWidget(cam_frame, 1)

        # Panel 3: RViz-style LiDAR Mapping Only (lightweight text view in SSH lite mode)
        map_frame = QFrame()
        map_layout = QVBoxLayout(map_frame)
        map_layout.setContentsMargins(8, 8, 8, 8)

        map_title = QLabel("RVIZ LIDAR TELEMETRY (LITE)" if self.lite_mode else "RVIZ LIDAR MAPPING (/scan)")
        map_title.setFont(QFont("Monospace", 9, QFont.Bold))
        map_layout.addWidget(map_title)

        if self.lite_mode:
            self.gl_view = None
            self.lite_cloud_label = QLabel("SSH-Lite mode active (OpenGL 3D disabled for smooth remote rendering).\nWaiting for LiDAR / Depth telemetry...")
            self.lite_cloud_label.setAlignment(Qt.AlignCenter)
            self.lite_cloud_label.setFont(QFont("Monospace", 9))
            self.lite_cloud_label.setStyleSheet("background-color: #0d1117; border: 1px solid #30363d; border-radius: 4px; color: #79c0ff; padding: 12px;")
            self.lite_cloud_label.setWordWrap(True)
            self.lite_cloud_label.setMinimumHeight(300)
            map_layout.addWidget(self.lite_cloud_label, 1)
        else:
            self.lite_cloud_label = None
            self.gl_view = gl.GLViewWidget()
            self.gl_view.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
            self.gl_view.setMinimumHeight(300)
            self.gl_view.setCameraPosition(distance=6.0, elevation=50, azimuth=-90)
            self.gl_view.opts['center'] = pg.Vector(0, 0, 0)
            self.gl_view.setBackgroundColor(pg.mkColor("#0d1117"))
            grid = gl.GLGridItem()
            grid.setSize(x=12, y=12)
            grid.setSpacing(x=1, y=1)
            grid.setColor((90, 110, 130, 90))
            self.gl_view.addItem(grid)
            # RViz-style range rings (1m, 2m, 3m, 5m)
            angles = np.linspace(0.0, 2.0 * np.pi, 73, dtype=np.float32)
            for radius in (1.0, 2.0, 3.0, 5.0):
                ring = np.column_stack([
                    radius * np.cos(angles),
                    radius * np.sin(angles),
                    np.zeros_like(angles),
                ]).astype(np.float32)
                self.gl_view.addItem(gl.GLLinePlotItem(pos=ring, color=(0.25, 0.35, 0.45, 0.45), width=1.0, antialias=True))
            axes = gl.GLAxisItem()
            axes.setSize(0.5, 0.5, 0.5)
            self.gl_view.addItem(axes)
            self.lidar_scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=5.5, color=(1.0, 0.25, 0.18, 1.0), pxMode=True)
            self.gl_view.addItem(self.lidar_scatter)

            # Add lidar rays
            self.lidar_rays = gl.GLLinePlotItem(mode='lines')
            self.gl_view.addItem(self.lidar_rays)

            map_layout.addWidget(self.gl_view, 1)

        self.cloud_stats_label = QLabel("points: 0")
        self.cloud_stats_label.setFont(QFont("Monospace", 8))
        self.cloud_stats_label.setStyleSheet("color: #8b949e;")
        map_layout.addWidget(self.cloud_stats_label)

        self._cloud_autofit_done = False

        main_split.addWidget(map_frame, 1)
        root_layout.addLayout(main_split, 65)

        # -------------------------------------------------------------
        # 4. BOTTOM HUD PANEL: Directional Safety & OpenCR UART Telemetry
        # -------------------------------------------------------------
        bottom_frame = QFrame()
        bottom_layout = QHBoxLayout(bottom_frame)
        bottom_layout.setSpacing(14)

        # 4 Directional Cards
        cards_layout = QGridLayout()
        cards_layout.setHorizontalSpacing(10)
        cards_layout.setVerticalSpacing(6)

        self.card_f = self.create_dir_card("▲ FRONT")
        self.card_b = self.create_dir_card("▼ BACK")
        self.card_l = self.create_dir_card("◀ LEFT")
        self.card_r = self.create_dir_card("▶ RIGHT")

        cards_layout.addWidget(self.card_f, 0, 1)
        cards_layout.addWidget(self.card_l, 1, 0)
        cards_layout.addWidget(self.card_b, 1, 1)
        cards_layout.addWidget(self.card_r, 1, 2)

        bottom_layout.addLayout(cards_layout, 38)

        # Recommended Action Banner
        rec_frame = QFrame()
        rec_layout = QVBoxLayout(rec_frame)
        rec_title = QLabel("AUTONOMOUS SAFETY ARBITER")
        rec_title.setFont(QFont("Monospace", 9, QFont.Bold))
        self.rec_label = QLabel("RECOMMENDED: FORWARD")
        self.rec_label.setFont(QFont("Monospace", 13, QFont.Bold))
        self.rec_label.setStyleSheet("color: #3fb950;")
        self.rec_label.setAlignment(Qt.AlignCenter)
        rec_layout.addWidget(rec_title)
        rec_layout.addWidget(self.rec_label)
        bottom_layout.addWidget(rec_frame, 26)

        # Pi UDP + Flask Motor Link Monitor & Controls
        uart_frame = QFrame()
        uart_layout = QVBoxLayout(uart_frame)
        pi_ip = self.udp_bridge.cfg.get("pi_ip", "172.31.98.51")
        cmd_port = self.udp_bridge.cfg.get("cmd_port", 5005)
        http_port = self.udp_bridge.cfg.get("http_port", 8080)
        uart_title = QLabel(f"RPI MOTOR LINK (UDP {pi_ip}:{cmd_port} | Flask :{http_port})")
        uart_title.setFont(QFont("Monospace", 9, QFont.Bold))
        self.uart_tx_label = QLabel("Tx: Initializing...")
        self.uart_tx_label.setFont(QFont("Monospace", 8))
        self.uart_tx_label.setStyleSheet("color: #58a6ff;")
        self.uart_tx_label.setWordWrap(True)

        mode_row = QHBoxLayout()
        self.mode_buttons = {}
        mode_labels = {"AUTO": "AUTO [A]", "MANUAL": "MANUAL [M]", "IDLE": "IDLE [Space]"}
        for m in ("AUTO", "MANUAL", "IDLE"):
            btn = QPushButton(mode_labels[m])
            btn.setFocusPolicy(Qt.NoFocus)
            btn.clicked.connect(lambda _=False, mode=m: self.set_drive_mode(mode))
            self.mode_buttons[m] = btn
            mode_row.addWidget(btn)

        btn_row = QHBoxLayout()
        self.estop_btn = QPushButton("E-STOP [S]")
        self.estop_btn.setFocusPolicy(Qt.NoFocus)
        self.estop_btn.setStyleSheet(
            "background-color: #c62828; color: #ffffff; font-weight: bold; "
            "padding: 5px 12px; border-radius: 4px;"
        )
        self.estop_btn.clicked.connect(self.on_estop_clicked)
        self.reset_estop_btn = QPushButton("Reset E-Stop [R]")
        self.reset_estop_btn.setFocusPolicy(Qt.NoFocus)
        self.reset_estop_btn.setStyleSheet(
            "background-color: #455a64; color: #ffffff; font-weight: bold; "
            "padding: 5px 12px; border-radius: 4px;"
        )
        self.reset_estop_btn.clicked.connect(self.on_reset_estop_clicked)
        btn_row.addWidget(self.estop_btn)
        btn_row.addWidget(self.reset_estop_btn)

        uart_layout.addWidget(uart_title)
        uart_layout.addWidget(self.uart_tx_label)
        uart_layout.addLayout(mode_row)
        uart_layout.addLayout(btn_row)
        bottom_layout.addWidget(uart_frame, 36)
        self._refresh_mode_buttons()

        root_layout.addWidget(bottom_frame, 25)

    def create_dir_card(self, title):
        card = QFrame()
        card.setMinimumWidth(105)
        card.current_state = "SAFE"
        card.setStyleSheet("background-color: #0d1117; border: 1.5px solid #238636; border-radius: 6px; padding: 3px;")
        vbox = QVBoxLayout(card)
        vbox.setContentsMargins(4, 3, 4, 3)
        vbox.setSpacing(2)

        lbl_title = QLabel(title)
        lbl_title.setFont(QFont("Monospace", 9, QFont.Bold))
        lbl_title.setAlignment(Qt.AlignCenter)

        lbl_stat = QLabel("SAFE (>5m)")
        lbl_stat.setFont(QFont("Monospace", 8, QFont.Bold))
        lbl_stat.setAlignment(Qt.AlignCenter)
        lbl_stat.setStyleSheet("color: #3fb950;")

        vbox.addWidget(lbl_title)
        vbox.addWidget(lbl_stat)
        card.lbl_stat = lbl_stat
        return card

    def update_dir_card_fast(self, card, info):
        dist = info.get('dist', 9.9)
        safe = info.get('safe', True)
        warn = info.get('warn', False)

        dist_str = f"{dist:.2f}m" if dist < 9.0 else ">5m"
        state = "BLOCKED" if not safe else ("WARN" if warn else "SAFE")
        
        if card.current_state != state:
            card.current_state = state
            if state == "BLOCKED":
                card.setStyleSheet("background-color: #2e0f14; border: 1.5px solid #f85149; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #f85149; font-weight: bold;")
            elif state == "WARN":
                card.setStyleSheet("background-color: #2b1d06; border: 1.5px solid #d29922; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #d29922; font-weight: bold;")
            else:
                card.setStyleSheet("background-color: #0d1117; border: 1.5px solid #238636; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #3fb950; font-weight: bold;")

        card.lbl_stat.setText(f"{state} ({dist_str})")

    def on_heading_slider_changed(self, val):
        self.front_offset_deg = float(val)
        self.heading_spin.blockSignals(True)
        self.heading_spin.setValue(val)
        self.heading_spin.blockSignals(False)
        self.lidar_worker.set_front_offset_deg(self.front_offset_deg)

    def on_heading_spin_changed(self, val):
        self.front_offset_deg = float(val)
        self.heading_slider.blockSignals(True)
        self.heading_slider.setValue(val)
        self.heading_slider.blockSignals(False)
        self.lidar_worker.set_front_offset_deg(self.front_offset_deg)

    def set_drive_mode(self, mode):
        self.drive_mode = mode
        if mode != "MANUAL":
            self._manual_cmd = (0.0, 0.0, 0.0)
        self._refresh_mode_buttons()

    def _refresh_mode_buttons(self):
        for m, btn in self.mode_buttons.items():
            if m == self.drive_mode:
                bg = "#238636" if m == "AUTO" else ("#1f6feb" if m == "MANUAL" else "#9e6a03")
                btn.setStyleSheet(
                    f"background-color: {bg}; color: #ffffff; font-weight: bold; "
                    "padding: 4px 8px; border-radius: 4px;"
                )
            else:
                btn.setStyleSheet(
                    "background-color: #21262d; color: #8b949e; font-weight: bold; "
                    "padding: 4px 8px; border-radius: 4px;"
                )

    def _dispatch_control_token(self, tok):
        action, payload = _interpret_control_token(tok, self.drive_mode)
        if action == "mode":
            self.set_drive_mode(payload)
        elif action == "move":
            self._manual_cmd = (payload[0], payload[1], time.monotonic())
        elif action == "estop":
            self.on_estop_clicked()
        elif action == "reset_estop":
            self.on_reset_estop_clicked()
        elif action == "quit":
            self.close()
            QApplication.quit()
        return action is not None

    def _on_tty_input(self):
        if self._tty_fd is None:
            return
        while select.select([self._tty_fd], [], [], 0.0)[0]:
            self._dispatch_control_token(_read_tty_token(self._tty_fd))

    def keyPressEvent(self, event):
        key = event.key()
        arrow = {
            Qt.Key_Up: "UP",
            Qt.Key_Down: "DOWN",
            Qt.Key_Left: "LEFT",
            Qt.Key_Right: "RIGHT",
        }.get(key)
        tok = arrow or (" " if key == Qt.Key_Space else event.text())
        if self._dispatch_control_token(tok):
            return
        super().keyPressEvent(event)

    def on_estop_clicked(self):
        self.udp_bridge.estop()

    def on_reset_estop_clicked(self):
        self.reset_estop_btn.setEnabled(False)
        threading.Thread(target=self._reset_estop_worker, daemon=True).start()

    def _reset_estop_worker(self):
        try:
            self.udp_bridge.reset_estop()
        finally:
            QTimer.singleShot(0, lambda: self.reset_estop_btn.setEnabled(True))

    def set_preset_heading(self, deg):
        self.front_offset_deg = float(deg)
        self.heading_slider.setValue(deg)
        self.heading_spin.setValue(deg)
        self.lidar_worker.set_front_offset_deg(self.front_offset_deg)



    def tick_gui(self):
        # 1. Update Camera Display (only push to X11 when a new frame arrives)
        cam_img, dets, fps, infer_ms, cam_seq = self.camera_worker.get_latest_data()
        if cam_img is not None and not cam_img.isNull() and cam_seq != self._last_cam_seq:
            self._last_cam_seq = cam_seq
            if self.lite_mode:
                cam_img = cam_img.scaled(360, 202, Qt.KeepAspectRatio, Qt.FastTransformation)
            self.cam_display.setPixmap(QPixmap.fromImage(cam_img))
            self.lidar_worker.set_camera_detections(dets)

        # 2. Update Fusion Map (Safety)
        fusion_data, fusion_seq, scan_active = self.lidar_worker.get_latest_fusion()
        if scan_active:
            self.lidar_badge.setText("LiDAR: LD_08 (ACTIVE)")
            self.lidar_badge.setStyleSheet("color: #3fb950; font-family: Monospace;")
        else:
            self.lidar_badge.setText("LiDAR: NO /scan (/dev/ttyUSB0)")
            self.lidar_badge.setStyleSheet("color: #d29922; font-family: Monospace; font-weight: bold;")

        # 2b. Update Depth Anything V3 panel & point cloud
        depth_img, d_min, d_max, points, colors, depth_seq, cloud_seq = self.depth_worker.get_latest()

        if hasattr(self, 'depth_display') and depth_img is not None and not depth_img.isNull() and depth_seq != self._last_depth_seq:
            self._last_depth_seq = depth_seq
            if self.lite_mode:
                depth_img = depth_img.scaled(360, 202, Qt.KeepAspectRatio, Qt.FastTransformation)
            self.depth_display.setPixmap(QPixmap.fromImage(depth_img))

        l_pts_count = len(fusion_data.get('front_3d_points', [])) + len(fusion_data.get('peripheral_2d_points', []))

        if self.lite_mode:
            if self.lite_cloud_label is not None and (fusion_seq != self._last_fusion_seq or depth_seq != self._last_depth_seq):
                self._last_fusion_seq = fusion_seq
                s = fusion_data['safety']
                objs = fusion_data.get('detected_3d_objects', [])
                self.lite_cloud_label.setText(
                    f"CAM: {fps:.1f} FPS | TRT: {infer_ms:.1f} ms | 3D Objects: {len(objs)}\n"
                    f"DEPTH: min={d_min:.2f}m max={d_max:.2f}m\n"
                    f"LIDAR PTS: {l_pts_count} | FRONT={s['front']['dist']:.2f}m\n"
                    f"BACK={s['back']['dist']:.2f}m LEFT={s['left']['dist']:.2f}m RIGHT={s['right']['dist']:.2f}m\n"
                    f"(Launch with --full on local monitor for OpenGL 3D view)"
                )
        else:
            if fusion_seq != self._last_fusion_seq:
                self._last_fusion_seq = fusion_seq
                l_pts = []
                for pt in fusion_data.get('front_3d_points', []):
                    l_pts.append([pt['x'], pt['z'], pt['y']])
                for pt in fusion_data.get('peripheral_2d_points', []):
                    l_pts.append([pt['x'], pt['z'], 0.0])

                if l_pts:
                    l_pts_arr = np.array(l_pts, dtype=np.float32)
                    l_colors = _rviz_rainbow_colors(l_pts_arr)
                    self.lidar_scatter.setData(pos=l_pts_arr, color=l_colors, size=5.5)
                    rays = np.zeros((len(l_pts) * 2, 3), dtype=np.float32)
                    rays[1::2] = l_pts_arr
                    ray_colors = np.zeros((len(l_pts) * 2, 4), dtype=np.float32)
                    ray_colors[0::2] = [1.0, 0.25, 0.15, 0.06]
                    ray_colors[1::2] = [1.0, 0.25, 0.15, 0.45]
                    self.lidar_rays.setData(pos=rays, color=ray_colors)
                else:
                    self.lidar_scatter.setData(pos=np.zeros((1, 3)))
                    self.lidar_rays.setData(pos=np.zeros((2, 3)))

        s_d = fusion_data['safety']
        self.cloud_stats_label.setText(
            f"lidar pts: {l_pts_count} | F={s_d['front']['dist']:.2f}m B={s_d['back']['dist']:.2f}m "
            f"L={s_d['left']['dist']:.2f}m R={s_d['right']['dist']:.2f}m"
        )

        # Pass front 3D points to camera worker for VSLAM depth back-projection
        self.camera_worker.set_front_3d_data(
            fusion_data.get('front_3d_points', []),
            fusion_data.get('detected_3d_objects', [])
        )

        # 3. Update Safety Status & Raspberry Pi UDP Bridge (Mode 1: AUTO)
        safety = fusion_data['safety']
        self.update_dir_card_fast(self.card_f, safety['front'])
        self.update_dir_card_fast(self.card_b, safety['back'])
        self.update_dir_card_fast(self.card_l, safety['left'])
        self.update_dir_card_fast(self.card_r, safety['right'])

        rec = safety['recommended_cmd']
        self.rec_label.setText(f"RECOMMENDED: {rec}")
        if rec == "FORWARD":
            self.rec_label.setStyleSheet("color: #3fb950;")
        elif rec == "HALT":
            self.rec_label.setStyleSheet("color: #f85149;")
        else:
            self.rec_label.setStyleSheet("color: #d29922;")

        if self.drive_mode == "AUTO":
            lin, ang, safety_state = _safety_to_motion(safety)
            cmd_label = rec
        elif self.drive_mode == "MANUAL":
            m_lin, m_ang, m_t = self._manual_cmd
            if time.monotonic() - m_t < 0.5:
                lin, ang, safety_state, cmd_label = m_lin, m_ang, "SAFE", "MANUAL_KEY"
            else:
                lin, ang, safety_state, cmd_label = 0.0, 0.0, "SAFE", "MANUAL_IDLE"
        else:
            lin, ang, safety_state, cmd_label = 0.0, 0.0, "STOP", "IDLE"

        self.udp_bridge.set_velocity(lin, ang, safety_state, self.drive_mode)

        # Pi Link Monitor readout
        pi_state = self.udp_bridge.pi_state()
        tel = self.udp_bridge.telemetry or {}
        l_pwm = tel.get("left_pwm", 0)
        r_pwm = tel.get("right_pwm", 0)
        ack_seq = tel.get("ack_seq", "--")
        reason = tel.get("reason", "--")
        wdog = tel.get("watchdog", "--")
        self.uart_tx_label.setText(
            f"Mode: {self.drive_mode} | Nav: {cmd_label} ({safety_state}) v={lin:.2f} w={ang:.2f}\n"
            f"Pi: {pi_state} ({reason}) | Ack: #{ack_seq} | L={l_pwm}% R={r_pwm}% | Wdog: {wdog}"
        )
        self.pi_badge.setText(f"Pi Link: {pi_state}")
        if pi_state == "ARMED":
            self.pi_badge.setStyleSheet("color: #3fb950; font-family: Monospace; font-weight: bold;")
        elif pi_state == "DISARMED":
            self.pi_badge.setStyleSheet("color: #d29922; font-family: Monospace; font-weight: bold;")
        else:
            self.pi_badge.setStyleSheet("color: #dc2626; font-family: Monospace; font-weight: bold;")

    def closeEvent(self, event):
        self.ui_timer.stop()
        if getattr(self, '_tty_notifier', None) is not None:
            self._tty_notifier.setEnabled(False)
        if getattr(self, '_old_tty', None) is not None and self._tty_fd is not None:
            try:
                termios.tcsetattr(self._tty_fd, termios.TCSADRAIN, self._old_tty)
            except Exception:
                pass
            self._old_tty = None
        if hasattr(self, 'camera_worker'):
            self.camera_worker.stop()
        if hasattr(self, 'lidar_worker'):
            self.lidar_worker.stop()
        if hasattr(self, 'depth_worker'):
            self.depth_worker.stop()
        if hasattr(self, 'udp_bridge'):
            self.udp_bridge.close()
            
        if hasattr(self, 'camera_worker'):
            self.camera_worker.wait(500)
        if hasattr(self, 'lidar_worker'):
            self.lidar_worker.wait(500)
        if hasattr(self, 'depth_worker'):
            self.depth_worker.wait(500)
        
        try:
            rclpy.shutdown()
        except Exception:
            pass
        event.accept()


def run_headless():
    """Run perception fusion + UdpBridge without X11 GUI (zero rendering lag over SSH)."""
    core_app = QCoreApplication(sys.argv)
    front_offset_deg = 0.0
    if os.path.exists(CONFIG_FILE):
        try:
            with open(CONFIG_FILE, 'r') as f:
                front_offset_deg = float(json.load(f).get('front_offset_deg', 0.0))
        except Exception:
            pass

    mapper = SpatialFusionMapper(fov_deg=68.0, safe_dist_m=0.55, warn_dist_m=1.00, front_offset_deg=front_offset_deg)
    bridge = UdpBridge().start()
    lidar_worker = LidarFusionWorker(mapper)
    camera_worker = CameraYoloWorker(render=False)
    lidar_worker.start()
    camera_worker.start()

    drive_mode = "AUTO"
    manual_cmd = (0.0, 0.0, 0.0)
    last_print = 0.0
    has_tty = sys.stdin.isatty()
    old_tty = termios.tcgetattr(sys.stdin.fileno()) if has_tty else None
    if has_tty:
        tty.setcbreak(sys.stdin.fileno())

    print("[Headless] Running Sub-3D Fusion -> UdpBridge (no GUI).")
    print("[Headless] Keys: [A]=AUTO  [M]=MANUAL  [S]=E-STOP  [R]=RESET  [Space/I]=IDLE  [Arrows/wasd]=Move(MANUAL)  [Q]=QUIT")
    print("[Headless] Note: inside MANUAL, use Arrows or Shift+A (AUTO) / Shift+S (E-STOP); lowercase w/a/s/d move.")
    try:
        while True:
            core_app.processEvents()
            while has_tty and select.select([sys.stdin], [], [], 0.0)[0]:
                tok = _read_tty_token(sys.stdin.fileno())
                action, payload = _interpret_control_token(tok, drive_mode)
                if action == "quit":
                    raise KeyboardInterrupt
                elif action == "mode":
                    drive_mode = payload
                    if drive_mode != "MANUAL":
                        manual_cmd = (0.0, 0.0, 0.0)
                elif action == "move":
                    manual_cmd = (payload[0], payload[1], time.monotonic())
                elif action == "estop":
                    bridge.estop()
                elif action == "reset_estop":
                    threading.Thread(target=bridge.reset_estop, daemon=True).start()

            _, dets, fps, infer_ms, _ = camera_worker.get_latest_data()
            lidar_worker.set_camera_detections(dets)
            fusion_data, _, _ = lidar_worker.get_latest_fusion()
            camera_worker.set_front_3d_data(
                fusion_data.get('front_3d_points', []),
                fusion_data.get('detected_3d_objects', [])
            )

            safety = fusion_data['safety']
            rec = safety['recommended_cmd']
            if drive_mode == "AUTO":
                lin, ang, safety_state = _safety_to_motion(safety)
                cmd_label = rec
            elif drive_mode == "MANUAL":
                m_lin, m_ang, m_t = manual_cmd
                if time.monotonic() - m_t < 0.5:
                    lin, ang, safety_state, cmd_label = m_lin, m_ang, "SAFE", "MANUAL_KEY"
                else:
                    lin, ang, safety_state, cmd_label = 0.0, 0.0, "SAFE", "MANUAL_IDLE"
            else:
                lin, ang, safety_state, cmd_label = 0.0, 0.0, "STOP", "IDLE"

            bridge.set_velocity(lin, ang, safety_state, drive_mode)

            now = time.monotonic()
            if now - last_print >= 0.5:
                last_print = now
                pi_state = bridge.pi_state()
                tel = bridge.telemetry or {}
                print(
                    f"\r[{drive_mode:6s}] {cmd_label:10s} ({safety_state:4s}) v={lin:+.2f} w={ang:+.2f} | "
                    f"Pi={pi_state:8s} L={tel.get('left_pwm', 0):3d}% R={tel.get('right_pwm', 0):3d}%   ",
                    end="", flush=True
                )
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        if old_tty is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_tty)
        camera_worker.stop()
        lidar_worker.stop()
        bridge.close()
        camera_worker.wait(500)
        lidar_worker.wait(500)
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Jetson Sub-3D Fusion & RPi Motion Dashboard")
    mode_grp = parser.add_mutually_exclusive_group()
    mode_grp.add_argument("--lite", action="store_true", help="Lightweight GUI (no OpenGL 3D, fast over SSH)")
    mode_grp.add_argument("--full", action="store_true", help="Full OpenGL 3D GUI even over SSH")
    mode_grp.add_argument("--headless", action="store_true", help="No GUI window (terminal mode + UdpBridge)")
    args, qt_args = parser.parse_known_args()

    _init_ros()

    if args.headless:
        run_headless()
    else:
        lite = True if args.lite else (False if args.full else _is_remote_x11())
        if lite:
            print("[DashboardApp] Remote X11 / --lite mode: disabling OpenGL 3D & throttling GUI to 8 Hz for smooth SSH rendering.", flush=True)
        app = QApplication([sys.argv[0]] + qt_args)
        window = DashboardApp(lite_mode=lite)

        # Wake Qt's C++ event loop immediately on Ctrl+C / SIGTERM via socketpair + QSocketNotifier
        sig_rd, sig_wr = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        sig_rd.setblocking(False)
        sig_wr.setblocking(False)
        signal.set_wakeup_fd(sig_wr.fileno())
        shutting_down = [False]

        def _request_shutdown(*_):
            if shutting_down[0]:
                os._exit(130)
            shutting_down[0] = True
            print("\n[DashboardApp] Ctrl+C received, shutting down cleanly...", flush=True)
            window.close()
            app.quit()

        signal.signal(signal.SIGINT, _request_shutdown)
        signal.signal(signal.SIGTERM, _request_shutdown)

        sig_notifier = QSocketNotifier(sig_rd.fileno(), QSocketNotifier.Read)
        def _on_sig_socket():
            sig_notifier.setEnabled(False)
            try:
                sig_rd.recv(64)
            except OSError:
                pass
            _request_shutdown()
        sig_notifier.activated.connect(_on_sig_socket)

        # Periodic Python wakeup as backup so Python signal handlers always run
        sig_pump = QTimer()
        sig_pump.start(150)
        sig_pump.timeout.connect(lambda: None)

        window.show()
        rc = app.exec_()
        signal.set_wakeup_fd(-1)
        sig_rd.close()
        sig_wr.close()
        sys.exit(rc)
