import re

with open("dashboard.py", "r") as f:
    content = f.read()

# 1. Remove VSLAM import
content = re.sub(r'from vslam_tracker import VSLAMTracker\n', '', content)
content = re.sub(r'from sub3d_map_widget import Sub3DMapWidget\n', '', content)

# 2. Rename CameraVSLAMWorker to CameraYoloWorker and remove VSLAM logic
content = content.replace("CameraVSLAMWorker", "CameraYoloWorker")

camera_worker_start = content.find("class CameraYoloWorker(QThread):")
camera_worker_end = content.find("class UARTWorker(QThread):")
camera_worker_code = content[camera_worker_start:camera_worker_end]

# Modify the camera worker code
new_camera_worker = """class CameraYoloWorker(QThread):
    def __init__(self, camera_id=0, engine_path='/home/orin/ros2_ws/yolov8n.engine'):
        super().__init__()
        self.camera_id = camera_id
        self.engine_path = engine_path
        self.running = True
        
        self._lock = threading.Lock()
        self.latest_qpixmap = None
        self.latest_detections = []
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
            return self.latest_qpixmap, self.latest_detections, self.fps, self.infer_ms

    def run(self):
        detector = TensorRTYOLO(self.engine_path, conf_thresh=0.35, nms_thresh=0.45)
        
        cap = None
        for attempt in range(4):
            cap = cv2.VideoCapture(self.camera_id, cv2.CAP_V4L2)
            if cap.isOpened():
                break
            time.sleep(0.3)

        if not cap or not cap.isOpened():
            print(f"[CameraYoloWorker] ERROR: Cannot open /dev/video{self.camera_id}", flush=True)
            return

        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 360)
        cap.set(cv2.CAP_PROP_FPS, 30)

        frame_count = 0
        t_start = time.perf_counter()
        
        while self.running:
            ret, frame = cap.read()
            if not ret:
                time.sleep(0.01)
                continue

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

            # Convert to QPixmap directly in worker thread
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb.shape
            qimg = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888)
            pix = QPixmap.fromImage(qimg)

            with self._lock:
                self.latest_qpixmap = pix
                self.latest_detections = detections

        cap.release()

    def stop(self):
        self.running = False

"""
content = content[:camera_worker_start] + new_camera_worker + content[camera_worker_end:]


# 3. Update init to not use tabs and remove VSLAM button
vslam_btn_block = """        # VSLAM Reset Button
        vslam_lbl = QLabel("VSLAM:")
        vslam_lbl.setFont(QFont("Monospace", 9, QFont.Bold))
        vslam_lbl.setStyleSheet("color: #7ee787;")
        calib_layout.addWidget(vslam_lbl)

        self.reset_vslam_btn = QPushButton("🔄 RESET VSLAM MAP")
        self.reset_vslam_btn.setFont(QFont("Monospace", 8, QFont.Bold))
        self.reset_vslam_btn.setStyleSheet("background-color: #30363d; color: #7ee787; border: 1px solid #388bfd; border-radius: 4px; padding: 4px 10px;")
        self.reset_vslam_btn.clicked.connect(self.on_reset_vslam_clicked)
        calib_layout.addWidget(self.reset_vslam_btn)"""

content = content.replace(vslam_btn_block, "")

# 4. Remove tabs layout and replace with simple depth frame
tabs_block_start = content.find("        # Right Panel: Tabs for VSLAM and Depth Anything")
tabs_block_end = content.find("        main_split.addWidget(tabs_frame, 56)") + len("        main_split.addWidget(tabs_frame, 56)")
tabs_block = content[tabs_block_start:tabs_block_end]

depth_frame_code = """        # Right: Depth Anything V3 -- Depth Map + Live 3D Point Cloud
        map_frame = QFrame()
        map_frame.setStyleSheet("background-color: #11141c; border: 1px solid #283040; border-radius: 8px;")
        map_layout = QVBoxLayout(map_frame)
        map_layout.setContentsMargins(8, 8, 8, 8)

        map_title = QLabel("DEPTH ANYTHING V3 (COLORIZED DEPTH + LIVE 3D POINT CLOUD)")
        map_title.setFont(QFont("Monospace", 9, QFont.Bold))
        map_title.setStyleSheet("color: #58a6ff;")
        map_layout.addWidget(map_title)

        depth_split = QHBoxLayout()
        depth_split.setSpacing(8)

        # Left half: colorized depth map
        depth_sub_frame = QFrame()
        depth_sub_layout = QVBoxLayout(depth_sub_frame)
        depth_sub_layout.setContentsMargins(0, 0, 0, 0)
        self.depth_display = QLabel("Waiting for depth...")
        self.depth_display.setAlignment(Qt.AlignCenter)
        self.depth_display.setMinimumSize(260, 260)
        self.depth_display.setStyleSheet("background-color: #0d1117; border-radius: 4px; color: #6e7681;")
        self.depth_display.setScaledContents(False)
        self.depth_display.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        depth_sub_layout.addWidget(self.depth_display)
        self.depth_stats_label = QLabel("min: -- m | max: -- m")
        self.depth_stats_label.setFont(QFont("Monospace", 8))
        self.depth_stats_label.setStyleSheet("color: #8b949e;")
        depth_sub_layout.addWidget(self.depth_stats_label)
        depth_split.addWidget(depth_sub_frame, 50)

        # Right half: live 3D point cloud
        cloud_sub_frame = QFrame()
        cloud_sub_layout = QVBoxLayout(cloud_sub_frame)
        cloud_sub_layout.setContentsMargins(0, 0, 0, 0)
        self.gl_view = gl.GLViewWidget()
        self.gl_view.setCameraPosition(distance=8, elevation=20, azimuth=-90)
        self.gl_view.setBackgroundColor(pg.mkColor("#0d1117"))
        grid = gl.GLGridItem()
        grid.setSize(x=20, y=20)
        grid.setSpacing(x=1, y=1)
        self.gl_view.addItem(grid)
        self.scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=2.0, pxMode=True)
        self.gl_view.addItem(self.scatter)
        cloud_sub_layout.addWidget(self.gl_view)
        self.cloud_stats_label = QLabel("points: 0")
        self.cloud_stats_label.setFont(QFont("Monospace", 8))
        self.cloud_stats_label.setStyleSheet("color: #8b949e;")
        cloud_sub_layout.addWidget(self.cloud_stats_label)
        depth_split.addWidget(cloud_sub_frame, 50)

        map_layout.addLayout(depth_split)
        self._cloud_autofit_done = False

        main_split.addWidget(map_frame, 56)"""

content = content[:tabs_block_start] + depth_frame_code + content[tabs_block_end:]


# 5. Fix tick_gui 
old_tick_gui = """    def tick_gui(self):
        # 1. Update Camera Display & VSLAM features
        pix, dets, vslam_data, fps, infer_ms = self.camera_worker.get_latest_data()
        if pix is not None and not pix.isNull():
            self.cam_display.setPixmap(pix)
            self.lidar_worker.set_camera_detections(dets)

        # 2. Update Sub-3D VSLAM & Radar Map
        fusion_data = self.lidar_worker.get_latest_fusion()
        self.sub3d_widget.update_map(fusion_data, vslam_data)"""

new_tick_gui = """    def tick_gui(self):
        # 1. Update Camera Display
        pix, dets, fps, infer_ms = self.camera_worker.get_latest_data()
        if pix is not None and not pix.isNull():
            self.cam_display.setPixmap(pix)
            self.lidar_worker.set_camera_detections(dets)

        # 2. Update Fusion Map (Safety)
        fusion_data = self.lidar_worker.get_latest_fusion()"""
content = content.replace(old_tick_gui, new_tick_gui)

# Also remove on_reset_vslam_clicked
reset_vslam_func = """    def on_reset_vslam_clicked(self):
        self.camera_worker.reset_vslam_map()
        self.reset_vslam_btn.setText("✓ VSLAM RESET!")
        QTimer.singleShot(1500, lambda: self.reset_vslam_btn.setText("🔄 RESET VSLAM MAP"))"""
content = content.replace(reset_vslam_func, "")

# Remove QTabWidget from imports
content = content.replace(", QTabWidget", "")

with open("dashboard.py", "w") as f:
    f.write(content)
