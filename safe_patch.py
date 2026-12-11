import re

with open("dashboard.py", "r") as f:
    content = f.read()

# 1. Rename CameraVSLAMWorker to CameraYoloWorker
content = content.replace("CameraVSLAMWorker", "CameraYoloWorker")

# 2. Remove VSLAM from CameraYoloWorker
# Replace the VSLAM processing part
vslam_process_old = """            # 2. Run VSLAM Tracking & 3D Back-Projection
            with self._lock:
                front_pts = self.latest_front_3d_points
                objs_3d = self.latest_3d_objects

            vslam_res = self.vslam.process_frame(frame, front_pts)

            # 3. Fast In-Place Annotation
            # Draw visual tracked keypoint crosses (green neon dots)
            active_kps = vslam_res.get('active_2d_points', [])
            if len(active_kps) > 0:
                for pt in active_kps:
                    px, py = int(pt[0]), int(pt[1])
                    cv2.drawMarker(frame, (px, py), (0, 255, 180), cv2.MARKER_CROSS, 4, 1)

            # Draw HUD
            pose = vslam_res.get('pose', (0.0, 0.0, 0.0, 0.0))
            cv2.putText(
                frame, f"TRT: {infer_ms:.1f}ms | {self.fps:.1f} FPS | VSLAM: {len(vslam_res['map_points'])} pts",
                (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2
            )
            cv2.putText(
                frame, f"Pose: X:{pose[0]:+.2f}m Z:{pose[2]:+.2f}m Yaw:{math.degrees(pose[3]):+.1f}°",
                (12, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (88, 166, 255), 1
            )"""

vslam_process_new = """            with self._lock:
                front_pts = self.latest_front_3d_points
                objs_3d = self.latest_3d_objects

            cv2.putText(
                frame, f"TRT: {infer_ms:.1f}ms | {self.fps:.1f} FPS",
                (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2
            )"""
content = content.replace(vslam_process_old, vslam_process_new)

# Remove self.vslam initialization and vslam_data
content = re.sub(r'        self\.vslam = VSLAMTracker\(.*?max_map_points=900\)\n', '', content)
content = re.sub(r"        self\.latest_vslam_data = \{\n.*?'process_ms': 0\.0\n        \}\n", '', content, flags=re.DOTALL)
content = re.sub(r'    def reset_vslam_map\(self\):\n        self\.vslam\.reset\(\)\n', '', content)
content = content.replace("return self.latest_qpixmap, self.latest_detections, self.latest_vslam_data, self.fps, self.infer_ms", "return self.latest_qpixmap, self.latest_detections, self.fps, self.infer_ms")
content = content.replace("self.latest_vslam_data = vslam_res", "")

# 3. Remove Sub3DMapWidget and QTabWidget from UI
tabs_old = """        # Right Panel: Tabs for VSLAM and Depth Anything
        tabs_frame = QFrame()
        tabs_frame.setStyleSheet("background-color: #11141c; border: 1px solid #283040; border-radius: 8px;")
        tabs_layout = QVBoxLayout(tabs_frame)
        tabs_layout.setContentsMargins(4, 4, 4, 4)
        
        self.right_tabs = QTabWidget()
        self.right_tabs.setStyleSheet(\"\"\"
            QTabWidget::pane { border: 0; }
            QTabBar::tab { background: #21262d; color: #8b949e; padding: 8px 16px; margin-right: 4px; border-radius: 4px; font-family: Monospace; font-weight: bold; }
            QTabBar::tab:selected { background: #1f6feb; color: #ffffff; }
        \"\"\")
        tabs_layout.addWidget(self.right_tabs)

        # Tab 1: VSLAM Map
        vslam_tab = QWidget()
        vslam_layout = QVBoxLayout(vslam_tab)
        vslam_layout.setContentsMargins(0, 8, 0, 0)
        self.sub3d_widget = Sub3DMapWidget()
        self.sub3d_widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        vslam_layout.addWidget(self.sub3d_widget)
        self.right_tabs.addTab(vslam_tab, "VSLAM MAP")

        # Tab 2: Depth Anything
        depth_tab = QWidget()
        depth_layout = QVBoxLayout(depth_tab)
        depth_layout.setContentsMargins(0, 8, 0, 0)"""

tabs_new = """        # Right: Depth Anything V3 -- Depth Map + Live 3D Point Cloud
        map_frame = QFrame()
        map_frame.setStyleSheet("background-color: #11141c; border: 1px solid #283040; border-radius: 8px;")
        depth_layout = QVBoxLayout(map_frame)
        depth_layout.setContentsMargins(8, 8, 8, 8)
        
        map_title = QLabel("DEPTH ANYTHING V3 (COLORIZED DEPTH + LIVE 3D POINT CLOUD)")
        map_title.setFont(QFont("Monospace", 9, QFont.Bold))
        map_title.setStyleSheet("color: #58a6ff;")
        depth_layout.addWidget(map_title)"""

content = content.replace(tabs_old, tabs_new)

# Fix the end of the tabs block
content = content.replace("        self.right_tabs.addTab(depth_tab, \"DEPTH ANYTHING V3\")\n\n        main_split.addWidget(tabs_frame, 56)", "        main_split.addWidget(map_frame, 56)")

# Fix VSLAM reset button
vslam_btn_str = """        # VSLAM Reset Button
        vslam_lbl = QLabel("VSLAM:")
        vslam_lbl.setFont(QFont("Monospace", 9, QFont.Bold))
        vslam_lbl.setStyleSheet("color: #7ee787;")
        calib_layout.addWidget(vslam_lbl)

        self.reset_vslam_btn = QPushButton("🔄 RESET VSLAM MAP")
        self.reset_vslam_btn.setFont(QFont("Monospace", 8, QFont.Bold))
        self.reset_vslam_btn.setStyleSheet("background-color: #30363d; color: #7ee787; border: 1px solid #388bfd; border-radius: 4px; padding: 4px 10px;")
        self.reset_vslam_btn.clicked.connect(self.on_reset_vslam_clicked)
        calib_layout.addWidget(self.reset_vslam_btn)"""
content = content.replace(vslam_btn_str, "")

content = re.sub(r'    def on_reset_vslam_clicked\(self\):\n        self\.camera_worker\.reset_vslam_map\(\)\n        self\.reset_vslam_btn\.setText\("✓ VSLAM RESET!"\)\n        QTimer\.singleShot\(1500, lambda: self\.reset_vslam_btn\.setText\("🔄 RESET VSLAM MAP"\)\)\n', '', content)


# Fix tick_gui
tick_gui_old = """        # 1. Update Camera Display & VSLAM features
        pix, dets, vslam_data, fps, infer_ms = self.camera_worker.get_latest_data()
        if pix is not None and not pix.isNull():
            self.cam_display.setPixmap(pix)
            self.lidar_worker.set_camera_detections(dets)

        # 2. Update Sub-3D VSLAM & Radar Map
        fusion_data = self.lidar_worker.get_latest_fusion()
        self.sub3d_widget.update_map(fusion_data, vslam_data)

        # 2b. Update Depth Anything V3 panel"""

tick_gui_new = """        # 1. Update Camera Display
        pix, dets, fps, infer_ms = self.camera_worker.get_latest_data()
        if pix is not None and not pix.isNull():
            self.cam_display.setPixmap(pix)
            self.lidar_worker.set_camera_detections(dets)

        # 2. Update Fusion Map (Safety)
        fusion_data = self.lidar_worker.get_latest_fusion()

        # 2b. Update Depth Anything V3 panel"""
content = content.replace(tick_gui_old, tick_gui_new)


# Add LiDAR scatter visualization
grid_add = """        self.scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=2.0, pxMode=True)
        self.gl_view.addItem(self.scatter)"""
new_grid_add = grid_add + """
        self.lidar_scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=4.0, color=(1.0, 0.0, 0.0, 1.0), pxMode=True)
        self.gl_view.addItem(self.lidar_scatter)"""
content = content.replace(grid_add, new_grid_add)

scatter_update = """        if points.shape[0] > 0:
            self.scatter.setData(pos=points, size=2.0)
            self.cloud_stats_label.setText(f"points: {points.shape[0]}")"""

new_scatter_update = scatter_update + """

        # LiDAR points (X=right, Y=forward, Z=up)
        l_pts = []
        for pt in fusion_data.get('front_3d_points', []):
            l_pts.append([pt['x'], pt['z'], pt['y']])
        for pt in fusion_data.get('peripheral_2d_points', []):
            l_pts.append([pt['x'], pt['z'], 0.0])
        
        if l_pts:
            l_pts_arr = np.array(l_pts, dtype=np.float32)
            self.lidar_scatter.setData(pos=l_pts_arr)
        else:
            self.lidar_scatter.setData(pos=np.zeros((1,3)))"""

content = content.replace(scatter_update, new_scatter_update)

content = content.replace('from vslam_tracker import VSLAMTracker\n', '')
content = content.replace('from sub3d_map_widget import Sub3DMapWidget\n', '')
content = content.replace(', QTabWidget', '')

with open("dashboard.py", "w") as f:
    f.write(content)
