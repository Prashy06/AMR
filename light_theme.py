import re

with open("dashboard.py", "r") as f:
    content = f.read()

# Remove Sub3DMapWidget and tabs completely
tabs_regex = r'        # Right Panel: Tabs for LiDAR Mapping and Depth Anything.*?main_split\.addWidget\(tabs_frame, 56\)'

light_map_frame = """        # Right: Depth Anything V3 -- Depth Map + Live 3D Point Cloud
        map_frame = QFrame()
        map_frame.setStyleSheet("background-color: #ffffff; border: 1px solid #d0d7de; border-radius: 8px;")
        depth_layout = QVBoxLayout(map_frame)
        depth_layout.setContentsMargins(12, 12, 12, 12)

        map_title = QLabel("DEPTH ANYTHING V3 (COLORIZED DEPTH + LIVE 3D POINT CLOUD)")
        map_title.setFont(QFont("Segoe UI", 10, QFont.Bold))
        map_title.setStyleSheet("color: #0969da;")
        depth_layout.addWidget(map_title)

        depth_split = QHBoxLayout()
        depth_split.setSpacing(12)

        # Left half: colorized depth map
        depth_sub_frame = QFrame()
        depth_sub_layout = QVBoxLayout(depth_sub_frame)
        depth_sub_layout.setContentsMargins(0, 0, 0, 0)
        self.depth_display = QLabel("Waiting for depth...")
        self.depth_display.setAlignment(Qt.AlignCenter)
        self.depth_display.setMinimumSize(260, 260)
        self.depth_display.setStyleSheet("background-color: #f6f8fa; border: 1px solid #d0d7de; border-radius: 6px; color: #57606a;")
        self.depth_display.setScaledContents(False)
        self.depth_display.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        depth_sub_layout.addWidget(self.depth_display)
        self.depth_stats_label = QLabel("min: -- m | max: -- m")
        self.depth_stats_label.setFont(QFont("Consolas", 9))
        self.depth_stats_label.setStyleSheet("color: #57606a;")
        depth_sub_layout.addWidget(self.depth_stats_label)
        depth_split.addWidget(depth_sub_frame, 50)

        # Right half: live 3D point cloud
        cloud_sub_frame = QFrame()
        cloud_sub_layout = QVBoxLayout(cloud_sub_frame)
        cloud_sub_layout.setContentsMargins(0, 0, 0, 0)
        self.gl_view = gl.GLViewWidget()
        self.gl_view.setCameraPosition(distance=8, elevation=20, azimuth=-90)
        self.gl_view.setBackgroundColor(pg.mkColor("#f6f8fa"))
        
        # Draw a clean bounding box or grid
        grid = gl.GLGridItem()
        grid.setSize(x=20, y=20)
        grid.setSpacing(x=1, y=1)
        grid.setColor((150, 150, 160, 120))
        self.gl_view.addItem(grid)
        
        self.scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=3.0, pxMode=True)
        self.gl_view.addItem(self.scatter)
        self.lidar_scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=5.0, color=(0.8, 0.1, 0.1, 1.0), pxMode=True)
        self.gl_view.addItem(self.lidar_scatter)
        
        # Outline for the GL widget
        gl_wrapper = QFrame()
        gl_wrapper.setStyleSheet("border: 1px solid #d0d7de; border-radius: 6px;")
        gl_layout = QVBoxLayout(gl_wrapper)
        gl_layout.setContentsMargins(1, 1, 1, 1)
        gl_layout.addWidget(self.gl_view)
        
        cloud_sub_layout.addWidget(gl_wrapper)
        self.cloud_stats_label = QLabel("points: 0")
        self.cloud_stats_label.setFont(QFont("Consolas", 9))
        self.cloud_stats_label.setStyleSheet("color: #57606a;")
        cloud_sub_layout.addWidget(self.cloud_stats_label)
        depth_split.addWidget(cloud_sub_frame, 50)

        depth_layout.addLayout(depth_split)
        self._cloud_autofit_done = False
        
        main_split.addWidget(map_frame, 56)"""

content = re.sub(tabs_regex, light_map_frame, content, flags=re.DOTALL)

# Fix tick_gui: remove sub3d_widget.update_map
tick_gui_old = """        # 2. Update Fusion Map (Safety & Sub3D)
        fusion_data = self.lidar_worker.get_latest_fusion()
        self.sub3d_widget.update_map(fusion_data, None)"""
tick_gui_new = """        # 2. Update Fusion Map (Safety)
        fusion_data = self.lidar_worker.get_latest_fusion()"""
content = content.replace(tick_gui_old, tick_gui_new)

# Remove imports
content = content.replace("from sub3d_map_widget import Sub3DMapWidget\n", "")
content = content.replace("    QTabWidget,\n", "")

# Apply light theme to the rest of the app
content = content.replace('self.setStyleSheet("background-color: #0b0e14; color: #d0d7de;")', 'self.setStyleSheet("background-color: #f0f2f5; color: #24292f;")')
content = content.replace('header.setStyleSheet("background-color: #161b22; border: 1px solid #30363d; border-radius: 6px; padding: 6px 14px;")', 'header.setStyleSheet("background-color: #ffffff; border: 1px solid #d0d7de; border-radius: 6px; padding: 6px 14px;")')
content = content.replace('title_lbl.setStyleSheet("color: #c9d1d9;")', 'title_lbl.setStyleSheet("color: #24292f;")')
content = content.replace('self.fps_lbl.setStyleSheet("color: #79c0ff;")', 'self.fps_lbl.setStyleSheet("color: #0969da;")')
content = content.replace('self.trt_lbl.setStyleSheet("color: #79c0ff;")', 'self.trt_lbl.setStyleSheet("color: #0969da;")')
content = content.replace('self.opencr_badge.setStyleSheet("color: #79c0ff;")', 'self.opencr_badge.setStyleSheet("color: #0969da;")')
content = content.replace('calib_frame.setStyleSheet("background-color: #11141c; border: 1px solid #283040; border-radius: 6px; padding: 6px 12px;")', 'calib_frame.setStyleSheet("background-color: #ffffff; border: 1px solid #d0d7de; border-radius: 6px; padding: 6px 12px;")')
content = content.replace('heading_lbl.setStyleSheet("color: #c9d1d9;")', 'heading_lbl.setStyleSheet("color: #24292f;")')
content = content.replace('self.heading_spin.setStyleSheet("background-color: #0d1117; color: #58a6ff; border: 1px solid #30363d; border-radius: 4px; padding: 2px 6px;")', 'self.heading_spin.setStyleSheet("background-color: #ffffff; color: #0969da; border: 1px solid #d0d7de; border-radius: 4px; padding: 2px 6px;")')
content = content.replace('btn.setStyleSheet("background-color: #21262d; color: #c9d1d9; border: 1px solid #30363d; border-radius: 4px; padding: 3px 8px;")', 'btn.setStyleSheet("background-color: #f6f8fa; color: #24292f; border: 1px solid #d0d7de; border-radius: 4px; padding: 3px 8px;")')
content = content.replace('self.save_btn.setStyleSheet("background-color: #238636; color: #ffffff; border-radius: 4px; padding: 4px 10px;")', 'self.save_btn.setStyleSheet("background-color: #1a7f37; color: #ffffff; border-radius: 4px; padding: 4px 10px;")')

content = content.replace('cam_frame.setStyleSheet("background-color: #11141c; border: 1px solid #283040; border-radius: 8px;")', 'cam_frame.setStyleSheet("background-color: #ffffff; border: 1px solid #d0d7de; border-radius: 8px;")')
content = content.replace('cam_title.setStyleSheet("color: #58a6ff;")', 'cam_title.setStyleSheet("color: #0969da;")')
content = content.replace('self.cam_display.setStyleSheet("background-color: #0d1117; border-radius: 4px;")', 'self.cam_display.setStyleSheet("background-color: #000000; border-radius: 4px;")') # keep video dark

content = content.replace('bottom_frame.setStyleSheet("background-color: #161b22; border: 1px solid #30363d; border-radius: 8px; padding: 8px;")', 'bottom_frame.setStyleSheet("background-color: #ffffff; border: 1px solid #d0d7de; border-radius: 8px; padding: 8px;")')
content = content.replace('cards_frame.setStyleSheet("background-color: #0d1117; border: 1px solid #21262d; border-radius: 6px; padding: 6px;")', 'cards_frame.setStyleSheet("background-color: #f6f8fa; border: 1px solid #d0d7de; border-radius: 6px; padding: 6px;")')
content = content.replace('cards_title.setStyleSheet("color: #8b949e;")', 'cards_title.setStyleSheet("color: #57606a;")')

content = content.replace('rec_frame.setStyleSheet("background-color: #0d1117; border: 1px solid #21262d; border-radius: 6px; padding: 6px;")', 'rec_frame.setStyleSheet("background-color: #f6f8fa; border: 1px solid #d0d7de; border-radius: 6px; padding: 6px;")')
content = content.replace('rec_title.setStyleSheet("color: #8b949e;")', 'rec_title.setStyleSheet("color: #57606a;")')
content = content.replace('self.rec_label.setStyleSheet("color: #3fb950;")', 'self.rec_label.setStyleSheet("color: #1a7f37;")')

content = content.replace('uart_frame.setStyleSheet("background-color: #0d1117; border: 1px solid #21262d; border-radius: 6px; padding: 6px;")', 'uart_frame.setStyleSheet("background-color: #f6f8fa; border: 1px solid #d0d7de; border-radius: 6px; padding: 6px;")')
content = content.replace('uart_title.setStyleSheet("color: #8b949e;")', 'uart_title.setStyleSheet("color: #57606a;")')
content = content.replace('self.uart_tx_label.setStyleSheet("color: #79c0ff;")', 'self.uart_tx_label.setStyleSheet("color: #0969da;")')

# Update dir card colors
dir_card_old = """        lbl_title.setStyleSheet("color: #e6edf3;")

        lbl_stat = QLabel("SAFE (>5m)")
        lbl_stat.setFont(QFont("Monospace", 8, QFont.Bold))
        lbl_stat.setAlignment(Qt.AlignCenter)
        lbl_stat.setStyleSheet("color: #3fb950;")"""
dir_card_new = """        lbl_title.setStyleSheet("color: #24292f;")

        lbl_stat = QLabel("SAFE (>5m)")
        lbl_stat.setFont(QFont("Monospace", 8, QFont.Bold))
        lbl_stat.setAlignment(Qt.AlignCenter)
        lbl_stat.setStyleSheet("color: #1a7f37;")"""
content = content.replace(dir_card_old, dir_card_new)

# Update state colors for dir cards
update_dir_old = """        if card.current_state != state:
            card.current_state = state
            if state == "BLOCKED":
                card.setStyleSheet("background-color: #2e0f14; border: 1.5px solid #f85149; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #f85149; font-weight: bold;")
            elif state == "WARN":
                card.setStyleSheet("background-color: #2b1d06; border: 1.5px solid #d29922; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #d29922; font-weight: bold;")
            else:
                card.setStyleSheet("background-color: #0d1117; border: 1.5px solid #238636; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #3fb950; font-weight: bold;")"""

update_dir_new = """        if card.current_state != state:
            card.current_state = state
            if state == "BLOCKED":
                card.setStyleSheet("background-color: #ffebe9; border: 1.5px solid #cf222e; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #cf222e; font-weight: bold;")
            elif state == "WARN":
                card.setStyleSheet("background-color: #fff8c5; border: 1.5px solid #9a6700; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #9a6700; font-weight: bold;")
            else:
                card.setStyleSheet("background-color: #dafbe1; border: 1.5px solid #1a7f37; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #1a7f37; font-weight: bold;")"""
content = content.replace(update_dir_old, update_dir_new)

with open("dashboard.py", "w") as f:
    f.write(content)
