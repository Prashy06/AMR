import re

with open("dashboard.py", "r") as f:
    content = f.read()

# Restore imports
content = content.replace("from PyQt5.QtWidgets import (", "from PyQt5.QtWidgets import (\n    QTabWidget,")
content = "from sub3d_map_widget import Sub3DMapWidget\n" + content

# Replace map_frame with tabs
map_frame_old = """        # Right: Depth Anything V3 -- Depth Map + Live 3D Point Cloud
        map_frame = QFrame()
        map_frame.setStyleSheet("background-color: #11141c; border: 1px solid #283040; border-radius: 8px;")
        depth_layout = QVBoxLayout(map_frame)
        depth_layout.setContentsMargins(8, 8, 8, 8)

        map_title = QLabel("DEPTH ANYTHING V3 (COLORIZED DEPTH + LIVE 3D POINT CLOUD)")
        map_title.setFont(QFont("Monospace", 9, QFont.Bold))
        map_title.setStyleSheet("color: #58a6ff;")
        depth_layout.addWidget(map_title)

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
        self.gl_view.setBackgroundColor(pg.mkColor("#eef2f7"))
        grid = gl.GLGridItem()
        grid.setSize(x=20, y=20)
        grid.setSpacing(x=1, y=1)
        # Add a dark grid for light background
        grid.setColor((100, 100, 110, 100))
        self.gl_view.addItem(grid)
        self.scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=2.0, pxMode=True)
        self.gl_view.addItem(self.scatter)
        self.lidar_scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=4.0, color=(1.0, 0.0, 0.0, 1.0), pxMode=True)
        self.gl_view.addItem(self.lidar_scatter)
        cloud_sub_layout.addWidget(self.gl_view)
        self.cloud_stats_label = QLabel("points: 0")
        self.cloud_stats_label.setFont(QFont("Monospace", 8))
        self.cloud_stats_label.setStyleSheet("color: #8b949e;")
        cloud_sub_layout.addWidget(self.cloud_stats_label)
        depth_split.addWidget(cloud_sub_frame, 50)

        depth_layout.addLayout(depth_split)
        self._cloud_autofit_done = False

        main_split.addWidget(map_frame, 56)"""


map_frame_new = """        # Right Panel: Tabs for LiDAR Mapping and Depth Anything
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

        # Tab 1: LiDAR Mapping (Sub3DMapWidget)
        lidar_tab = QWidget()
        lidar_layout = QVBoxLayout(lidar_tab)
        lidar_layout.setContentsMargins(0, 8, 0, 0)
        self.sub3d_widget = Sub3DMapWidget()
        self.sub3d_widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        lidar_layout.addWidget(self.sub3d_widget)
        self.right_tabs.addTab(lidar_tab, "LIDAR MAPPING")

        # Tab 2: Depth Anything
        depth_tab = QWidget()
        depth_layout = QVBoxLayout(depth_tab)
        depth_layout.setContentsMargins(0, 8, 0, 0)

        map_title = QLabel("DEPTH ANYTHING V3 (COLORIZED DEPTH + LIVE 3D POINT CLOUD)")
        map_title.setFont(QFont("Monospace", 9, QFont.Bold))
        map_title.setStyleSheet("color: #58a6ff;")
        depth_layout.addWidget(map_title)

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
        self.gl_view.setBackgroundColor(pg.mkColor("#eef2f7"))
        grid = gl.GLGridItem()
        grid.setSize(x=20, y=20)
        grid.setSpacing(x=1, y=1)
        grid.setColor((100, 100, 110, 100))
        self.gl_view.addItem(grid)
        self.scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=2.0, pxMode=True)
        self.gl_view.addItem(self.scatter)
        self.lidar_scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=4.0, color=(1.0, 0.0, 0.0, 1.0), pxMode=True)
        self.gl_view.addItem(self.lidar_scatter)
        cloud_sub_layout.addWidget(self.gl_view)
        self.cloud_stats_label = QLabel("points: 0")
        self.cloud_stats_label.setFont(QFont("Monospace", 8))
        self.cloud_stats_label.setStyleSheet("color: #8b949e;")
        cloud_sub_layout.addWidget(self.cloud_stats_label)
        depth_split.addWidget(cloud_sub_frame, 50)

        depth_layout.addLayout(depth_split)
        self._cloud_autofit_done = False
        
        self.right_tabs.addTab(depth_tab, "DEPTH ANYTHING V3")
        main_split.addWidget(tabs_frame, 56)"""

content = content.replace(map_frame_old, map_frame_new)

# Re-enable Sub3DMapWidget update in tick_gui
tick_gui_old = """        # 2. Update Fusion Map (Safety)
        fusion_data = self.lidar_worker.get_latest_fusion()"""
        
tick_gui_new = """        # 2. Update Fusion Map (Safety & Sub3D)
        fusion_data = self.lidar_worker.get_latest_fusion()
        self.sub3d_widget.update_map(fusion_data, None)"""

content = content.replace(tick_gui_old, tick_gui_new)

with open("dashboard.py", "w") as f:
    f.write(content)

