import re

with open("dashboard.py", "r") as f:
    content = f.read()

# Fix unpack
unpack_old = """        # 2b. Update Depth Anything V3 point cloud
        _, _, _, points, colors = self.depth_worker.get_latest()"""
unpack_new = """        # 2b. Update Depth Anything V3 point cloud
        _, _, _, points = self.depth_worker.get_latest()"""
content = content.replace(unpack_old, unpack_new)

# Fix scatter color to be dark grey instead of white (default)
scatter_update_old = """        if points.shape[0] > 0:
            self.scatter.setData(pos=points, size=2.0)"""
scatter_update_new = """        if points.shape[0] > 0:
            # Set colors to dark grey for light theme
            colors = np.full((points.shape[0], 4), (0.15, 0.17, 0.20, 1.0), dtype=np.float32)
            self.scatter.setData(pos=points, color=colors, size=2.5)"""
content = content.replace(scatter_update_old, scatter_update_new)

with open("dashboard.py", "w") as f:
    f.write(content)

