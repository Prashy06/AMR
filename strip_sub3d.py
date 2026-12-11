import re
with open("dashboard.py", "r") as f:
    lines = f.readlines()
with open("dashboard.py", "w") as f:
    for line in lines:
        if "self.sub3d_widget" not in line and "Sub3DMapWidget" not in line:
            f.write(line)
