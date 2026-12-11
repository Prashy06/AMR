import re

with open("dashboard.py", "r") as f:
    content = f.read()

# Root background
content = re.sub(r'self\.setStyleSheet\("background-color: #[0-9a-fA-F]+; color: #[0-9a-fA-F]+;"\)', 
                 'self.setStyleSheet("background-color: #f5f7fa; color: #334155;")', content)

# Header frame
content = re.sub(r'header\.setStyleSheet\("background-color: #[0-9a-fA-F]+; border: 1px solid #[0-9a-fA-F]+; border-radius: 6px; padding: 6px 14px;"\)', 
                 'header.setStyleSheet("background-color: #ffffff; border: 1px solid #cbd5e1; border-radius: 6px; padding: 6px 14px;")', content)

# Other frames
content = re.sub(r'\.setStyleSheet\("background-color: #[0-9a-fA-F]+; border: 1px solid #[0-9a-fA-F]+; border-radius: 8px;"\)', 
                 '.setStyleSheet("background-color: #ffffff; border: 1px solid #cbd5e1; border-radius: 8px;")', content)
content = re.sub(r'\.setStyleSheet\("background-color: #[0-9a-fA-F]+; border: 1px solid #[0-9a-fA-F]+; border-radius: 6px; padding: 6px;"\)', 
                 '.setStyleSheet("background-color: #f8fafc; border: 1px solid #e2e8f0; border-radius: 6px; padding: 6px;")', content)

# Badges
content = content.replace('color: #10b981;', 'color: #059669;')
content = content.replace('color: #38A169;', 'color: #059669;')
content = content.replace('color: #3b82f6;', 'color: #2563eb;')
content = content.replace('color: #ef4444;', 'color: #dc2626;')
content = content.replace('color: #57606a;', 'color: #64748b;')
content = content.replace('color: #24292f;', 'color: #334155;')

# Titles
content = re.sub(r'color: #[0-9a-fA-F]+;"\)\s*cam_layout\.addWidget\(cam_title\)', 
                 'color: #0f172a;")\n        cam_layout.addWidget(cam_title)', content)

# Cam and Depth display
content = re.sub(r'self\.cam_display\.setStyleSheet\("background-color: #[0-9a-fA-F]+; border-radius: 4px;"\)', 
                 'self.cam_display.setStyleSheet("background-color: #e2e8f0; border: 1px solid #cbd5e1; border-radius: 4px;")', content)
content = re.sub(r'self\.depth_display\.setStyleSheet\("background-color: #[0-9a-fA-F]+; border-radius: 4px; color: #[0-9a-fA-F]+;"\)', 
                 'self.depth_display.setStyleSheet("background-color: #e2e8f0; border: 1px solid #cbd5e1; border-radius: 4px; color: #64748b;")', content)

# GL View
content = re.sub(r'pg\.mkColor\("#[0-9a-fA-F]+"\)', 'pg.mkColor("#e2e8f0")', content)

# Grid
grid_old = """        grid = gl.GLGridItem()
        grid.setSize(x=20, y=20)
        grid.setSpacing(x=1, y=1)
        self.gl_view.addItem(grid)"""
grid_new = """        grid = gl.GLGridItem()
        grid.setSize(x=20, y=20)
        grid.setSpacing(x=1, y=1)
        grid.setColor((100, 100, 110, 150))
        self.gl_view.addItem(grid)"""
if "grid.setColor" not in content:
    content = content.replace(grid_old, grid_new)

# Card colors
card_base = r'card\.setStyleSheet\("background-color: #[0-9a-fA-F]+; border: 1\.5px solid #[0-9a-fA-F]+; border-radius: 6px; padding: 3px;"\)'
content = re.sub(card_base, 'card.setStyleSheet("background-color: #f0fdf4; border: 1.5px solid #10b981; border-radius: 6px; padding: 3px;")', content)

content = re.sub(r'lbl_stat\.setStyleSheet\("color: #[0-9a-fA-F]+;"\)', 'lbl_stat.setStyleSheet("color: #10b981;")', content)

update_dir_old = """        if card.current_state != state:
            card.current_state = state
            if state == "BLOCKED":
                card.setStyleSheet("background-color: #ffebe9; border: 1.5px solid #cf222e; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #cf222e; font-weight: bold;")
            elif state == "WARN":
                card.setStyleSheet("background-color: #fff8c5; border: 1.5px solid #bf8700; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #bf8700; font-weight: bold;")
            else:
                card.setStyleSheet("background-color: #f6f8fa; border: 1.5px solid #238636; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #2da44e; font-weight: bold;")"""
update_dir_new = """        if card.current_state != state:
            card.current_state = state
            if state == "BLOCKED":
                card.setStyleSheet("background-color: #fef2f2; border: 1.5px solid #ef4444; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #ef4444; font-weight: bold;")
            elif state == "WARN":
                card.setStyleSheet("background-color: #fffbeb; border: 1.5px solid #f59e0b; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #f59e0b; font-weight: bold;")
            else:
                card.setStyleSheet("background-color: #f0fdf4; border: 1.5px solid #10b981; border-radius: 6px;")
                card.lbl_stat.setStyleSheet("color: #10b981; font-weight: bold;")"""
if "cf222e" in content:
    content = content.replace(update_dir_old, update_dir_new)

with open("dashboard.py", "w") as f:
    f.write(content)
