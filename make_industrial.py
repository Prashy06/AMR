import re

with open("dashboard.py", "r") as f:
    content = f.read()

# 1. Update overall theme of dashboard
content = content.replace('self.setStyleSheet("background-color: #0b0e14; color: #d0d7de;")', 'self.setStyleSheet("background-color: #f6f8fa; color: #24292f;")')

# Frames
content = content.replace('background-color: #161b22; border: 1px solid #30363d;', 'background-color: #ffffff; border: 1px solid #d0d7de;')
content = content.replace('background-color: #11141c; border: 1px solid #283040;', 'background-color: #ffffff; border: 1px solid #d0d7de;')
content = content.replace('background-color: #0d1117;', 'background-color: #f6f8fa;')
content = content.replace('border: 1px solid #21262d;', 'border: 1px solid #d0d7de;')

# Labels
content = content.replace('color: #c9d1d9;', 'color: #24292f;')
content = content.replace('color: #8b949e;', 'color: #57606a;')
content = content.replace('color: #e6edf3;', 'color: #24292f;')

# Safety cards styling
content = content.replace('card.setStyleSheet("background-color: #0d1117; border: 1.5px solid #238636; border-radius: 6px; padding: 3px;")', 'card.setStyleSheet("background-color: #f6f8fa; border: 1.5px solid #2da44e; border-radius: 6px; padding: 3px;")')
content = content.replace('card.setStyleSheet("background-color: #2e0f14; border: 1.5px solid #f85149; border-radius: 6px;")', 'card.setStyleSheet("background-color: #ffebe9; border: 1.5px solid #cf222e; border-radius: 6px;")')
content = content.replace('card.lbl_stat.setStyleSheet("color: #f85149; font-weight: bold;")', 'card.lbl_stat.setStyleSheet("color: #cf222e; font-weight: bold;")')
content = content.replace('card.setStyleSheet("background-color: #2b1d06; border: 1.5px solid #d29922; border-radius: 6px;")', 'card.setStyleSheet("background-color: #fff8c5; border: 1.5px solid #bf8700; border-radius: 6px;")')
content = content.replace('card.lbl_stat.setStyleSheet("color: #d29922; font-weight: bold;")', 'card.lbl_stat.setStyleSheet("color: #bf8700; font-weight: bold;")')
content = content.replace('card.setStyleSheet("background-color: #0d1117; border: 1.5px solid #238636; border-radius: 6px;")', 'card.setStyleSheet("background-color: #f6f8fa; border: 1.5px solid #2da44e; border-radius: 6px;")')
content = content.replace('card.lbl_stat.setStyleSheet("color: #3fb950; font-weight: bold;")', 'card.lbl_stat.setStyleSheet("color: #2da44e; font-weight: bold;")')
content = content.replace('color: #58a6ff;', 'color: #0969da;')

with open("dashboard.py", "w") as f:
    f.write(content)
