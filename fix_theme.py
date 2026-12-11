import re

with open('dashboard.py', 'r') as f:
    code = f.read()

# Main app
code = code.replace('background-color: #f5f7fa; color: #334155;', 'background-color: #1a1b1e; color: #c9d1d9;')

# Header
code = code.replace('background-color: #ffffff; border: 1px solid #cbd5e1', 'background-color: #21262d; border: 1px solid #30363d')
code = code.replace('color: #059669', 'color: #3fb950')
code = code.replace('color: #2563eb', 'color: #58a6ff')

# Camera Display
code = code.replace('background-color: #e2e8f0; border: 1px solid #cbd5e1', 'background-color: #0d1117; border: 1px solid #30363d')

# Lidar GL View
code = code.replace('pg.mkColor("#e2e8f0")', 'pg.mkColor("#0d1117")')
code = code.replace('grid.setColor((100, 100, 110, 100))', 'grid.setColor((200, 200, 200, 80))')
code = code.replace('color: #64748b', 'color: #8b949e')

# Cards
code = code.replace('background-color: #f0fdf4; border: 1.5px solid #10b981', 'background-color: #0d1117; border: 1.5px solid #238636')
code = code.replace('background-color: #fef2f2; border: 1.5px solid #ef4444', 'background-color: #2e0f14; border: 1.5px solid #f85149')
code = code.replace('background-color: #fffbeb; border: 1.5px solid #f59e0b', 'background-color: #2b1d06; border: 1.5px solid #d29922')
code = code.replace('color: #10b981', 'color: #3fb950')
code = code.replace('color: #ef4444', 'color: #f85149')
code = code.replace('color: #f59e0b', 'color: #d29922')

# Text elements that might need color
code = code.replace('color: #334155', 'color: #c9d1d9')

# Depth worker colors
code = code.replace('np.full((points.shape[0], 4), (0.15, 0.17, 0.20, 1.0)', 'np.full((points.shape[0], 4), (0.7, 0.75, 0.8, 1.0)')
code = code.replace('np.full((gl_pts.shape[0], 4), (0.2, 0.25, 0.3, 1.0)', 'np.full((gl_pts.shape[0], 4), (0.6, 0.65, 0.7, 1.0)')

with open('dashboard.py', 'w') as f:
    f.write(code)

print("Done replacing styles!")
