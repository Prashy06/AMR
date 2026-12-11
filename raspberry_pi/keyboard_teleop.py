#!/usr/bin/env python3
"""Drive motors directly. Stop the service first: sudo systemctl stop amr-motor"""
import json, os, select, sys, termios, time, tty
from motor_controller import MotorController

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "motor_config.json")) as f:
    mc = MotorController(json.load(f))

KEYS = {"w": (1, 0), "s": (-1, 0), "a": (0, 1), "d": (0, -1)}
SPEED, HOLD_S = 0.4, 0.6
fd = sys.stdin.fileno()
old = termios.tcgetattr(fd)
tty.setcbreak(fd)
print("Hold w/a/s/d to move, space = stop, q = quit. Wheels OFF the ground.")
target, last = (0.0, 0.0), 0.0
try:
    while True:
        if select.select([sys.stdin], [], [], 0.02)[0]:
            k = sys.stdin.read(1).lower()
            if k == "q":
                break
            if k in KEYS:
                v, w = KEYS[k]
                target, last = ((v - w) * SPEED, (v + w) * SPEED), time.monotonic()
            elif k == " ":
                target = (0.0, 0.0)
        if time.monotonic() - last > HOLD_S:
            target = (0.0, 0.0)
        mc.drive(*target)
finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, old)
    mc.hard_stop()
    mc.close()
