#!/usr/bin/env python3
"""Jetson -> Raspberry Pi motion bridge.

UDP commands (20 Hz, doubles as heartbeat), UDP telemetry (10 Hz), and
low-rate HTTP calls to the Flask layer on the Pi. Replaces opencr_bridge.py.
Standard library only.
"""
import json
import os
import random
import socket
import threading
import time
import urllib.request

_DEFAULTS = {
    "pi_ip": "192.168.1.101", "cmd_port": 5005, "telemetry_port": 5006,
    "http_port": 8080, "cmd_hz": 20, "cmd_hold_ms": 300, "telemetry_timeout_ms": 500,
}


class UdpBridge:
    def __init__(self, config_path=None):
        path = config_path or os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "amr_config.json")
        cfg = dict(_DEFAULTS)
        try:
            with open(path) as f:
                cfg.update(json.load(f).get("udp", {}))
        except FileNotFoundError:
            pass
        self.cfg = cfg
        self.pi_cmd = (cfg["pi_ip"], cfg["cmd_port"])
        self.http_base = f"http://{cfg['pi_ip']}:{cfg['http_port']}"
        self.sid = random.randint(1, 2**31 - 1)
        self.seq = 0

        self._lock = threading.Lock()
        self._mode, self._lin, self._ang, self._safety = "AUTO", 0.0, 0.0, "SAFE"
        self._cmd_t = 0.0
        self._estop = False
        self.telemetry, self._tel_t = None, 0.0
        self._halt = threading.Event()

        self._tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Fails if another bridge already runs on this Jetson: intended (single owner).
        self._rx.bind(("0.0.0.0", cfg["telemetry_port"]))
        self._rx.settimeout(0.2)
        self._threads = [
            threading.Thread(target=self._send_loop, name="udp-tx", daemon=True),
            threading.Thread(target=self._recv_loop, name="udp-rx", daemon=True),
        ]

    # ---------- public API (what dashboard / nav code calls) ----------
    def start(self):
        for t in self._threads:
            t.start()
        return self

    def set_velocity(self, linear_x, angular_z, safety="SAFE", mode="AUTO"):
        """Call whenever navigation/teleop produces a command."""
        with self._lock:
            self._lin, self._ang = float(linear_x), float(angular_z)
            self._safety, self._mode = safety, mode
            self._cmd_t = time.monotonic()

    def set_safety(self, safety):
        """Update SAFE/WARN/STOP without refreshing the command timestamp."""
        with self._lock:
            self._safety = safety

    def stop(self):
        with self._lock:
            safety, mode = self._safety, self._mode
        self.set_velocity(0.0, 0.0, safety, mode)

    def estop(self):
        """Latch e-stop via UDP and, independently, via HTTP (non-blocking)."""
        with self._lock:
            self._estop = True
        threading.Thread(target=self._http, args=("POST", "/api/estop"), daemon=True).start()

    def reset_estop(self):
        """Blocking (~0.2-0.7 s): call from a worker thread, not the GUI thread."""
        with self._lock:
            self._estop = False
            self._lin = self._ang = 0.0
        time.sleep(0.15)  # let in-flight estop:true packets drain before resetting
        return self._http("POST", "/api/estop/reset")

    def pi_state(self):
        with self._lock:
            age = time.monotonic() - self._tel_t
            if self.telemetry is None or age > self.cfg["telemetry_timeout_ms"] / 1000.0:
                return "NO_LINK"
            return self.telemetry.get("status", "UNKNOWN")

    def status(self):
        """Full status from Flask (blocking HTTP, low rate only)."""
        return self._http("GET", "/api/status")

    def close(self):
        self.stop()
        time.sleep(0.1)  # let at least one zero-velocity packet out
        self._halt.set()
        for t in self._threads:
            t.join(timeout=1.0)
        self._tx.close()
        self._rx.close()

    # ---------- internals ----------
    def _send_loop(self):
        period = 1.0 / self.cfg["cmd_hz"]
        hold = self.cfg["cmd_hold_ms"] / 1000.0
        while not self._halt.is_set():
            t0 = time.monotonic()
            armed = self.pi_state() == "ARMED"
            with self._lock:
                fresh = (t0 - self._cmd_t) < hold
                lin, ang = (self._lin, self._ang) if (fresh and armed) else (0.0, 0.0)
                self.seq += 1
                pkt = {
                    "sid": self.sid, "seq": self.seq, "mode": self._mode,
                    "linear_x": round(lin, 3), "angular_z": round(ang, 3),
                    "safety": self._safety, "estop": self._estop,
                }
            try:
                self._tx.sendto(json.dumps(pkt).encode(), self.pi_cmd)
            except OSError:
                pass  # Wi-Fi down: the Pi watchdog stops the motors on its own
            self._halt.wait(max(0.0, period - (time.monotonic() - t0)))

    def _recv_loop(self):
        while not self._halt.is_set():
            try:
                data, addr = self._rx.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            if addr[0] != self.cfg["pi_ip"]:
                continue
            try:
                tel = json.loads(data)
            except ValueError:
                continue
            if isinstance(tel, dict):
                with self._lock:
                    self.telemetry, self._tel_t = tel, time.monotonic()

    def _http(self, method, path, timeout=0.5):
        req = urllib.request.Request(
            self.http_base + path, method=method,
            data=b"" if method == "POST" else None)
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return json.loads(r.read() or b"{}")
        except (OSError, ValueError):
            return None


if __name__ == "__main__":
    # Smoke test. Robot wheels OFF THE GROUND.
    import sys
    b = UdpBridge().start()
    print(f"sid={b.sid} -> {b.pi_cmd}")
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and b.pi_state() != "ARMED":
            time.sleep(0.1)  # bridge sends zero until the Pi arms
        print("Pi state:", b.pi_state())
        if b.pi_state() != "ARMED":
            sys.exit("Pi did not arm: check IPs, UDP 5005/5006 firewall, Pi service.")
        for label, lin, ang in [("forward", 0.15, 0.0), ("rotate left", 0.0, 0.8),
                                ("stop", 0.0, 0.0)]:
            print(label)
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                b.set_velocity(lin, ang, "SAFE", "AUTO")
                time.sleep(0.05)
            print("  telemetry:", b.telemetry)
    finally:
        b.close()
