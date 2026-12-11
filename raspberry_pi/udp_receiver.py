"""UDP command reception and strict packet validation."""
import json
import math
import socket
import threading

MODES = {"AUTO", "MANUAL", "IDLE"}
MODE_ALIASES = {0: "IDLE", 1: "AUTO", 2: "MANUAL"}
SAFETY = {"SAFE", "WARN", "STOP"}
MAX_PACKET = 512


def validate(raw):
    """Return (msg, None) if valid, else (None, error_code)."""
    if not raw or len(raw) > MAX_PACKET:
        return None, "size"
    try:
        msg = json.loads(raw)
    except (ValueError, UnicodeDecodeError):
        return None, "json"
    if not isinstance(msg, dict):
        return None, "type"
    if type(msg.get("seq")) is not int or msg["seq"] < 0:
        return None, "seq"
    sid = msg.get("sid", 0)
    if type(sid) is not int:
        return None, "sid"
    msg["sid"] = sid
    mode = msg.get("mode")
    if type(mode) is int:
        mode = MODE_ALIASES.get(mode)
    if not isinstance(mode, str) or mode not in MODES:
        return None, "mode"
    msg["mode"] = mode
    safety = msg.get("safety")
    if not isinstance(safety, str) or safety not in SAFETY:
        return None, "safety"
    if type(msg.get("estop")) is not bool:
        return None, "estop"
    for key in ("linear_x", "angular_z"):
        v = msg.get(key)
        if type(v) not in (int, float) or not math.isfinite(v):
            return None, key
        msg[key] = float(v)
    return msg, None


class UdpReceiver(threading.Thread):
    def __init__(self, bind_ip, port, on_command, allowed=None):
        super().__init__(name="udp-rx", daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind_ip, port))
        self.sock.settimeout(0.1)
        self.on_command = on_command
        self.allowed = set(allowed or [])
        self.rejected = 0
        self._halt = threading.Event()   # not "_stop": Thread uses that name internally

    def run(self):
        while not self._halt.is_set():
            try:
                data, addr = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            if self.allowed and addr[0] not in self.allowed:
                self.rejected += 1
                continue
            msg, err = validate(data)
            if err:
                self.rejected += 1
                continue
            self.on_command(msg, addr)

    def stop(self):
        self._halt.set()
        self.sock.close()
