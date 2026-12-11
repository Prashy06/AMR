"""Local fail-safe state machine. Never depends on the Jetson to stop the robot."""
import threading
import time


class SafetySupervisor:
    def __init__(self, timeout_ms):
        self.timeout = timeout_ms / 1000.0
        self._lock = threading.Lock()
        self.state, self.reason = "DISARMED", "BOOT"
        self.sid, self.last_seq = None, -1
        self.last_rx = 0.0
        self.peer = None
        self.cmd = None
        self.stats = {"accepted": 0, "stale": 0, "timeouts": 0, "estops": 0}

    def accept(self, msg, addr):
        now = time.monotonic()
        with self._lock:
            if msg["sid"] != self.sid:                 # new Jetson session
                self.sid, self.last_seq = msg["sid"], -1
                if self.state == "ARMED":
                    self.state, self.reason, self.cmd = "DISARMED", "NEW_SESSION", None
            if msg["seq"] <= self.last_seq:
                self.stats["stale"] += 1
                return False
            self.last_seq, self.last_rx, self.peer = msg["seq"], now, addr
            self.stats["accepted"] += 1

            if msg["estop"]:
                self._latch("ESTOP_CMD")
                return True
            if self.state == "ESTOP":
                return True                            # ignored until HTTP reset
            if self.state == "DISARMED":
                zero = msg["linear_x"] == 0.0 and msg["angular_z"] == 0.0
                if msg["mode"] != "IDLE" and zero:
                    self.state, self.reason = "ARMED", "OK"
                else:
                    return True                        # motion refused while disarmed
            self.cmd = msg
            return True

    def _latch(self, reason):
        if self.state != "ESTOP":
            self.stats["estops"] += 1
        self.state, self.reason, self.cmd = "ESTOP", reason, None

    def trigger_estop(self, reason="HTTP_ESTOP"):
        with self._lock:
            self._latch(reason)

    def reset_estop(self):
        with self._lock:
            if self.state != "ESTOP":
                return False
            self.state, self.reason, self.cmd = "DISARMED", "ESTOP_CLEARED", None
            return True

    def active_command(self):
        """Called by the control loop every tick. None means: motors off."""
        with self._lock:
            if self.state == "ARMED" and time.monotonic() - self.last_rx > self.timeout:
                self.state, self.reason, self.cmd = "DISARMED", "TIMEOUT", None
                self.stats["timeouts"] += 1
            if self.state != "ARMED" or self.cmd is None or self.cmd["mode"] == "IDLE":
                return None
            return dict(self.cmd)

    def snapshot(self):
        with self._lock:
            age = (time.monotonic() - self.last_rx) if self.last_rx else None
            return {
                "state": self.state, "reason": self.reason,
                "sid": self.sid, "last_seq": self.last_seq,
                "cmd_age_ms": round(age * 1000) if age is not None else None,
                "peer": self.peer,
                "mode": self.cmd["mode"] if self.cmd else None,
                "stats": dict(self.stats),
            }
