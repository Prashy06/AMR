"""Differential-drive mixing and L298N output (ENA/ENB = PWM, INx = direction)."""
import math
from gpiozero import DigitalOutputDevice, PWMOutputDevice


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


class _Side:
    def __init__(self, en, in_a, in_b, freq, invert):
        self.en = PWMOutputDevice(en, frequency=freq, initial_value=0.0)
        self.a = DigitalOutputDevice(in_a, initial_value=False)
        self.b = DigitalOutputDevice(in_b, initial_value=False)
        self.invert = invert
        self._last = None

    def apply(self, duty):
        if self.invert:
            duty = -duty
        duty = round(_clamp(duty, -1.0, 1.0), 3)
        if duty == self._last:
            return                      # avoid re-writing PWM every tick (jitter)
        self._last = duty
        if duty > 0:
            self.b.off(); self.a.on()
        elif duty < 0:
            self.a.off(); self.b.on()
        else:
            self.a.off(); self.b.off()
        self.en.value = abs(duty)

    def stop(self):
        self.en.value = 0.0
        self.a.off(); self.b.off()
        self._last = 0.0

    def close(self):
        self.stop()
        for dev in (self.en, self.a, self.b):
            dev.close()


class MotorController:
    def __init__(self, cfg):
        self.cfg = cfg                  # read live, so /api/config tuning applies at once
        p, f = cfg["pins"], cfg["pwm"]
        self.left = _Side(p["ena"], p["in1"], p["in2"], f["frequency_hz"], f["invert_left"])
        self.right = _Side(p["enb"], p["in3"], p["in4"], f["frequency_hz"], f["invert_right"])
        self.duty_left = self.duty_right = 0.0

    def mix(self, linear_x, angular_z, safety):
        """Return normalized (left, right) in [-1, 1]."""
        k = self.cfg["kinematics"]
        v = _clamp(linear_x / k["max_linear_mps"], -1.0, 1.0)
        w = _clamp(angular_z / k["max_angular_rps"], -1.0, 1.0)
        left, right = v - w, v + w      # +angular_z = CCW = right side faster
        m = max(1.0, abs(left), abs(right))
        scale = {"SAFE": 1.0, "WARN": self.cfg["safety"]["warn_scale"]}.get(safety, 0.0)
        return left / m * scale, right / m * scale

    def _to_duty(self, x):
        f = self.cfg["pwm"]
        if abs(x) < f["deadband"]:
            return 0.0
        return math.copysign(f["min_duty"] + (f["max_duty"] - f["min_duty"]) * abs(x), x)

    @staticmethod
    def _ramp(cur, target, step):
        return target if abs(target - cur) <= step else cur + math.copysign(step, target - cur)

    def drive(self, left, right):
        step = self.cfg["safety"]["max_duty_step"]
        self.duty_left = self._ramp(self.duty_left, self._to_duty(left), step)
        self.duty_right = self._ramp(self.duty_right, self._to_duty(right), step)
        self.left.apply(self.duty_left)
        self.right.apply(self.duty_right)

    def hard_stop(self):
        """Immediate, un-ramped stop for STOP / e-stop / timeout."""
        self.duty_left = self.duty_right = 0.0
        self.left.stop()
        self.right.stop()

    def close(self):
        self.left.close()
        self.right.close()
