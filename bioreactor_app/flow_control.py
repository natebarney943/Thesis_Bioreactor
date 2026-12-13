"""Signed flow in uL/min, speed magnitude in RPM, monotonic time in seconds."""
import math

CALIBRATION_SECONDS = 10.0
EMA_TAU = 5.0
STALE = 1.0
INTERVAL = 1.0
DEADBAND = 0.03
FLOW_SLEW = 1.0  # (uL/min)/s
KP, KI = 0.03, 0.003
MAX_TRIM = 0.25


class Controller:
    def __init__(self, target, rpm, now, maximum):
        self.maximum = maximum
        self.manual = rpm
        self.gain = None
        self.integral = 0.0
        self.last = self.ema = self.start = None
        self.enabled_at = now
        self.set_target(target)
        self.status = "Calibrating at manual RPM"

    def set_target(self, target):
        if not math.isfinite(target) or abs(target) <= 1:
            raise ValueError("Target must be outside the sensor exclusion band.")
        if self.gain and abs(target) / self.gain > self.maximum:
            raise ValueError("Target exceeds calibrated pump range.")
        self.target = target
        self.integral = 0.0

    def reset_samples(self):
        self.last = self.ema = self.start = None
        self.status = "ALARM — feedback unavailable. Holding RPM."

    def sample(self, t, flow):
        if t < self.enabled_at:
            return
        if flow is None or not math.isfinite(flow) or abs(flow) <= 1:
            self.reset_samples()
            return
        if flow * self.target < 0:
            self.reset_samples()
            self.status = "ALARM — check flow direction. Holding RPM."
            return
        if self.last is None or t - self.last > STALE:
            self.start = self.next_update = t
            self.ema = flow
            self.total = 0.0
            self.count = 0
        elif t <= self.last:
            return
        else:
            alpha = -math.expm1(-(t - self.last) / EMA_TAU)
            self.ema += alpha * (flow - self.ema)
        self.last = t
        if self.gain is None:
            self.total += abs(flow)
            self.count += 1
            elapsed = t - self.start
            self.status = f"Calibrating {elapsed:.1f}/{CALIBRATION_SECONDS:g} s"
            if elapsed >= CALIBRATION_SECONDS:
                self.gain = self.total / self.count / self.manual
                self.ema = math.copysign(self.total / self.count, self.target)
                self.set_target(self.target)

    def update(self, now, rpm):
        if self.last is None:
            return
        if now - self.last > STALE:
            self.reset_samples()
            return
        if self.gain is None or now < self.next_update:
            return
        self.next_update = now + INTERVAL
        target = abs(self.target)
        error = target - abs(self.ema)
        self.status = (f"Target {self.target:g} | EMA {self.ema:.2f} uL/min | "
                       f"Calibration {self.gain:.3f} uL/min/RPM")
        if abs(error) <= DEADBAND * target:
            return
        base = target / self.gain
        limit = MAX_TRIM * base
        step = FLOW_SLEW * INTERVAL / self.gain
        def clamp(value, bound):
            return max(-bound, min(bound, value))
        candidate = clamp(self.integral + KI * error * INTERVAL, limit)
        def command(i):
            desired = min(self.maximum, base + clamp(KP * error + i, limit))
            return rpm + clamp(desired - rpm, step)
        # Freeze integration when a limit blocks motion in the error direction.
        if (base + KP * error + candidate - command(candidate)) * error <= 0:
            self.integral = candidate
        return command(self.integral)
