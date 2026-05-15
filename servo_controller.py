"""
Pan-Tilt HAT Servo Controller
Controls the Pimoroni Pan-Tilt HAT (PIC16F1503-based, I2C address 0x15).
Provides a clean API for moving pan (horizontal) and tilt (vertical) servos.
"""

import time

try:
    import pantilthat
except ImportError:
    pantilthat = None
    print("WARNING: pantilthat library not found. Running in simulation mode.")


class PanTiltController:
    """High-level controller for the Pimoroni Pan-Tilt HAT."""

    # Servo angle limits (degrees)
    PAN_MIN = -90
    PAN_MAX = 90
    TILT_MIN = -90
    TILT_MAX = 90

    def __init__(self):
        self._pan = 0
        self._tilt = 0
        self._simulation = pantilthat is None

        if not self._simulation:
            # Enable the servos
            pantilthat.servo_enable(1, True)
            pantilthat.servo_enable(2, True)
            # Go to center position
            self.center()
        else:
            print("[SIM] Pan-Tilt controller initialized (simulation mode)")

    @property
    def pan(self) -> int:
        """Current pan angle."""
        return self._pan

    @property
    def tilt(self) -> int:
        """Current tilt angle."""
        return self._tilt

    def _clamp(self, value: int, min_val: int, max_val: int) -> int:
        return max(min_val, min(max_val, value))

    def set_pan(self, angle: int) -> int:
        """Set the pan (horizontal) servo angle. Range: -90 to 90."""
        angle = self._clamp(angle, self.PAN_MIN, self.PAN_MAX)
        self._pan = angle
        if not self._simulation:
            pantilthat.pan(-angle)
        else:
            print(f"[SIM] Pan -> {angle}°")
        return angle

    def set_tilt(self, angle: int) -> int:
        """Set the tilt (vertical) servo angle. Range: -90 to 90."""
        angle = self._clamp(angle, self.TILT_MIN, self.TILT_MAX)
        self._tilt = angle
        if not self._simulation:
            pantilthat.tilt(-angle)
        else:
            print(f"[SIM] Tilt -> {angle}°")
        return angle

    def set_position(self, pan: int, tilt: int) -> tuple[int, int]:
        """Set both pan and tilt angles at once."""
        p = self.set_pan(pan)
        t = self.set_tilt(tilt)
        return p, t

    def center(self) -> tuple[int, int]:
        """Move both servos to center position (0, 0)."""
        return self.set_position(0, 0)

    def pan_left(self, step: int = 10) -> int:
        """Pan left by the given step (degrees)."""
        return self.set_pan(self._pan - step)

    def pan_right(self, step: int = 10) -> int:
        """Pan right by the given step (degrees)."""
        return self.set_pan(self._pan + step)

    def tilt_up(self, step: int = 10) -> int:
        """Tilt up by the given step (degrees)."""
        return self.set_tilt(self._tilt + step)

    def tilt_down(self, step: int = 10) -> int:
        """Tilt down by the given step (degrees)."""
        return self.set_tilt(self._tilt - step)

    def sweep(self, axis: str = "pan", speed: float = 0.02):
        """
        Perform a full sweep on the given axis.
        axis: 'pan' or 'tilt'
        speed: delay in seconds between each degree step
        """
        setter = self.set_pan if axis == "pan" else self.set_tilt
        min_val = self.PAN_MIN if axis == "pan" else self.TILT_MIN
        max_val = self.PAN_MAX if axis == "pan" else self.TILT_MAX

        # Sweep from min to max
        for angle in range(min_val, max_val + 1):
            setter(angle)
            time.sleep(speed)
        # Sweep back to min
        for angle in range(max_val, min_val - 1, -1):
            setter(angle)
            time.sleep(speed)
        # Return to center
        setter(0)

    def smooth_move(self, target_pan: int, target_tilt: int,
                    duration: float = 1.0, steps: int = 50):
        """
        Smoothly move from current position to target over the given duration.
        """
        start_pan = self._pan
        start_tilt = self._tilt
        delay = duration / steps

        for i in range(1, steps + 1):
            ratio = i / steps
            p = int(start_pan + (target_pan - start_pan) * ratio)
            t = int(start_tilt + (target_tilt - start_tilt) * ratio)
            self.set_position(p, t)
            time.sleep(delay)

    def disable(self):
        """Disable both servos (stops sending PWM signals)."""
        if not self._simulation:
            pantilthat.servo_enable(1, False)
            pantilthat.servo_enable(2, False)
        else:
            print("[SIM] Servos disabled")

    def enable(self):
        """Enable both servos."""
        if not self._simulation:
            pantilthat.servo_enable(1, True)
            pantilthat.servo_enable(2, True)
        else:
            print("[SIM] Servos enabled")

    def __repr__(self):
        mode = "SIM" if self._simulation else "HW"
        return f"PanTiltController({mode}, pan={self._pan}°, tilt={self._tilt}°)"
