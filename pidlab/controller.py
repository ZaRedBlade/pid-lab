"""A PID controller with the two guards that make it behave on real hardware.

Anti-windup by back-calculation and a filtered derivative. Without the first, the integral
term keeps growing while the output is saturated and the loop overshoots badly when it comes
out; without the second, the derivative term amplifies sensor noise into a voltage the motor
cannot follow, which on a real driver sounds like buzzing.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class PID:
    kp: float
    ki: float = 0.0
    kd: float = 0.0
    output_min: float = -12.0
    output_max: float = 12.0
    derivative_filter: float = 0.0  # 0 disables the filter, else a time constant in seconds
    integral: float = field(default=0.0, init=False)
    previous_measurement: float | None = field(default=None, init=False)
    derivative: float = field(default=0.0, init=False)

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_measurement = None
        self.derivative = 0.0

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        """One control step. Returns the output, already clamped to the limits."""
        if dt <= 0:
            raise ValueError("dt must be positive")

        error = setpoint - measurement

        # derivative on the measurement, not on the error: a setpoint step would otherwise
        # produce an infinite derivative spike and a voltage pulse the motor cannot use
        raw_derivative = 0.0
        if self.previous_measurement is not None:
            raw_derivative = -(measurement - self.previous_measurement) / dt
        if self.derivative_filter > 0:
            alpha = dt / (self.derivative_filter + dt)
            self.derivative += alpha * (raw_derivative - self.derivative)
        else:
            self.derivative = raw_derivative
        self.previous_measurement = measurement

        unclamped = self.kp * error + self.ki * self.integral + self.kd * self.derivative
        output = min(self.output_max, max(self.output_min, unclamped))

        # Conditional integration (clamping), not back-calculation: while the output is
        # saturated, the integral stops growing if the error would push it further into the
        # same wall. Back-calculation is the textbook alternative, but with a large Ki it
        # drags the integral hard in the other direction and the loop brakes on its own way
        # out of saturation, which reads as a slow response and is confusing to tune.
        saturated_high = unclamped > self.output_max
        saturated_low = unclamped < self.output_min
        if not ((saturated_high and error > 0) or (saturated_low and error < 0)):
            self.integral += error * dt

        return output
