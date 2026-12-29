"""A small DC motor, written as the two equations that actually govern it.

    L di/dt = V - R i - Ke w
    J dw/dt = Kt i - b w

That is a first-order electrical loop coupled to a first-order mechanical one, which is what
makes a motor a second-order system and why its step response overshoots when you tune it
like a first-order one. No friction nonlinearity, no cogging, no dead zone, no current limit:
those are named in the README as the simplifications they are.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Motor:
    resistance: float = 1.2        # R, ohms
    inductance: float = 0.0025     # L, henries
    back_emf: float = 0.0234       # Ke, V per rad/s
    torque_constant: float = 0.0234  # Kt, N m per A
    inertia: float = 2e-5          # J, kg m^2
    damping: float = 1e-6          # b, N m per rad/s

    def derivatives(self, state: tuple[float, float], voltage: float) -> tuple[float, float]:
        current, speed = state
        di = (voltage - self.resistance * current - self.back_emf * speed) / self.inductance
        dw = (self.torque_constant * current - self.damping * speed) / self.inertia
        return di, dw

    def steady_state_speed(self, voltage: float) -> float:
        """No-load speed for a constant voltage, which is the number to check a sim against."""
        # at steady state: i = (V - Ke w) / R and Kt i = b w
        return (self.torque_constant * voltage) / (self.back_emf * self.torque_constant
                                                   + self.resistance * self.damping)

    def step(self, state: tuple[float, float], voltage: float, dt: float) -> tuple[float, float]:
        """One classical Runge-Kutta 4 step.

        RK4 rather than forward Euler on purpose: with L this small the electrical time
        constant is around 2 ms, and Euler at a 5 ms step is unstable, which would look like a
        controller problem when it is really an integrator problem.
        """
        i, w = state
        k1i, k1w = self.derivatives((i, w), voltage)
        k2i, k2w = self.derivatives((i + 0.5 * dt * k1i, w + 0.5 * dt * k1w), voltage)
        k3i, k3w = self.derivatives((i + 0.5 * dt * k2i, w + 0.5 * dt * k2w), voltage)
        k4i, k4w = self.derivatives((i + dt * k3i, w + dt * k3w), voltage)
        return (i + dt * (k1i + 2 * k2i + 2 * k3i + k4i) / 6.0,
                w + dt * (k1w + 2 * k2w + 2 * k3w + k4w) / 6.0)
