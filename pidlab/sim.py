"""Closed-loop simulation and the numbers a control engineer reads off a step response."""

from __future__ import annotations

from dataclasses import dataclass

from .controller import PID
from .plant import Motor


@dataclass
class Run:
    dt: float
    times: list[float]
    speeds: list[float]
    voltages: list[float]
    setpoint: float


def simulate(
    motor: Motor,
    pid: PID,
    setpoint: float,
    duration: float = 0.5,
    dt: float = 0.0005,
    initial_speed: float = 0.0,
) -> Run:
    """Step the setpoint and integrate the loop."""
    if dt <= 0 or duration <= 0:
        raise ValueError("dt and duration must be positive")
    pid.reset()
    state = (0.0, initial_speed)
    times: list[float] = []
    speeds: list[float] = []
    voltages: list[float] = []
    steps = int(round(duration / dt))
    for k in range(steps + 1):
        t = k * dt
        voltage = pid.update(setpoint, state[1], dt) if k else 0.0
        times.append(t)
        speeds.append(state[1])
        voltages.append(voltage)
        if k:
            state = motor.step(state, voltage, dt)
    return Run(dt, times, speeds, voltages, setpoint)


@dataclass
class Metrics:
    rise_time: float | None
    overshoot_pct: float
    settling_time: float | None
    steady_state_error: float
    peak_speed: float
    peak_voltage: float
    ise: float

    def as_dict(self) -> dict[str, float | None]:
        return {
            "rise_time_s": self.rise_time,
            "overshoot_pct": round(self.overshoot_pct, 2),
            "settling_time_s": self.settling_time,
            "steady_state_error": round(self.steady_state_error, 3),
            "peak_speed": round(self.peak_speed, 2),
            "peak_voltage": round(self.peak_voltage, 3),
            "ise": round(self.ise, 2),
        }


def metrics(run: Run, band: float = 0.02) -> Metrics:
    """Rise time, overshoot, settling time and steady-state error for a step response.

    Rise time is 10% to 90% of the setpoint, overshoot is measured against the setpoint,
    settling time is the last moment the response leaves the +/- band around it, and the
    steady-state error is the mean of the final tenth of the run.
    """
    sp = run.setpoint
    target = abs(sp)
    speeds = run.speeds

    def first_cross(level: float) -> float | None:
        for t, s in zip(run.times, speeds):
            if abs(s) >= level:
                return t
        return None

    t10 = first_cross(0.1 * target)
    t90 = first_cross(0.9 * target)
    rise = None if t10 is None or t90 is None else round(t90 - t10, 4)

    peak = max(speeds, key=abs)
    overshoot = 0.0
    if target:
        overshoot = max(0.0, (abs(peak) - target) / target * 100.0)

    settle = None
    for t, s in reversed(list(zip(run.times, speeds))):
        if abs(abs(s) - target) > band * target:
            settle = round(t, 4) if t < run.times[-1] else None
            break

    tail = speeds[-max(1, len(speeds) // 10):]
    sse = abs(sp - sum(tail) / len(tail))

    ise = sum((sp - s) ** 2 * run.dt for s in speeds)
    return Metrics(rise, overshoot, settle, sse, peak, max(abs(v) for v in run.voltages), ise)
