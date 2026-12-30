"""Fit a motor to a measured step response, instead of trusting the defaults.

The measured file is a CSV of `time_s,speed_rad_s,voltage_v,setpoint_rad_s`, which is what
`pidlab --csv` writes and what a bench log looks like after a little tidying. The recorded
voltage is replayed through a candidate motor and the speed that comes out is compared with the
speed that was measured; the fit moves the constants until the two agree.

Two honest limits, both of which the CLI prints rather than hides:

- **Not every constant is identifiable from a speed log, and this is the honest core of it.**
  With Kt equal to Ke and only speed measured, the torque gain is Kt/R and the acceleration is
  Kt*V/(J*R), so what the data pins down is Ke and the *product* J*R. R and J trade against
  each other and the fit cannot separate them; it will happily land on the right J*R with both
  individual numbers wrong. Pass a known inertia (`--fix-inertia`, from a spin-down test or a
  datasheet) and R becomes identifiable too. L is worse: its time constant is a couple of
  milliseconds, so at any realistic sample rate the current transient is over before the first
  sample and it is held at its default.
- **A good residual is not proof.** A different motor with a similar time constant and a
  similar no-load speed can fit a short trace nearly as well. The tool reports the residual and
  the CLI says when the fit is not good enough to believe.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, replace

from .plant import Motor


@dataclass
class Trace:
    times: list[float]
    speeds: list[float]
    voltages: list[float]

    def __len__(self) -> int:
        return len(self.times)

    @property
    def dt(self) -> float:
        if len(self.times) < 2:
            raise ValueError("a trace needs at least two samples")
        deltas = [b - a for a, b in zip(self.times, self.times[1:]) if b > a]
        if not deltas:
            raise ValueError("the time column does not advance")
        return sum(deltas) / len(deltas)


def load_trace(path: str) -> Trace:
    """Read a run: time, speed, voltage, and an ignored setpoint column if it is there."""
    times: list[float] = []
    speeds: list[float] = []
    voltages: list[float] = []
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith("#") or line[0].isalpha():
                continue  # the header row, and comments
            parts = [p for p in line.replace(";", ",").split(",") if p.strip()]
            if len(parts) < 3:
                raise ValueError(f"expected at least time,speed,voltage but got {line!r}")
            times.append(float(parts[0]))
            speeds.append(float(parts[1]))
            voltages.append(float(parts[2]))
    if len(times) < 10:
        raise ValueError("a trace needs at least 10 samples to fit anything")
    return Trace(times, speeds, voltages)


def simulate_trace(motor: Motor, trace: Trace) -> list[float]:
    """Replay the recorded voltage through the model and return the speeds it produces.

    The recorded voltage is used directly rather than a controller, so the fit is about the
    motor and not about the controller that happened to drive it.
    """
    dt = trace.dt
    state = (0.0, trace.speeds[0])
    out = [state[1]]
    # row k holds the state at t_k and the voltage applied at t_k, so the voltage at row k is
    # what produces the state at row k+1. Getting this indexing wrong shifts the whole trace by
    # one sample, which a fit will happily absorb as a wrong time constant.
    for k in range(1, len(trace.times)):
        state = motor.step(state, trace.voltages[k - 1], dt)
        out.append(state[1])
    return out


def residual(motor: Motor, trace: Trace) -> float:
    """Normalised root-mean-square error between the model and the measurement.

    Normalised by the peak measured speed, so a fast motor and a slow one are comparable and
    the number reads as "this fit is off by x% of full scale".
    """
    predicted = simulate_trace(motor, trace)
    errors = [(p - m) ** 2 for p, m in zip(predicted, trace.speeds)]
    peak = max(abs(s) for s in trace.speeds) or 1.0
    return math.sqrt(sum(errors) / len(errors)) / peak


@dataclass
class Fit:
    motor: Motor
    residual: float
    starting_residual: float
    identifiable: dict[str, bool]
    note: str

    def as_dict(self) -> dict:
        return {
            "resistance_ohm": round(self.motor.resistance, 4),
            "inductance_h": self.motor.inductance,
            "back_emf_v_per_rad_s": round(self.motor.back_emf, 5),
            "torque_constant_nm_per_a": round(self.motor.torque_constant, 5),
            "inertia_kg_m2": f"{self.motor.inertia:.3e}",
            "damping_nm_per_rad_s": f"{self.motor.damping:.3e}",
            "residual": round(self.residual, 5),
            "starting_residual": round(self.starting_residual, 5),
            "improved": self.residual < self.starting_residual,
            "identifiable": self.identifiable,
            "note": self.note,
        }


def fit(trace: Trace, base: Motor | None = None, fix_inertia: float | None = None) -> Fit:
    """Coarse grid search, then coordinate refinement, over R, Ke and J.

    Kt is kept equal to Ke, which is the SI identity for a motor whose constants are given in
    consistent units; fitting both independently from a speed log is not possible because only
    their product with the current ever appears in the torque.
    """
    base = base or Motor()
    start = residual(base, trace)

    best = base
    best_score = start
    inertias = (fix_inertia,) if fix_inertia else (5e-6, 1e-5, 2e-5, 5e-5, 1.2e-4)
    for resistance in (0.4, 0.8, 1.2, 2.0, 3.5):
        for back_emf in (0.008, 0.015, 0.0234, 0.04, 0.07):
            for inertia in inertias:
                candidate = replace(base, resistance=resistance, back_emf=back_emf,
                                    torque_constant=back_emf, inertia=inertia)
                score = residual(candidate, trace)
                if score < best_score:
                    best, best_score = candidate, score

    # coordinate refinement: halve each parameter's step while it keeps helping
    steps = {"resistance": 0.25, "back_emf": 0.004}
    if not fix_inertia:
        steps["inertia"] = 1e-5
    for _ in range(12):
        improved = False
        for name, step in list(steps.items()):
            for direction in (1.0, -1.0):
                value = getattr(best, name) + direction * step
                if value <= 0:
                    continue
                candidate = replace(best, **{name: value})
                if name == "back_emf":
                    candidate = replace(candidate, torque_constant=value)
                score = residual(candidate, trace)
                if score < best_score - 1e-9:
                    best, best_score = candidate, score
                    improved = True
                    break
        if not improved:
            steps = {k: v / 2.0 for k, v in steps.items()}

    product = best.inertia * best.resistance
    if best_score >= 0.05:
        note = ("fit is poor: these constants do not explain this trace, so do not trust them")
    elif fix_inertia:
        note = (f"fit is close, with the inertia given: Ke and R both came out of the data. "
                f"J*R is {product:.3e}")
    else:
        note = (f"fit is close on Ke and on J*R = {product:.3e}, but R and J are not separable "
                "from speed alone: they trade against each other and both individual numbers "
                "are only as good as the one you fix. Pass --fix-inertia to pin R down.")
    return Fit(best, best_score, start,
               identifiable={"back_emf": True, "inertia_times_resistance": True,
                             "resistance": bool(fix_inertia), "inertia": bool(fix_inertia),
                             "inductance": False, "damping": False},
               note=note)
