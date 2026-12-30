"""Command line: simulate a step response and print what it did."""

from __future__ import annotations

import argparse
import json

from . import __version__
from .controller import PID
from .fitting import fit, load_trace
from .plant import Motor
from .sim import metrics, simulate


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="pidlab",
        description="Step a simulated DC motor with a PID and report the response.",
    )
    parser.add_argument("--kp", type=float, default=None,
                        help="proportional gain; not needed with --fit")
    parser.add_argument("--fit", default=None,
                        help="fit the motor constants to a measured run (CSV from --csv)")
    parser.add_argument("--fix-inertia", type=float, default=None,
                        help="with --fit: a known inertia in kg m^2, which makes R identifiable")
    parser.add_argument("--ki", type=float, default=0.0)
    parser.add_argument("--kd", type=float, default=0.0)
    parser.add_argument("--setpoint", type=float, default=100.0, help="target speed, rad/s")
    parser.add_argument("--duration", type=float, default=0.5, help="seconds to simulate")
    parser.add_argument("--dt", type=float, default=0.0005, help="integration step, seconds")
    parser.add_argument("--limit", type=float, default=12.0, help="voltage limit, symmetric")
    parser.add_argument("--filter", type=float, default=0.0, help="derivative filter time constant")
    parser.add_argument("--csv", default=None, help="write the run as time,speed,voltage,setpoint")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--version", action="version", version=f"pidlab {__version__}")
    args = parser.parse_args(argv)

    if args.fit:
        try:
            trace = load_trace(args.fit)
        except (OSError, ValueError) as exc:
            print(f"cannot read {args.fit}: {exc}")
            return 2
        result = fit(trace, fix_inertia=args.fix_inertia)
        if args.json:
            print(json.dumps(result.as_dict(), indent=2))
            return 0
        m = result.motor
        print(f"fitted to {args.fit}: {len(trace)} samples at {1.0 / trace.dt:.0f} Hz")
        print(f"  resistance  {m.resistance:.3f} ohm")
        print(f"  back-emf    {m.back_emf:.5f} V per rad/s   (Kt set equal to it)")
        print(f"  inertia     {m.inertia:.3e} kg m^2"
              + ("  (given, not fitted)" if args.fix_inertia else ""))
        print(f"  inductance  {m.inductance:.4f} H  (held at its default: not identifiable here)")
        print(f"residual {result.residual:.4f} of full scale, from {result.starting_residual:.4f} "
              "before fitting")
        print(result.note)
        return 0

    if args.kp is None:
        print("pass --kp to simulate, or --fit to fit a measured run")
        return 2

    motor = Motor()
    pid = PID(kp=args.kp, ki=args.ki, kd=args.kd,
              output_min=-args.limit, output_max=args.limit,
              derivative_filter=args.filter)
    run = simulate(motor, pid, args.setpoint, duration=args.duration, dt=args.dt)
    m = metrics(run)

    if args.csv:
        # a bench trace can be compared against this file row by row, which is the first step
        # towards fitting the motor constants instead of trusting the defaults
        with open(args.csv, "w", encoding="utf-8") as fh:
            fh.write("time_s,speed_rad_s,voltage_v,setpoint_rad_s\n")
            for t, speed, voltage in zip(run.times, run.speeds, run.voltages):
                fh.write(f"{t:.6f},{speed:.6f},{voltage:.6f},{args.setpoint:g}\n")

    if args.json:
        print(json.dumps(m.as_dict(), indent=2))
        return 0

    print(f"setpoint {args.setpoint:g} rad/s   kp={args.kp:g} ki={args.ki:g} kd={args.kd:g}")
    print(f"rise time      {m.rise_time if m.rise_time is not None else 'never reached 90%'}")
    print(f"overshoot      {m.overshoot_pct:.1f}%")
    print(f"settling time  {m.settling_time if m.settling_time is not None else 'never settled'}")
    print(f"steady state   {m.steady_state_error:.3f} rad/s off target")
    print(f"peak voltage   {m.peak_voltage:.2f} V of {args.limit:g} V allowed")
    print(f"ISE            {m.ise:.1f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
