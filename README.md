# pid-lab

Tune a PID on a simulated DC motor and see what the numbers actually did, before you burn a
motor driver finding out.

```bash
$ python3 -m pidlab --kp 0.5 --ki 20 --kd 0.0005 --setpoint 100
setpoint 100 rad/s   kp=0.5 ki=20 kd=0.0005
rise time      0.0085
overshoot      0.0%
settling time  0.013
steady state   0.000 rad/s off target
peak voltage   12.00 V of 12 V allowed
ISE            53.9
```

Raise the gain and the same plant tells you why people overshoot:

```bash
$ python3 -m pidlab --kp 5 --ki 100 --kd 0 --setpoint 100 --json
{"rise_time_s": 0.008, "overshoot_pct": 7.24, "settling_time_s": 0.4995,
 "steady_state_error": 1.08, "peak_speed": 107.24, "peak_voltage": 12.0, "ise": 56.75}
```

Standard library only, Python 3.10+, no numpy, no plotting dependency.

## Why this exists

I build small motorised things and I tune them by trial and error on the bench, which costs
time and occasionally a driver. A two-equation motor model plus a real PID is enough to
answer most of the questions first: does this gain set oscillate, how long does it take to
settle, and is the controller sitting on the voltage limit the whole way. The numbers come
out of an integration, not a formula, so what you read is what the loop does.

## The plant

A DC motor as the two equations that govern it:

```
L di/dt = V - R i - Ke w
J dw/dt = Kt i - b w
```

Defaults are a small hobby motor: R 1.2 ohm, L 2.5 mH, Ke = Kt = 0.0234, J 2e-5 kg m^2,
b 1e-6 N m s. At 12 V its no-load speed is about 511 rad/s, and the CLI's numbers are
consistent with that: with 10 A of inrush it reaches 100 rad/s in about 8.5 ms, which is
what the inertia says it should.

The integration is classical **Runge-Kutta 4** at a 0.5 ms step. That is not decoration: the
electrical time constant here is about 2 ms, and a forward-Euler loop at 5 ms is unstable, so
you would be looking at an integrator failure and blaming the gains.

## The controller

- **Derivative on the measurement**, not on the error, so a setpoint step does not produce a
  derivative spike and a voltage pulse the motor cannot use.
- **Optional derivative filter** (`--filter`, a time constant in seconds), because a real
  speed signal is noisy and an unfiltered D term amplifies that noise into buzzing.
- **Anti-windup by conditional integration**: while the output is saturated, the integral
  stops growing if the error would push it further into the same wall. The textbook
  alternative, back-calculation, is in the git history: with a large Ki it drags the integral
  hard the other way and the loop brakes on its own way out of saturation, which reads as a
  slow response and is genuinely confusing to tune.

## Fitting a real motor

The defaults are a plausible hobby motor, not your motor. `--csv` writes a run as
`time_s,speed_rad_s,voltage_v,setpoint_rad_s`, and `--fit` goes the other way: it replays the
recorded voltage through a candidate motor and moves the constants until the predicted speed
follows the measured one.

```bash
$ python3 -m pidlab --fit bench-run.csv --fix-inertia 6e-5
fitted to bench-run.csv: 301 samples at 1000 Hz
  resistance  2.199 ohm
  back-emf    0.04000 V per rad/s   (Kt set equal to it)
  inertia     6.000e-05 kg m^2  (given, not fitted)
  inductance  0.0025 H  (held at its default: not identifiable here)
residual 0.0001 of full scale, from 0.9122 before fitting
```

On a trace generated from known constants, that is a recovery of both numbers to three
figures. Which brings the honest part, and it is the most useful thing this feature taught me:

**From speed alone you can identify Ke and the product J·R, not R and J separately.** The
torque gain is Kt/R and the acceleration is Kt·V/(J·R), so R and J trade against each other
exactly. Without `--fix-inertia` the fit lands on the right J·R with both individual numbers
wrong, and the tool says so instead of printing a confident answer. Give it an inertia from a
spin-down test or a datasheet and R becomes identifiable. Inductance is worse: its time constant
is a couple of milliseconds, so at any realistic sample rate the current transient is over
before the first sample, and it stays at its default.

A good residual is also not proof. A different motor with a similar time constant and a similar
no-load speed can fit a short trace nearly as well, which is why the CLI prints the residual
before and after and refuses to call a fit close when it is not.

## Reading the response

Rise time is 10% to 90% of the setpoint. Overshoot is measured against the setpoint. Settling
time is the last moment the response leaves a 2% band around it. Steady-state error is the
mean of the final tenth of the run. ISE is the integral of the squared error, useful for
comparing two gain sets on the same plant.

## What is simplified

- No friction nonlinearity, no cogging, no dead zone, no backlash. A real gearbox has all
  four and they change the low-speed behaviour completely.
- No current limit and no driver dynamics: the voltage is applied instantly, up to the
  symmetric `--limit`. A real H-bridge has a rise time and a current trip.
- No encoder quantisation and no sampling delay. The controller sees the true speed every
  step, which is the friendliest possible sensor.
- No load torque, no temperature, no supply sag.
- Speed control only, no position loop, no field weakening, no commutation.

So: trust it for relative comparisons (this gain set against that one, this filter against
none) and for spotting instability before hardware. With a bench trace it can be fitted to a
specific motor, but only as far as the data allows: Ke and J·R from speed alone, and R as well
once you supply the inertia.

## Tests

```bash
python3 -m unittest discover -v
```

29 tests: the plant's no-load speed against the analytic value, zero and negative voltage
behaviour, output clamping, the integral staying put under saturation and moving when there
is headroom, derivative on measurement, a reasonable gain set reaching the setpoint, more gain
producing more overshoot, the voltage limit holding, zero gain producing no motion, and the
CLI in both text and JSON, plus the fitting path: trace loading including both rejection
cases, the generating motor reproducing its own trace, a very different motor not reproducing
it, Ke recovered to three figures, J*R recovered, R recovered once the inertia is given, the fit
beating its starting point, a trace no passive motor can explain being reported as a poor fit,
and the identifiability flags.

## Next

1. A step-response plot written to a PNG, so a gain sweep is one image instead of a table.
2. Position control with a trapezoidal profile, which is what a servo actually needs.
3. Ziegler-Nichols and relay auto-tuning, with the resulting gains handed straight back.
4. A spin-down helper: drop the voltage, fit the decay, and hand the inertia back to `--fit`.

MIT licensed.
