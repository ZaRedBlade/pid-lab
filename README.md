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
none) and for spotting instability before hardware. Do not trust it as a model of a specific
motor until you have fitted R, L, Ke and J to a measurement.

## Tests

```bash
python3 -m unittest discover -v
```

16 tests: the plant's no-load speed against the analytic value, zero and negative voltage
behaviour, output clamping, the integral staying put under saturation and moving when there
is headroom, derivative on measurement, a reasonable gain set reaching the setpoint, more gain
producing more overshoot, the voltage limit holding, zero gain producing no motion, and the
CLI in both text and JSON.

## Next

1. A step-response plot written to a PNG, so a gain sweep is one image instead of a table.
2. Ziegler-Nichols and relay auto-tuning, with the resulting gains handed straight back.
3. Position control with a trapezoidal profile, which is what a servo actually needs.
4. A CSV export of the run, so a bench test can be compared against the simulation.

MIT licensed.
