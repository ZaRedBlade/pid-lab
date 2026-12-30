import os
import tempfile
import unittest
from dataclasses import replace

from pidlab.controller import PID
from pidlab.fitting import fit, load_trace, residual, simulate_trace
from pidlab.plant import Motor
from pidlab.sim import simulate

TRUTH = replace(Motor(), resistance=2.2, back_emf=0.04, torque_constant=0.04, inertia=6e-5)


def write_trace(motor, setpoint=20.0, duration=0.25, dt=0.002):
    run = simulate(motor, PID(kp=2.0, ki=40.0, kd=0.0002), setpoint, duration=duration, dt=dt)
    path = os.path.join(tempfile.mkdtemp(), "run.csv")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("time_s,speed_rad_s,voltage_v,setpoint_rad_s\n")
        for t, s, v in zip(run.times, run.speeds, run.voltages):
            fh.write(f"{t:.6f},{s:.6f},{v:.6f},{setpoint}\n")
    return path


class LoadTests(unittest.TestCase):
    def test_header_and_columns(self):
        trace = load_trace(write_trace(TRUTH))
        self.assertGreater(len(trace), 100)
        self.assertAlmostEqual(trace.dt, 0.002, places=6)
        self.assertEqual(len(trace.speeds), len(trace.voltages))

    def test_too_short_is_refused(self):
        path = os.path.join(tempfile.mkdtemp(), "short.csv")
        with open(path, "w", encoding="utf-8") as fh:
            fh.write("0.0,1.0,2.0\n0.001,1.1,2.0\n")
        with self.assertRaises(ValueError):
            load_trace(path)

    def test_a_row_with_two_columns_is_refused(self):
        path = os.path.join(tempfile.mkdtemp(), "bad.csv")
        with open(path, "w", encoding="utf-8") as fh:
            for i in range(20):
                fh.write(f"{i * 0.001},1.0\n")
        with self.assertRaises(ValueError):
            load_trace(path)


class ResidualTests(unittest.TestCase):
    def test_the_generating_motor_fits_its_own_trace(self):
        trace = load_trace(write_trace(TRUTH))
        self.assertLess(residual(TRUTH, trace), 1e-6)

    def test_a_very_different_motor_does_not(self):
        trace = load_trace(write_trace(TRUTH))
        wrong = replace(Motor(), resistance=0.4, back_emf=0.008, torque_constant=0.008,
                        inertia=1.2e-4)
        self.assertGreater(residual(wrong, trace), 0.1)

    def test_simulation_starts_at_the_measured_speed(self):
        trace = load_trace(write_trace(TRUTH))
        self.assertAlmostEqual(simulate_trace(TRUTH, trace)[0], trace.speeds[0])


class FitTests(unittest.TestCase):
    def setUp(self):
        self.trace = load_trace(write_trace(TRUTH))

    def test_back_emf_is_recovered(self):
        result = fit(self.trace)
        self.assertAlmostEqual(result.motor.back_emf, TRUTH.back_emf, delta=0.004)

    def test_the_product_of_inertia_and_resistance_is_recovered(self):
        result = fit(self.trace)
        product = result.motor.inertia * result.motor.resistance
        self.assertAlmostEqual(product, TRUTH.inertia * TRUTH.resistance, delta=0.2 * 1.32e-4)

    def test_a_known_inertia_makes_the_resistance_identifiable(self):
        result = fit(self.trace, fix_inertia=TRUTH.inertia)
        self.assertAlmostEqual(result.motor.resistance, TRUTH.resistance,
                               delta=0.25 * TRUTH.resistance)

    def test_the_fit_beats_the_starting_point(self):
        result = fit(self.trace)
        self.assertLess(result.residual, result.starting_residual)

    def test_a_trace_no_motor_can_explain_is_reported_as_a_poor_fit(self):
        # speed climbing while the voltage is negative: no passive motor does that, so the
        # fit has to admit it rather than land on some nearby plant
        path = os.path.join(tempfile.mkdtemp(), "impossible.csv")
        with open(path, "w", encoding="utf-8") as fh:
            fh.write("time_s,speed_rad_s,voltage_v\n")
            for i in range(120):
                fh.write(f"{i * 0.002:.6f},{i * 0.8:.6f},-12.0\n")
        result = fit(load_trace(path))
        self.assertIn("poor", result.note)
        self.assertGreater(result.residual, 0.05)

    def test_identifiability_is_reported_honestly(self):
        result = fit(self.trace)
        self.assertFalse(result.identifiable["resistance"])
        self.assertFalse(result.identifiable["inductance"])
        self.assertTrue(result.identifiable["back_emf"])
        self.assertTrue(result.identifiable["inertia_times_resistance"])


if __name__ == "__main__":
    unittest.main()
