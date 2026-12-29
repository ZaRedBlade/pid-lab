import io
import json
import unittest
from contextlib import redirect_stdout

from pidlab import cli
from pidlab.controller import PID
from pidlab.plant import Motor
from pidlab.sim import metrics, simulate


class PlantTests(unittest.TestCase):
    def test_no_load_speed_matches_the_simulation(self):
        motor = Motor()
        target = motor.steady_state_speed(12.0)
        state = (0.0, 0.0)
        for _ in range(40000):  # 2 seconds at 50 us
            state = motor.step(state, 12.0, 5e-5)
        self.assertAlmostEqual(state[1], target, delta=1.0)

    def test_zero_voltage_stays_still(self):
        motor = Motor()
        state = (0.0, 0.0)
        for _ in range(1000):
            state = motor.step(state, 0.0, 5e-5)
        self.assertAlmostEqual(state[1], 0.0, places=6)

    def test_negative_voltage_turns_the_other_way(self):
        motor = Motor()
        state = (0.0, 0.0)
        for _ in range(1000):
            state = motor.step(state, -6.0, 5e-5)
        self.assertLess(state[1], 0.0)

    def test_speed_is_proportional_to_voltage_at_no_load(self):
        motor = Motor()
        self.assertAlmostEqual(motor.steady_state_speed(12.0) / motor.steady_state_speed(6.0),
                               2.0, places=3)


class ControllerTests(unittest.TestCase):
    def test_output_is_clamped(self):
        pid = PID(kp=1000.0, output_min=-12.0, output_max=12.0)
        self.assertEqual(pid.update(100.0, 0.0, 0.001), 12.0)
        self.assertEqual(pid.update(-100.0, 0.0, 0.001), -12.0)

    def test_integral_does_not_grow_while_saturated(self):
        pid = PID(kp=100.0, ki=10.0)
        for _ in range(100):
            pid.update(100.0, 0.0, 0.001)
        self.assertEqual(pid.integral, 0.0)

    def test_integral_grows_when_the_output_has_room(self):
        pid = PID(kp=0.01, ki=10.0)
        for _ in range(10):
            pid.update(1.0, 0.0, 0.001)
        self.assertGreater(pid.integral, 0.0)

    def test_derivative_acts_on_the_measurement(self):
        pid = PID(kp=1.0, kd=1.0, output_min=-100.0, output_max=100.0)
        pid.update(0.0, 10.0, 0.1)
        out = pid.update(0.0, 12.0, 0.1)  # measurement rising, error falling
        self.assertLess(out, -20.0)  # derivative term opposes the motion, no setpoint kick

    def test_zero_dt_is_refused(self):
        with self.assertRaises(ValueError):
            PID(kp=1.0).update(1.0, 0.0, 0.0)


class LoopTests(unittest.TestCase):
    def test_a_reasonable_pid_reaches_the_setpoint(self):
        run = simulate(Motor(), PID(kp=0.5, ki=20.0, kd=0.0005), 100.0, duration=0.3)
        m = metrics(run)
        self.assertLess(m.steady_state_error, 0.5)
        self.assertIsNotNone(m.settling_time)

    def test_more_gain_means_more_overshoot(self):
        gentle = metrics(simulate(Motor(), PID(kp=0.3, ki=10.0), 100.0, duration=0.3))
        aggressive = metrics(simulate(Motor(), PID(kp=8.0, ki=10.0), 100.0, duration=0.3))
        self.assertGreater(aggressive.overshoot_pct, gentle.overshoot_pct)

    def test_voltage_never_exceeds_the_limit(self):
        run = simulate(Motor(), PID(kp=50.0, ki=100.0, output_min=-12.0, output_max=12.0), 100.0)
        self.assertLessEqual(max(abs(v) for v in run.voltages), 12.0)

    def test_zero_gain_never_moves(self):
        run = simulate(Motor(), PID(kp=0.0, ki=0.0, kd=0.0), 100.0, duration=0.1)
        self.assertLess(max(abs(s) for s in run.speeds), 1e-9)

    def test_negative_duration_is_refused(self):
        with self.assertRaises(ValueError):
            simulate(Motor(), PID(kp=1.0), 10.0, duration=-1.0)


class CliTests(unittest.TestCase):
    def run_cli(self, argv):
        buf = io.StringIO()
        with redirect_stdout(buf):
            status = cli.main(argv)
        return status, buf.getvalue()

    def test_text_output_has_the_metrics(self):
        status, text = self.run_cli(["--kp", "0.5", "--ki", "20", "--setpoint", "100"])
        self.assertEqual(status, 0)
        self.assertIn("rise time", text)
        self.assertIn("overshoot", text)

    def test_csv_export_has_a_row_per_step(self):
        import os
        import tempfile
        path = os.path.join(tempfile.mkdtemp(), "run.csv")
        status, _ = self.run_cli(["--kp", "0.5", "--ki", "20", "--duration", "0.05",
                                  "--dt", "0.001", "--csv", path])
        self.assertEqual(status, 0)
        with open(path, encoding="utf-8") as fh:
            rows = fh.read().strip().split("\n")
        self.assertEqual(rows[0], "time_s,speed_rad_s,voltage_v,setpoint_rad_s")
        self.assertEqual(len(rows) - 1, 51)  # 0.05 s at 1 ms, both ends included
        self.assertEqual(len(rows[1].split(",")), 4)

    def test_json_output_parses(self):
        status, text = self.run_cli(["--kp", "1", "--ki", "10", "--json"])
        data = json.loads(text)
        self.assertEqual(status, 0)
        self.assertIn("overshoot_pct", data)
        self.assertIn("steady_state_error", data)


if __name__ == "__main__":
    unittest.main()
