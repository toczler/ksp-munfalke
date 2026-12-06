"""Offline regression tests. They never connect to or control KSP."""
import contextlib
import io
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "munfalke"))
import munfalke_autoflight as flight


class PhaseTests(unittest.TestCase):
    def test_supported_checkpoints(self):
        cases = [
            (flight.State("Kerbin", "pre_launch", 6, -600000, .99), "launch"),
            (flight.State("Kerbin", "orbiting", 4, 81617, .02), "transfer"),
            (flight.State("Kerbin", "escaping", 3, 103474, 1.1, True), "coast"),
            (flight.State("Mun", "escaping", 3, 38955, 1.4), "capture"),
            (flight.State("Mun", "orbiting", 3, 39047, .4), "land"),
            (flight.State("Mun", "sub_orbital", 2, -199000, .9), "descent"),
            (flight.State("Mun", "landed", 2, -199000, .99), "landed"),
            (flight.State("Mun", "orbiting", 2, 15600, .1), "return_transfer"),
            (flight.State("Mun", "escaping", 2, -180000, 1.05), "return_coast"),
            (flight.State("Kerbin", "orbiting", 2, 340000, .95), "reentry_prep"),
            (flight.State("Kerbin", "orbiting", 1, 32000, .9), "reentry"),
            (flight.State("Kerbin", "landed", 1, 32000, .9), "recovered"),
            (flight.State("Kerbin", "splashed", 0, 32000, .9), "recovered"),
        ]
        for state, phase in cases:
            with self.subTest(phase=phase):
                self.assertEqual(flight.mission_phase(state), phase)

    def test_never_launches_returned_vessel_or_resumes_capsule(self):
        for state in [flight.State("Kerbin", "landed", 2, -599000, .9),
                      flight.State("Kerbin", "flying", 4, -120000, .2),
                      flight.State("Mun", "sub_orbital", 1, -100000, .5),
                      flight.State("Minmus", "orbiting", 2, 30000, .1)]:
            with self.subTest(state=state), self.assertRaises(flight.FlightError):
                flight.mission_phase(state)


class BoosterTests(unittest.TestCase):
    def test_exhaustion_alone_does_not_trigger_separation(self):
        self.assertFalse(flight.booster_separation_ready(0, 7494, 32819))
        self.assertFalse(flight.booster_separation_ready(0, 14000, 5000))
        self.assertFalse(flight.booster_separation_ready(0, 20000, 9000))
        self.assertFalse(flight.booster_separation_ready(5, 20000, 5000))
        self.assertTrue(flight.booster_separation_ready(0, 20000, 5000))

    def test_main_vessel_damage_cuts_throttle(self):
        m = object.__new__(flight.Mission)
        tank, engine = object(), object()
        m.v = SimpleNamespace(parts=SimpleNamespace(all=[engine]),
                              control=SimpleNamespace(throttle=1))
        with self.assertRaises(flight.FlightError):
            m.verify_parts({tank, engine})
        self.assertEqual(m.v.control.throttle, 0)


class PhysicsTests(unittest.TestCase):
    def test_observed_transfer_reserve(self):
        prop = flight.liquid_propellant_mass(118.4458, 118.4458 * 11 / 9)
        self.assertAlmostEqual(prop, 1316.0644, places=3)
        self.assertAlmostEqual(flight.rocket_delta_v(7937.818, prop), 613.317, delta=.1)

    def test_mixture_limits_delta_v(self):
        self.assertEqual(flight.liquid_propellant_mass(90, 0), 0)
        self.assertEqual(flight.rocket_delta_v(1000, 1000), 0)
        self.assertAlmostEqual(flight.liquid_propellant_mass(180, 110), 1000)

    def test_observed_transfer_burn_time(self):
        self.assertAlmostEqual(flight.burn_duration(10621.754, 60000, 345, 940.087),
                               145.30, delta=.1)
        with self.assertRaises(flight.FlightError):
            flight.burn_duration(1000, 0, 345, 500)

    def test_capture_produces_requested_apsides(self):
        mu, rp, sma, ra = 6.5138398e10, 239000, -300000, 600000
        delta = flight.capture_delta_v(mu, rp, sma, ra)
        incoming = math.sqrt(mu * (2 / rp - 1 / sma))
        new_sma = 1 / (2 / rp - (incoming + delta) ** 2 / mu)
        self.assertLess(delta, 0)
        self.assertAlmostEqual(2 * new_sma - rp, ra, places=6)

    def test_circularize_reaches_target_radius(self):
        mu, radius, sma = 6.5138398e10, 620000, 460000
        current = math.sqrt(mu * (2 / radius - 1 / sma))
        delta = flight.circularize_delta_v(mu, radius, sma)
        new_sma = 1 / (2 / radius - (current + delta) ** 2 / mu)
        self.assertGreater(delta, 0)
        self.assertAlmostEqual(new_sma, radius, places=6)

    def test_descent_opposes_horizontal_motion_and_brakes_fall(self):
        direction, throttle = flight.descent_command(100, (-50, 10, -8), 1.63, 12)
        self.assertGreater(direction[0], 1.63)
        self.assertLess(direction[1], 0)
        self.assertGreater(direction[2], 0)
        self.assertGreater(throttle, .5)
        self.assertLessEqual(throttle, 1)

    def test_screenshot_labels(self):
        label = flight.screenshot_label
        self.assertEqual(label("checkpoint", {"name": "Munfalke-auto-20261206-101500-02-KerbinOrbit"}), "kerbin-orbit")
        self.assertIsNone(label("checkpoint", {"name": "Munfalke-auto-x-16-MunOrbitReturn"}))
        self.assertEqual(label("phase", {"phase": "land"}), "pre-landing")
        self.assertEqual(label("stage", {"old": 1, "new": 0}), "parachute")
        self.assertIsNone(label("stage", {"old": 3, "new": 2}))
        self.assertEqual(label("recovered", {}), "kerbin-landing")
        self.assertIsNone(label("telemetry", {}))

    def test_free_fall_ignores_horizontal_noise(self):
        # Values from the 27.09.2026 log: falling at 160 m/s, 30 km up,
        # horizontal speed only noise of changing sign.
        for noise in ((.08, -.03), (-.08, .03), (0, .1)):
            direction, throttle = flight.descent_command(30000, (-160, *noise), 1.63, 12)
            self.assertEqual(direction, (1, 0, 0))
            self.assertEqual(throttle, 0)
        # Real horizontal drift is still braked sideways.
        direction, throttle = flight.descent_command(30000, (-160, 40, 0), 1.63, 12)
        self.assertLess(direction[1], 0)
        self.assertGreater(throttle, 0)

    def test_vertical_descent_simulation(self):
        # Point-mass model with measured terminal braking condition. It checks
        # the feedback law, not KSP's terrain, attitude dynamics or landing legs.
        h, speed, mass = 38573.0, 0.0, 4720.0
        dt = .1
        reached = False
        for _ in range(10000):
            direction, throttle = flight.descent_command(h, (speed, 0, 0), 1.63, 60000 / mass)
            thrust = throttle * 60000
            speed += (thrust / mass - 1.63) * dt
            h += speed * dt
            mass -= thrust / (345 * flight.G0) * dt
            if h <= 5.5:
                reached = True
                break
        self.assertTrue(reached, "controller never reached landing-leg height")
        self.assertGreater(speed, -1.5)
        self.assertGreater(mass, 3500)


class StageTests(unittest.TestCase):
    def make_mission(self, control):
        mission = object.__new__(flight.Mission)
        mission.v = SimpleNamespace(control=control)
        mission.last_stage = -math.inf
        mission.guard = lambda deadline=None: None
        mission.emit = lambda *args, **kwargs: None
        return mission

    def test_waits_for_delayed_stage_ack_without_retry(self):
        class Control:
            calls = 0
            reads = 0

            @property
            def current_stage(self):
                if not self.calls:
                    return 5
                self.reads += 1
                return 5 if self.reads < 4 else 4

            def activate_next_stage(self):
                self.calls += 1

        control = Control()
        mission = self.make_mission(control)
        with patch.object(flight.time, "sleep"):
            mission.stage(5)
        self.assertEqual(control.calls, 1)

    def test_capsule_separation_is_forbidden(self):
        control = SimpleNamespace(current_stage=2)
        with self.assertRaises(flight.FlightError):
            self.make_mission(control).stage(2)

    def test_double_stage_is_detected(self):
        class Control:
            current_stage = 5

            def activate_next_stage(self):
                self.current_stage = 3

        with patch.object(flight.time, "sleep"), self.assertRaises(flight.FlightError):
            self.make_mission(Control()).stage(5)


class InterfaceTests(unittest.TestCase):
    def test_default_is_status_only(self):
        self.assertFalse(flight.parse_args([]).execute)
        self.assertEqual(flight.parse_args(["--execute"]).goal, "orbit")

    def test_loading_requires_execution(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            flight.parse_args(["--load-checkpoint", "Munfalke-vor-Start"])

    def test_status_main_does_not_run_or_stop_a_mission(self):
        from unittest.mock import MagicMock
        conn = MagicMock()
        conn.krpc.get_status.return_value.version = "0.6.0"
        krpc_stub = SimpleNamespace(connect=lambda **kw: conn)
        with patch.dict(sys.modules, {"krpc": krpc_stub}), \
             patch.object(flight.importlib.metadata, "version", return_value="0.6.0"), \
             patch.object(flight.socket, "create_connection"), \
             patch.object(flight, "Mission") as cls:
            cls.return_value.state.return_value = flight.State("Mun", "landed", 2, -199000, .99)
            self.assertEqual(flight.main([]), 0)
            cls.return_value.run.assert_not_called()
            cls.return_value.stop.assert_not_called()
            conn.space_center.load.assert_not_called()
            conn.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
