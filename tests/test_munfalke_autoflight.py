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


class DivertTimeTests(unittest.TestCase):
    def test_mun_keeps_three_minutes(self):
        self.assertEqual(flight.divert_time_limit(1.63), 180)

    def test_minmus_gets_more_time(self):
        # 06.12.2026: Minmus g = 0.49 m/s^2, the divert timed out twice at 180 s.
        self.assertAlmostEqual(flight.divert_time_limit(0.49), 599, delta=2)

    def test_capped_at_ten_minutes(self):
        self.assertEqual(flight.divert_time_limit(0.01), 600)


class DescentRescueTests(unittest.TestCase):
    def test_falling_with_engine_is_rescued(self):
        # 06.12.2026: ~800 m above Minmus, engine switched off by an abort.
        self.assertTrue(flight.descent_rescue_possible("sub_orbital", 60_000, True))
        self.assertTrue(flight.descent_rescue_possible("flying", 60_000, True))

    def test_nothing_to_rescue(self):
        self.assertFalse(flight.descent_rescue_possible("landed", 60_000, True))
        self.assertFalse(flight.descent_rescue_possible("sub_orbital", 0, True))
        self.assertFalse(flight.descent_rescue_possible("sub_orbital", 60_000, False))


def simulate_divert(gravity, max_acceleration, distance, limit_seconds=900, lag=1.0):
    """Point-mass hover-divert at 800 m with a 1 s attitude lag. Seconds until
    the site is acquired (within 8 m, < 0.3 m/s sideways), or None."""
    alt, north, east = 800.0, 0.0, 0.0
    up = vn = ve = 0.0
    acc = (gravity, 0.0, 0.0)
    t, dt = 0.0, .1
    while t < limit_seconds:
        dn, de = distance - north, -east
        if math.hypot(dn, de) < 8 and math.hypot(vn, ve) < .3 and abs(up) < 2:
            return t
        d, throttle = flight.guided_descent_command(alt, (up, vn, ve), gravity, max_acceleration, dn, de, True)
        size = math.sqrt(sum(x * x for x in d)) or 1
        want = tuple(x / size * throttle * max_acceleration for x in d)
        acc = tuple(a + (w - a) * min(1, dt / lag) for a, w in zip(acc, want))
        up += (acc[0] - gravity) * dt
        vn += acc[1] * dt
        ve += acc[2] * dt
        alt += up * dt
        north += vn * dt
        east += ve * dt
        t += dt
    return None


class DivertSpeedTests(unittest.TestCase):
    def test_minmus_divert_reaches_far_sites_in_time(self):
        # 06.12.2026: 300 m took > 180 s, 1.2 km about 13 min (both flights hovered ~10 min).
        for distance in (300, 1200, 2400):
            seconds = simulate_divert(.49, 21.0, distance)
            self.assertIsNotNone(seconds, distance)
            self.assertLess(seconds, flight.divert_time_limit(1.63), distance)

    def test_mun_divert_still_works(self):
        for distance in (300, 2400):
            self.assertLess(simulate_divert(1.63, 21.0, distance), 180, distance)

    def test_holds_altitude_while_diverting(self):
        d, _ = flight.guided_descent_command(800, (0, 0, 0), .49, 21.0, 1200, 0, True)
        self.assertGreater(d[0], 0)            # still pushing up against gravity
        self.assertLessEqual(math.hypot(d[1], d[2]), max(.35 * d[0], flight.MIN_DIVERT_ACCELERATION) + 1e-9)


class HyperbolicReturnPhaseTests(unittest.TestCase):
    def test_flight_3_hyperbolic_return_is_reentry(self):
        state = flight.State("Kerbin", "escaping", 2, 37774, 1.022)
        self.assertEqual(flight.mission_phase(state), "reentry")

    def test_hyperbolic_pass_too_high_needs_correction(self):
        self.assertEqual(flight.mission_phase(flight.State("Kerbin", "escaping", 2, 60000, 1.02)),
                         "reentry_prep")

    def test_hyperbola_far_above_the_air_is_not_resumed(self):
        with self.assertRaises(flight.FlightError):
            flight.mission_phase(flight.State("Kerbin", "escaping", 2, 900000, 1.3))


class ReturnScoreTests(unittest.TestCase):
    def test_normal_costs_like_prograde(self):
        self.assertEqual(flight.return_score(35000, 300, 0), 600)
        self.assertAlmostEqual(flight.return_score(35000, 300, 150), 2 * math.hypot(300, 150))

    def test_pass_far_from_35_km_is_worse_than_extra_delta_v(self):
        """06.12.2026 flight 3: prograde only gave 8,400 km; 150 m/s normal is cheaper."""
        self.assertLess(flight.return_score(40_000, 370, -150), flight.return_score(8_432_405, 370, 0))


class CircularizationTests(unittest.TestCase):
    """06.12.2026 flight 3: vertical hop, node a few seconds before apoapsis."""

    MU = 1.7658e9

    def resulting_orbit(self, position, velocity):
        p, n, r = flight.circularization_components(position, velocity, self.MU)
        speed = math.sqrt(sum(c * c for c in velocity))
        pro = [c / speed for c in velocity]
        cr = [position[1] * velocity[2] - position[2] * velocity[1],
              position[2] * velocity[0] - position[0] * velocity[2],
              position[0] * velocity[1] - position[1] * velocity[0]]
        size = math.sqrt(sum(c * c for c in cr))
        nor = [c / size for c in cr]
        rad = [pro[1] * nor[2] - pro[2] * nor[1], pro[2] * nor[0] - pro[0] * nor[2],
               pro[0] * nor[1] - pro[1] * nor[0]]
        return [v + p * a + n * b + r * c for v, a, b, c in zip(velocity, pro, nor, rad)]

    def test_vertical_hop_becomes_circular(self):
        position = (80_820.0, 0.0, 0.0)             # 20.8 km above Minmus
        for vertical in (2.0, 0.0, -2.0):           # node a little early / on time / late
            velocity = (vertical, 3.3, 0.0)         # flight 3: ~3 m/s sideways
            new = self.resulting_orbit(position, velocity)
            self.assertAlmostEqual(new[0], 0.0, places=6)                 # no vertical speed
            self.assertAlmostEqual(math.hypot(new[1], new[2]),
                                   math.sqrt(self.MU / 80_820), places=6)  # circular

    def test_old_prograde_burn_was_tilted(self):
        """Prograde with 2 m/s up and 3.3 m/s sideways points 31 deg up."""
        self.assertGreater(math.degrees(math.atan2(2.0, 3.3)), 30)


class BrakingStartTests(unittest.TestCase):
    """06.12.2026, found with the fake KSP (tests/test_flight_sim.py)."""

    def test_minmus_low_periapsis_over_highlands_is_enough(self):
        # 9 km periapsis over 3 km terrain: 6 km above ground, 150 m/s, 21 m/s^2.
        self.assertTrue(flight.braking_start_safe(6000, 150, 21, .45))

    def test_mun_needs_more_room(self):
        self.assertFalse(flight.braking_start_safe(3000, 550, 21, 1.4))
        self.assertTrue(flight.braking_start_safe(8000, 550, 21, 1.4))

    def test_engine_weaker_than_gravity(self):
        self.assertFalse(flight.braking_start_safe(50000, 100, 1.0, 1.4))

    def test_descent_rate_unchanged_for_strong_engines(self):
        self.assertEqual(flight.descent_rate(21, 1.63, 4.4), 4.4)
        self.assertAlmostEqual(flight.descent_rate(2.86, 1.63, 4.4), 1.476)

    def test_weak_engine_can_stop_from_profile_speed(self):
        a, g, h = 2.86, 1.63, 5000
        rate = flight.descent_rate(a, g, 4.4)
        speed = math.sqrt(rate * h)
        self.assertLess(speed ** 2 / (2 * (a - g)), h)


class RescueCommandTests(unittest.TestCase):
    """06.12.2026, found with the fake KSP (tests/test_flight_sim.py)."""

    def test_brakes_sideways_with_full_thrust_first(self):
        # 2 km up, 100 m/s down, 480 m/s sideways (Mun, mid braking burn)
        direction, throttle = flight.rescue_command(2000, (-100, 0, 480), 1.63, 21)
        self.assertEqual(throttle, 1.0)
        self.assertLess(direction[2], -15)        # mostly against the motion
        self.assertGreater(direction[0], 0)       # still holding the fall

    def test_fall_has_priority_when_low(self):
        direction, _ = flight.rescue_command(300, (-60, 0, 100), 1.63, 21)
        self.assertGreater(direction[0], abs(direction[2]))

    def test_slow_sideways_uses_the_normal_controller(self):
        velocity = (-20, 1, 2)
        self.assertEqual(flight.rescue_command(2000, velocity, 1.63, 21),
                         flight.descent_command(2000, velocity, 1.63, 21))


if __name__ == "__main__":
    unittest.main()
