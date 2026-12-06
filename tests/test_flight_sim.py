"""Mun landings against the fake KSP (tests/fake_ksp.py).

The real Mission.land() runs unchanged; only the game is simulated. Each test
is one complete descent from orbit to a confirmed, stable touchdown, or a
deliberate failure.
"""
import contextlib
import io
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "munfalke"))
import fake_ksp as fk
import munfalke_autoflight as flight

R = fk.MUN["equatorial_radius"]


def lander(periapsis=20_000, **kwargs):
    return fk.lander_in_orbit(fk.MUN, periapsis, name="Munfalke 1", **kwargs)


def fly_landing(sim):
    events = []
    mission = flight.Mission(fk.Conn(sim))
    mission.emit = lambda event, **fields: events.append((event, fields))
    error = None
    with fk.simulated_time(flight, sim), contextlib.redirect_stdout(io.StringIO()):
        try:
            mission.land()
        except flight.FlightError as exc:
            error = exc
    return mission, events, error


def names(events):
    return [e for e, _ in events]


def first(events, name):
    return next(f for e, f in events if e == name)


class MunLandingSimTests(unittest.TestCase):
    def assertSoftLanding(self, sim, events, error):
        v = sim.vessel
        self.assertIsNone(error, f"{error!r}; events {names(events)[-8:]}")
        self.assertIsNone(v.crashed)
        self.assertTrue(v.landed)
        self.assertLess(v.touchdown["vertical"], 3.0)
        self.assertLess(v.touchdown["horizontal"], 1.0)
        self.assertIn("ground_stable", names(events))
        self.assertNotIn("descent_rescue", names(events))

    def test_flat_from_20_km(self):
        sim = lander(terrain=fk.flat(1500))
        _, events, error = fly_landing(sim)
        self.assertSoftLanding(sim, events, error)
        self.assertGreater(first(events, "landed")["remaining_delta_v"], 300)

    def test_low_periapsis_over_highlands(self):
        """16 km periapsis over 7 km mountains: the old 8 km rule refused."""
        sim = lander(16_000, terrain=fk.flat(7000))
        _, events, error = fly_landing(sim)
        self.assertSoftLanding(sim, events, error)

    def test_divert_to_far_flat_patch(self):
        probe = lander(terrain=fk.flat(300))
        _, probe_events, _ = fly_landing(probe)
        site = first(probe_events, "landing_site")
        lat, lon = flight.surface_offset(site["latitude"], site["longitude"], 0, 2000, R)
        sim = lander(terrain=fk.rough_except_far_patch(300, lat, lon, R))
        _, events, error = fly_landing(sim)
        self.assertSoftLanding(sim, events, error)
        self.assertIn("landing_site_acquired", names(events))
        self.assertNotIn("divert_given_up", names(events))

    def test_steep_hills_find_a_flat_spot(self):
        sim = lander(terrain=fk.hills(2000, 600, 3000, R))
        _, events, error = fly_landing(sim)
        self.assertSoftLanding(sim, events, error)
        self.assertLess(first(events, "landing_site")["slope"], 6)

    def test_alignment_lost_while_braking_is_rescued(self):
        sim = lander(terrain=fk.flat(500))
        burn_started = []

        def disturb(s):
            v = s.vessel
            if not burn_started and v.control.throttle > .9 and v.flight().speed > 60:
                burn_started.append(s.t)
            v.forced_error = 25.0 if burn_started and 2 < s.t - burn_started[0] < 4 else None
        sim.hooks.append(disturb)
        _, events, error = fly_landing(sim)
        self.assertIsNone(error, repr(error))
        self.assertIn("descent_rescue", names(events))
        self.assertTrue(sim.vessel.landed)
        self.assertLess(sim.vessel.touchdown["vertical"], 3.0)

    def test_rescue_at_any_moment_of_the_braking_burn(self):
        """06.12.2026: a rescue with ~500 m/s sideways crashed before rescue_command.
        Still in orbit (0.5 s) it stops safely instead; later it must land."""
        for periapsis, ground in ((20_000, 500), (16_000, 7000), (40_000, 3000)):
            for start in (0.5, 2, 8, 15):
                sim = lander(periapsis, terrain=fk.flat(ground))
                burn_started = []

                def disturb(s, burn_started=burn_started, start=start):
                    v = s.vessel
                    if not burn_started and v.control.throttle > .9 and v.flight().speed > 60:
                        burn_started.append(s.t)
                    v.forced_error = (25.0 if burn_started and start < s.t - burn_started[0] < start + 2
                                      else None)
                sim.hooks.append(disturb)
                with self.subTest(periapsis=periapsis, ground=ground, start=start):
                    _, events, error = fly_landing(sim)
                    self.assertIsNone(sim.vessel.crashed)
                    if error is not None:
                        self.assertEqual(sim.vessel.situation.name, "orbiting")
                        self.assertEqual(sim.vessel.control.throttle, 0)
                    else:
                        self.assertTrue(sim.vessel.landed)
                        self.assertLess(sim.vessel.touchdown["vertical"], 3.0)

    def test_low_thrust_lander(self):
        sim = lander(30_000, terrain=fk.flat(500), thrust=12_000)
        _, events, error = fly_landing(sim)
        self.assertSoftLanding(sim, events, error)

    def test_monte_carlo(self):
        rng = random.Random(1206)
        for run in range(6):
            pe = rng.uniform(16_000, 45_000)
            sim = lander(pe, latitude=rng.uniform(-60, 60),
                         terrain=fk.hills(rng.uniform(0, 4000), rng.uniform(0, 300), rng.uniform(3000, 9000), R),
                         fuel=rng.uniform(1000, 1300), dry_mass=rng.uniform(1400, 1700),
                         turn_rate_deg=rng.uniform(5, 30))
            with self.subTest(run=run, periapsis=round(pe)):
                _, events, error = fly_landing(sim)
                self.assertSoftLanding(sim, events, error)


if __name__ == "__main__":
    unittest.main()
