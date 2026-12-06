"""06.12.2026: parachute on abort, low power during reentry, braking handover."""
import sys, unittest
from pathlib import Path
from types import SimpleNamespace as N
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "munfalke"))
import munfalke_autoflight as f


class ChuteOnAbort(unittest.TestCase):
    def test_only_capsule_in_flight_at_kerbin(self):
        self.assertTrue(f.should_arm_chute_on_abort("Kerbin", 1, "flying"))
        self.assertTrue(f.should_arm_chute_on_abort("Kerbin", 1, "sub_orbital"))
        self.assertFalse(f.should_arm_chute_on_abort("Kerbin", 0, "flying"))   # already armed
        self.assertFalse(f.should_arm_chute_on_abort("Kerbin", 2, "flying"))   # lander attached
        self.assertFalse(f.should_arm_chute_on_abort("Kerbin", 1, "splashed"))
        self.assertFalse(f.should_arm_chute_on_abort("Mun", 1, "flying"))

    def mission(self, stage, situation="flying"):
        events, staged = [], []
        m = object.__new__(f.Mission)
        m.sc = N(SASMode=N(stability_assist="hold", retrograde="retro"),
                 rails_warp_factor=0, physics_warp_factor=0)
        m.v = N(orbit=N(body=N(name="Kerbin")), situation=N(name=situation),
                auto_pilot=N(engaged=True),
                control=N(current_stage=stage, throttle=1, sas=False, sas_mode=None,
                          activate_next_stage=lambda: staged.append(stage)))
        m.emit = lambda event, **kw: events.append(event)
        return m, events, staged

    def test_stop_arms_chute_for_falling_capsule(self):
        m, events, staged = self.mission(1)
        m.stop()
        self.assertEqual(staged, [1])
        self.assertIn("parachute_armed_on_abort", events)
        self.assertEqual(m.v.control.throttle, 0)

    def test_stop_never_stages_lander_or_landed_capsule(self):
        for stage, situation in ((2, "flying"), (1, "landed"), (3, "orbiting")):
            m, events, staged = self.mission(stage, situation)
            m.stop()
            self.assertEqual(staged, [])


class ReentryLowPower(unittest.TestCase):
    def test_low_power_does_not_abort_reentry(self):
        calls = []
        m = object.__new__(f.Mission)
        m.sc = N(active_vessel=None)
        m.v = N(resources=N(amount=lambda r: 0.0))
        m.sc.active_vessel = m.v
        m.guard(None, require_power=False)       # must not raise
        with self.assertRaises(f.FlightError):
            m.guard(None)                         # default still protects burns


class BrakingHandover(unittest.TestCase):
    def test_high_and_slow_sink_keeps_braking(self):
        self.assertFalse(f.braking_handover(9000, -20))
        self.assertFalse(f.braking_handover(3000, -50))     # 60 s to impact
        self.assertFalse(f.braking_handover(2000, 10))      # climbing

    def test_close_ground_hands_over(self):
        self.assertTrue(f.braking_handover(1400, 0))
        self.assertTrue(f.braking_handover(3000, -150))     # 20 s to impact
        self.assertTrue(f.braking_handover(float("nan"), -10))


if __name__ == "__main__":
    unittest.main()
