import unittest,sys
from pathlib import Path
from types import SimpleNamespace as N
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'munfalke'))
import munfalke_autoflight as f

class PrelaunchCrew(unittest.TestCase):
    def fixture(self,parts=39,crew=0):
        m=object.__new__(f.Mission)
        m.v=N(name='Munfalke 1',control=N(current_stage=6,throttle=0),
              parts=N(all=[None]*parts,engines=[None]*9),crew_count=crew)
        m.state=lambda:N(situation='pre_launch')
        m.save=lambda *_:self.fail('Must reject before saving or controlling the flight')
        return m
    def test_empty_capsule_has_specific_message_before_any_flight_action(self):
        m=self.fixture()
        with self.assertRaisesRegex(f.FlightError,'0 Kerbals.*1 expected'):m.launch()
        self.assertEqual(m.v.control.throttle,0)
    def test_wrong_part_count_has_separate_message(self):
        m=self.fixture(parts=38)
        with self.assertRaisesRegex(f.FlightError,'38 parts.*39 expected'):m.launch()
    def test_unavailable_sas_does_not_prevent_shutdown_or_attempt_mode(self):
        class Control:
            throttle=1
            @property
            def sas(self):return False
            @sas.setter
            def sas(self,value):pass
            @property
            def sas_mode(self):return None
            @sas_mode.setter
            def sas_mode(self,value):raise AssertionError('Cannot set mode when SAS is unavailable')
        m=object.__new__(f.Mission);m.v=N(control=Control(),auto_pilot=N(engaged=True),situation=N(name='pre_launch'))
        m.sc=N(rails_warp_factor=3,physics_warp_factor=2,SASMode=N(stability_assist='hold',retrograde='retro'))
        events=[];m.emit=lambda event,**kw:events.append(event)
        m.stop()
        self.assertEqual(m.v.control.throttle,0);self.assertFalse(m.v.auto_pilot.engaged)
        self.assertEqual((m.sc.rails_warp_factor,m.sc.physics_warp_factor),(0,0))
        self.assertIn('sas_unavailable',events)
