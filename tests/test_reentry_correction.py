import sys,math,unittest
from pathlib import Path
from types import SimpleNamespace as N
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'munfalke'))
import munfalke_autoflight as f

class ReentryCorrection(unittest.TestCase):
    def test_actual_entry_target_bounds_and_body(self):
        self.assertTrue(f.reentry_target_reached('Kerbin',35780))
        for body,pe in [('Mun',32000),('Kerbin',27000),('Kerbin',46010),('Kerbin',float('nan'))]:
            self.assertFalse(f.reentry_target_reached(body,pe))
    def mission(self):
        m=object.__new__(f.Mission);m.sc=N(ut=0,warp_rate=1)
        m.v=N(control=N(throttle=0),mass=2795,available_thrust=60000,specific_impulse=345,
            parts=N(engines=[N(active=True,has_fuel=True)]),auto_pilot=N(error=11),orbit=N(periapsis_altitude=35780,body=N(name='Kerbin',has_atmosphere=True,atmosphere_depth=70000)))
        m.reserve=lambda:200;m.warp=lambda *_:setattr(m.sc,'ut',200)
        m.align=lambda *_:None;m.stop_warp=lambda:None;m.guard=lambda *_:None
        m.snapshot=lambda:{};events=[];m.emit=lambda event,**kw:events.append(event)
        m.save=lambda _:events.append('saved')
        node=N(delta_v=26.87,remaining_delta_v=9,ut=200,reference_frame=object(),remove=lambda:events.append('removed'))
        return m,node,events
    def test_achieved_actual_target_cuts_off_before_chasing_residual(self):
        m,n,e=self.mission()
        self.assertTrue(m.burn(n,target_reached=lambda:True))
        self.assertEqual(m.v.control.throttle,0)
        self.assertIn('burn_target_reached',e);self.assertIn('removed',e)
        self.assertNotIn('burn_alignment_lost',e)
    def test_unachieved_target_keeps_alignment_guard_and_node(self):
        m,n,e=self.mission()
        with self.assertRaises(f.FlightError):m.burn(n,target_reached=lambda:False)
        self.assertEqual(m.v.control.throttle,0)
        self.assertIn('burn_alignment_lost',e);self.assertNotIn('removed',e)
    def test_other_burns_keep_alignment_guard(self):
        m,n,e=self.mission()
        with self.assertRaises(f.FlightError):m.burn(n)
        self.assertIn('burn_alignment_lost',e)
