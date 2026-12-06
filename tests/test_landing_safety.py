"""Landing terrain, guidance and grounded-state regressions, without KSP."""
import math
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'munfalke'))
import munfalke_autoflight as f


class LandingSafety(unittest.TestCase):
    def test_previous_sliding_touchdown_is_not_stable(self):
        self.assertFalse(f.stable_ground(True,.409,-.245,5,0))
        self.assertFalse(f.stable_ground(True,.14,-.08,30,0))
    def test_tipping_and_rotation_block_restart(self):
        self.assertFalse(f.stable_ground(True,0,0,15,0))
        self.assertFalse(f.stable_ground(True,0,0,2,.1))
        self.assertFalse(f.stable_ground(False,0,0,0,0))
        self.assertFalse(f.stable_ground(True,0,0,float('nan'),0))
        self.assertTrue(f.stable_ground(True,.01,-.01,3,.005))
    def test_ground_hold_resets_previous_retrograde_mode(self):
        control=SimpleNamespace(throttle=1,pitch=1,yaw=1,roll=1,sas=False,sas_mode='retrograde')
        m=object.__new__(f.Mission)
        m.v=SimpleNamespace(control=control,auto_pilot=SimpleNamespace(engaged=True))
        m.sc=SimpleNamespace(SASMode=SimpleNamespace(stability_assist='hold'))
        m.ground_hold()
        self.assertEqual((control.throttle,control.pitch,control.yaw,control.roll),(0,0,0,0))
        self.assertFalse(m.v.auto_pilot.engaged)
        self.assertTrue(control.sas)
        self.assertEqual(control.sas_mode,'hold')
    def test_surface_stay_aborts_on_sliding(self):
        m=object.__new__(f.Mission)
        m.v=SimpleNamespace(control=SimpleNamespace(throttle=0))
        m.ground_hold=lambda:None;m.emit=lambda *a,**k:None;m.snapshot=lambda:{}
        m.ground_status=lambda:dict(landed=True,horizontal_speed=.4,vertical_speed=0,tilt=4,angular_speed=0)
        with self.assertRaises(f.FlightError):m.surface_stay(60)
    def test_unstable_lander_cannot_ignite_for_ascent(self):
        control=SimpleNamespace(current_stage=2,throttle=0)
        m=object.__new__(f.Mission)
        m.sc=SimpleNamespace(VesselSituation=SimpleNamespace(landed='landed'))
        m.v=SimpleNamespace(orbit=SimpleNamespace(body=SimpleNamespace(name='Mun')),
            situation='landed',control=control,parts=SimpleNamespace(legs=[1,2,3,4]))
        m.reserve=lambda:1500
        def unsafe():raise f.FlightError('unsafe ground')
        m.confirm_ground=unsafe
        with self.assertRaises(f.FlightError):m.ascend()
        self.assertEqual(control.throttle,0)
    def ascent_fixture(self, **changes):
        m=object.__new__(f.Mission)
        m.v=SimpleNamespace(control=SimpleNamespace(throttle=0,sas=True,rcs=False),
            auto_pilot=SimpleNamespace(engaged=False),surface_reference_frame='surface')
        state=dict(landed=True,horizontal_speed=.00068,vertical_speed=-.00006,
                   tilt=6.91,angular_speed=.00044)
        state.update(changes)
        m.ground_status=lambda:state;m.emit=lambda *a,**k:None
        m.align=lambda *a,**k:self.fail('Cannot require free rotation while standing on legs')
        return m
    def test_observed_stable_slope_can_lift_off_without_ground_alignment(self):
        m=self.ascent_fixture();m.ignite_ascent()
        self.assertEqual(m.v.control.throttle,1)
        self.assertTrue(m.v.auto_pilot.engaged)
        self.assertEqual(m.v.auto_pilot.target_direction,(1,0,0))
    def test_unsafe_ground_never_ignites(self):
        for changes in [dict(tilt=8.01),dict(horizontal_speed=.2),
                        dict(angular_speed=.04),dict(landed=False),dict(tilt=float('nan'))]:
            with self.subTest(changes=changes):
                m=self.ascent_fixture(**changes)
                with self.assertRaises(f.FlightError):m.ignite_ascent()
                self.assertEqual(m.v.control.throttle,0)
                self.assertFalse(m.v.auto_pilot.engaged)
    def test_offsets_round_trip_across_longitude_boundary(self):
        lat,lon=f.surface_offset(3,179.999,500,1000,200000)
        n,e=f.surface_distance(3,179.999,lat,lon,200000)
        self.assertAlmostEqual(n,500);self.assertAlmostEqual(e,1000)
    def test_steep_previous_hillside_rejected(self):
        radius=200000
        def height(lat,lon):return 3000+math.radians(lat)*radius*.6
        _,slope,rough=f.terrain_patch(height,0,0,radius)
        self.assertGreater(slope,30);self.assertAlmostEqual(rough,0,places=6)
    def test_flat_patch_and_rough_footprint(self):
        radius=200000
        def flat(lat,lon):return 3000+math.radians(lat)*radius*.03
        _,slope,rough=f.terrain_patch(flat,0,0,radius)
        self.assertLess(slope,6);self.assertLess(rough,.01)
        def rock(lat,lon):return 3000+(2 if lat>0 and lon>0 else 0)
        self.assertGreater(f.terrain_patch(rock,0,0,radius)[2],.35)
    def test_no_flat_site_refuses_unsafe_choice(self):
        m=object.__new__(f.Mission);m.emit=lambda *a,**k:None
        body=SimpleNamespace(equatorial_radius=200000,
            surface_height=lambda lat,lon:3000+math.radians(lat)*200000*.6)
        with self.assertRaises(f.FlightError):m.select_landing_site(0,0,body)
    def test_position_guidance_with_two_second_engine_response(self):
        # Point-mass model: validates position/velocity feedback, not KSP legs.
        for initial_distance in [0,300,1000]:
            with self.subTest(distance=initial_distance):
                alt=2990.;up=-80.;n=float(initial_distance);vn=0.;ae=an=0.;divert=True
                for step in range(12000):
                    if divert and abs(n)<8 and abs(vn)<.3 and abs(up)<2:divert=False
                    direction,throttle=f.guided_descent_command(alt,(up,vn,0),1.63,15,n,0,divert)
                    length=math.sqrt(sum(x*x for x in direction))
                    requested=[15*throttle*x/length for x in direction]
                    ae+=(requested[0]-ae)*.1/2;an+=(requested[1]-an)*.1/2
                    up+=(ae-1.63)*.1;vn+=an*.1
                    alt+=up*.1;n-=vn*.1
                    if alt<=4:break
                self.assertFalse(divert)
                self.assertLess(alt,5)
                self.assertLess(abs(n),10)
                self.assertLess(abs(vn),.15)
                self.assertGreater(up,-1.5)


if __name__=='__main__':unittest.main()
