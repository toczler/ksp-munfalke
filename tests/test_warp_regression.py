"""Regression of warp timing with delayed RPC and asynchronous KSP rate changes."""
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'munfalke'))
import munfalke_autoflight as flight


class Clock:
    def __init__(self):
        self.now = 0.; self.ut = 0.; self.rate = 1.; self.pending = None
    def sleep(self, duration):
        end = self.now + duration
        if self.pending and self.now <= self.pending[0] <= end:
            when, rate = self.pending
            self.ut += (when - self.now) * self.rate
            self.now = when; self.rate = rate; self.pending = None
        self.ut += (end - self.now) * self.rate
        self.now = end


class Space:
    rates = (1, 5, 10, 50, 100, 1000, 10000)
    def __init__(self, clock, latency=.02, fail_stop=False):
        self.clock=clock; self.latency=latency; self.factor=0; self.fail_stop=fail_stop
    def rpc(self): self.clock.sleep(self.latency)
    @property
    def ut(self): self.rpc(); return self.clock.ut
    @property
    def warp_rate(self): self.rpc(); return self.clock.rate
    @property
    def physics_warp_factor(self): self.rpc(); return 0
    @physics_warp_factor.setter
    def physics_warp_factor(self, value): self.rpc()
    @property
    def rails_warp_factor(self): self.rpc(); return self.factor
    @rails_warp_factor.setter
    def rails_warp_factor(self, value):
        self.rpc(); self.factor=value
        if not self.fail_stop:
            self.clock.pending=(self.clock.now+.4, self.rates[value])


class WarpRegression(unittest.TestCase):
    def mission(self, latency=.02, transition_ut=None):
        clock=Clock(); sc=Space(clock,latency)
        class Body:
            has_atmosphere=False
            @property
            def name(self):
                sc.rpc()
                return 'Mun' if transition_ut is not None and clock.ut >= transition_ut else 'Kerbin'
        m=object.__new__(flight.Mission)
        m.sc=sc
        m.v=SimpleNamespace(control=SimpleNamespace(throttle=0),auto_pilot=SimpleNamespace(engaged=False),orbit=SimpleNamespace(body=Body()))
        m.guard=lambda *_: clock.sleep(3*latency)
        m.events=[]
        m.emit=lambda event,**data: m.events.append((event,data))
        m.report=lambda *_: self.fail('Full snapshot in warp control loop')
        return m,clock
    def run_clock(self, clock):
        return patch.multiple(flight.time,monotonic=lambda:clock.now,sleep=clock.sleep)
    def test_delayed_rpc_and_rate_ramps_finish_near_target(self):
        for latency in (.005,.02,.1,.25):
            with self.subTest(latency=latency):
                m,clock=self.mission(latency)
                with self.run_clock(clock):m.warp(6000,'Kerbin')
                self.assertLess(clock.ut-6000,5)
                self.assertEqual(clock.rate,1)
                self.assertTrue(any(e=='warp_end' for e,_ in m.events))
    def test_stop_waits_for_actual_rate_not_requested_index(self):
        m,clock=self.mission();clock.rate=1000
        with self.run_clock(clock):m.stop_warp()
        self.assertEqual(clock.rate,1)
        self.assertGreaterEqual(clock.now,.7)
    def test_stuck_warp_times_out_without_ignition(self):
        m,clock=self.mission();clock.rate=1000;m.sc.fail_stop=True
        with self.run_clock(clock),self.assertRaises(flight.FlightError):m.stop_warp(timeout=1)
        self.assertEqual(m.v.control.throttle,0)
    def test_soi_transition_stops_and_confirms_normal_speed(self):
        m,clock=self.mission(transition_ut=1000)
        with self.run_clock(clock):m.warp(6000,'Kerbin')
        self.assertLess(clock.ut,6000)
        self.assertEqual(clock.rate,1)
    def test_past_target_still_stops_preexisting_warp(self):
        m,clock=self.mission();clock.ut=100;clock.rate=100
        with self.run_clock(clock):m.warp(50,'Kerbin')
        self.assertEqual(clock.rate,1)
    def test_historical_578_second_late_burn_rejected(self):
        with self.assertRaises(flight.FlightError):flight.check_burn_time(661155.906,660577.967)
    def test_late_burn_never_ignites_old_node(self):
        m=object.__new__(flight.Mission)
        m.sc=SimpleNamespace(ut=0)
        m.v=SimpleNamespace(control=SimpleNamespace(throttle=0), mass=1000,
                            available_thrust=1000, specific_impulse=300,
                            orbit=SimpleNamespace(body=SimpleNamespace(name="Mun")))
        m.reserve=lambda:1000
        m.warp=lambda *_:setattr(m.sc,'ut',800)
        m.align=lambda *_:None
        events=[]
        m.emit=lambda event,**data:events.append(event)
        node=SimpleNamespace(delta_v=10,ut=200,reference_frame=object())
        with self.assertRaises(flight.FlightError):m.burn(node)
        self.assertEqual(m.v.control.throttle,0)
        self.assertIn('maneuver_missed',events)

    def test_small_ignition_tolerance_and_future_start(self):
        flight.check_burn_time(100,101);flight.check_burn_time(102,100)
        with self.assertRaises(flight.FlightError):flight.check_burn_time(102.1,100)
    def test_latency_increases_braking_margin(self):
        self.assertEqual(flight.warp_factor_for(6000,.1),5)
        self.assertLess(flight.warp_factor_for(6000,2),5)


if __name__=='__main__':unittest.main()
