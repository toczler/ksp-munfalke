# Changelog

## v0.2 (2026-12-06)

Flown in game on 06.12.2026 with this version: Mun landing (site 300 m away, ~90 s, 1,394 m/s left),
ascent to 19.3 × 20.5 km, return burn 285 m/s, splashdown.


- A descent is never left uncontrolled: any error during the braking burn or the guided
  descent hands over to a straight-down touchdown controller instead of switching the engine off.
- Landing-site divert: sideways push at least 0.6 m/s² and an approach speed it can still stop from;
  a 2.4 km site now takes ~170 s instead of ~200 s (over the 180 s limit). When the time runs out,
  the lander comes straight down instead of aborting. Found on the Minmus sister mission.
- Offline flight simulator (`tests/fake_ksp.py`, `tests/test_flight_sim.py`): the real `Mission.land()`
  flies complete Mun descents against a small physics model with terrain, attitude lag and injected faults.
  Fixes it found:
  - braking from a low but legal periapsis over high terrain was refused by a fixed 8 km rule;
    the start now depends on thrust, gravity and speed (`braking_start_safe`);
  - with no flat site on the search rings the lander came down on a steep slope; the search now
    walks downhill in slope from the best spot (`select_landing_site`);
  - a rescue during the braking burn (~500 m/s sideways) crashed; `rescue_command` first brakes the
    sideways speed with all thrust the fall does not need;
  - weak engines: the descent speed profile is limited to what the engine can stop (`descent_rate`);
  - an error while still in orbit cuts the throttle before stopping.
- Ascent: the circularization is a vector burn (prograde, radial, normal) that makes the velocity horizontal
  and circular; a too low periapsis gets another circularization instead of a stop on an impact course.
  Checkpoints wait for zero thrust. Found on Minmus, where the ascent is a near-vertical hop.
- Return: from an inclined Mun orbit (landing far from the equator) the search adds a normal component
  when prograde alone gives no safe Kerbin pass; a slightly hyperbolic return through the air is resumed as reentry.

## v0.1 (2026-12-06)

- First public version: launch → Mun orbit → landing → ascent → return → Kerbin landing.
- Warp/ignition fix (21.10.2026): confirmed 1× before ignition, stale manoeuvres refused.
- Flat landing-site search, stable-ground check before liftoff.
- Safety (06.12.2026): parachute armed on any abort during the return; low power no longer aborts reentry;
  braking burn before the Mun landing hands over to the descent controller near the ground.
- All messages, log events, checkpoint names and craft descriptions in English
  (old German craft name "Munfalke 1 ohne MechJeb" still accepted).
- 53 offline regression tests.
