# Changelog

## Unreleased

- A descent is never left uncontrolled: any error during the braking burn or the guided
  descent hands over to a straight-down touchdown controller instead of switching the engine off.
- Landing-site divert: sideways push at least 0.6 m/s² and an approach speed it can still stop from;
  a 2.4 km site now takes ~170 s instead of ~200 s (over the 180 s limit). When the time runs out,
  the lander comes straight down instead of aborting. Found on the Minmus sister mission.

## v0.1 (2026-12-06)

- First public version: launch → Mun orbit → landing → ascent → return → Kerbin landing.
- Warp/ignition fix (21.10.2026): confirmed 1× before ignition, stale manoeuvres refused.
- Flat landing-site search, stable-ground check before liftoff.
- Safety (06.12.2026): parachute armed on any abort during the return; low power no longer aborts reentry;
  braking burn before the Mun landing hands over to the descent controller near the ground.
- All messages, log events, checkpoint names and craft descriptions in English
  (old German craft name "Munfalke 1 ohne MechJeb" still accepted).
- 53 offline regression tests.
