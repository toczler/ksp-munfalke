# Changelog

## v0.1 (unreleased)

- First public version: launch → Mun orbit → landing → ascent → return → Kerbin landing.
- Warp/ignition fix (21.10.2026): confirmed 1× before ignition, stale manoeuvres refused.
- Flat landing-site search, stable-ground check before liftoff.
- Safety (06.12.2026): parachute armed on any abort during the return; low power no longer aborts reentry;
  braking burn before the Mun landing hands over to the descent controller near the ground.
- All messages, log events, checkpoint names and craft descriptions in English
  (old German craft name "Munfalke 1 ohne MechJeb" still accepted).
- 53 offline regression tests.
