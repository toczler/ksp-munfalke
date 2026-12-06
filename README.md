# Munfalke 1 – kRPC autopilot to the Mun and back (Kerbal Space Program)

*Deutsch: [README.de.md](README.de.md)*

A Python autopilot for **Kerbal Space Program 1.12.5** that flies the custom rocket
**Munfalke 1** from the launch pad to the Mun – orbit, landing, ascent and return
to Kerbin under parachute. It talks to the game through the
[kRPC](https://krpc.github.io/krpc/) mod and does not need MechJeb.

| Kerbin orbit | Mun orbit | Reentry | Splashdown |
|---|---|---|---|
| ![](docs/screenshots/01-kerbin-orbit.png) | ![](docs/screenshots/02-mun-orbit.png) | ![](docs/screenshots/07-reentry.png) | ![](docs/screenshots/09-kerbin-landing.png) |

> **Status: experimental.** Launch → Mun orbit is the most tested path. Landing
> and return have completed several full round trips in game, but they are not
> guaranteed: always keep a save before you start.

## What it does

- **Read-only by default.** Without `--execute` it only reports vessel state and
  the detected mission phase – no throttle, no staging, no save loading.
- **Resumes from the real game state.** The mission phase is derived from the
  vessel itself (body, situation, stage, orbit), never from a local progress file.
- **Safety first:** refuses unknown vessels, wrong part counts or crew,
  existing manoeuvre nodes; confirms warp has really stopped before ignition;
  refuses to execute a stale manoeuvre; aborts a burn that drags periapsis into
  the atmosphere; picks a flat landing spot (slope < 6°) on final approach;
  requires stable ground before lifting off again; brakes vertically first
  when the ground gets close; on any abort during the return the parachute
  is armed (it opens only when safe).
- Writes **checkpoints** (`Munfalke-auto-<time>-<n>-<Phase>`, e.g. `…-03-MunOrbit`) and a JSONL
  telemetry log for every flight.

## Requirements

- Kerbal Space Program **1.12.5** (Windows or Linux)
- kRPC server mod **0.6.0** in `GameData/kRPC`
  ([release](https://github.com/krpc/krpc/releases/tag/v0.6.0))
- Python 3.10+ with the matching client: `pip install -r requirements.txt`
  (client and server version **must** match, otherwise the handshake hangs)
- Optional: MechJeb2 – only needed for the craft variant `Munfalke-1.craft`
  (it carries an AR202 case). Use `Munfalke-1-no-MechJeb.craft` without MechJeb.
  The script itself never uses MechJeb – do **not** run a MechJeb autopilot at the same time.

## Installation

1. Copy one of the craft files from `munfalke/` to
   `<KSP>/saves/<your save>/Ships/VAB/`.
2. In KSP: load the save, open the craft in the VAB, put **one pilot** in the
   capsule and launch it to the pad.
3. Open the kRPC window → *Protobuf over TCP*, `127.0.0.1`, ports 50000/50001 →
   **Start server** (enable *Auto-accept new clients* or confirm the dialog).
4. Install the client:

```sh
python -m venv .venv
. .venv/bin/activate          # Windows: .venv\Scripts\Activate.ps1
pip install -r requirements.txt
python tools/check_krpc.py    # connection test, controls nothing
```

## Usage

```sh
# Read-only status (default)
python munfalke/munfalke_autoflight.py

# Fly from the current state to Mun orbit
python munfalke/munfalke_autoflight.py --execute

# Experimental: land on the Mun
python munfalke/munfalke_autoflight.py --execute --goal land

# Experimental: land, wait 60 s, fly back and land on Kerbin
python munfalke/munfalke_autoflight.py --execute --goal return --surface-stay 60

# Explicitly load a save first
python munfalke/munfalke_autoflight.py --execute --load-checkpoint <save name>
```

`Ctrl+C` cuts throttle and warp, holds retrograde (stability assist on the
ground) and arms the parachute if the capsule is falling back to Kerbin. After a hard kill (`SIGKILL`, crash) check the game yourself: throttle to
zero, SAS off, otherwise the battery drains.

Screenshots: on Windows `--photoshoot` takes a UI-free picture at every
milestone. On Linux run `munfalke/screenshot_on_events.sh <log> <window id> <out dir>`
(needs `xdotool`; set `KSP_DIR` if KSP is not in the default Steam folder).

## Files

| Path | Content |
|---|---|
| `munfalke/munfalke_autoflight.py` | the autopilot |
| `munfalke/Munfalke-1*.craft` | the rocket (with / without MechJeb AR202) |
| `munfalke/build_munfalke.py` | generates the craft from stock parts (`--ksp <KSP dir>`) |
| `munfalke/Munfalke-1-checks.json` | computed masses, TWR and delta-v of the build |
| `tests/` | 53 offline tests (no game needed): `python -m unittest discover -s tests` |
| `tools/` | kRPC connection test, load a save by name |

## Notes

Kerbal Space Program is a trademark of Take-Two Interactive; this is an unofficial
fan project. Made by **Toczler** with AI assistance (Claude).

## Next mission

[Dunabussard](https://github.com/toczler/ksp-dunabussard) – an unmanned probe to Duna, the first planet.

## License

[MIT](LICENSE)
