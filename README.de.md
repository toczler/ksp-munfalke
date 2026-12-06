# Munfalke 1 – kRPC-Autopilot zum Mün und zurück (Kerbal Space Program)

*English: [README.md](README.md)*

Ein Python-Autopilot für **Kerbal Space Program 1.12.5**, der die eigene Rakete
**Munfalke 1** von der Startrampe zum Mün fliegt – Umlaufbahn, Landung, Rückstart
und Rückkehr zur Kerbin-Landung am Fallschirm. Er steuert das Spiel über die
Mod [kRPC](https://krpc.github.io/krpc/) und braucht kein MechJeb.

> **Stand: experimentell.** Start bis Mün-Orbit ist am besten getestet. Landung
> und Rückflug haben im Spiel mehrere komplette Rundflüge geschafft, sind aber
> nicht garantiert: vorher immer speichern.

## Voraussetzungen

- Kerbal Space Program **1.12.5** (Windows oder Linux)
- kRPC-Server-Mod **0.6.0** in `GameData/kRPC`
- Python 3.10+ mit passendem Client: `pip install -r requirements.txt`
  (Client- und Serverversion **müssen** gleich sein, sonst hängt der Verbindungsaufbau)
- Optional MechJeb2 – nur für `Munfalke-1.craft` (enthält ein AR202).
  Ohne MechJeb `Munfalke-1-no-MechJeb.craft` verwenden. Keinen MechJeb-Autopiloten parallel laufen lassen.

## Einrichtung

1. Craft-Datei aus `munfalke/` nach `<KSP>/saves/<Spielstand>/Ships/VAB/` kopieren.
2. Im Spiel laden, **einen Piloten** in die Kapsel setzen, auf die Rampe stellen.
3. kRPC-Fenster → *Protobuf over TCP*, `127.0.0.1`, Ports 50000/50001 → **Start server**.
4. `python -m venv .venv`, aktivieren, `pip install -r requirements.txt`,
   Verbindungstest `python tools/check_krpc.py`.

## Benutzung

```sh
python munfalke/munfalke_autoflight.py                              # nur Status lesen
python munfalke/munfalke_autoflight.py --execute                    # bis Mün-Orbit
python munfalke/munfalke_autoflight.py --execute --goal land        # Landung (experimentell)
python munfalke/munfalke_autoflight.py --execute --goal return      # Landung + Rückflug
python munfalke/munfalke_autoflight.py --execute --load-checkpoint <Spielstand>
```

Die Missionsphase wird immer aus dem echten Spielzustand bestimmt, ein Abbruch
kann also später fortgesetzt werden. `Strg+C` nimmt Schub und Zeitraffer weg und schaltet beim Rückflug den Fallschirm scharf (öffnet erst, wenn es sicher ist).
Nach einem harten Abbruch im Spiel selbst Schub auf null und SAS aus, sonst läuft die Batterie leer.

Offline-Tests (ohne Spiel): `python -m unittest discover -s tests`

Kerbal Space Program ist eine Marke von Take-Two Interactive; inoffizielles Fanprojekt.
Von **Toczler**, mit KI-Unterstützung (Claude). Lizenz: [MIT](LICENSE).
