#!/usr/bin/env python3
"""Munfalke 1: kRPC 0.6 flight to Mun orbit, landing, and return to Kerbin.

Default invocation is read-only. See ../doku/MUNFALKE_FLUG.md before --execute.
--goal land stops after touchdown on the Mun; --goal return additionally
ascends, transfers back to Kerbin, and lands under parachute. Both landing
paths remain experimental and less flight-tested than the orbit-only path.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime, timezone
import importlib.metadata
import json
import math
import os
from pathlib import Path
import queue
import shutil
import signal
import socket
import threading
import time

# Logs and lock file live next to the script (munfalke/logs), on every machine.
ROOT = Path(__file__).resolve().parent
# Craft variants and their verified part counts. The copy without MechJeb
# (27.09.2026) only lacks the surface-mounted AR202 case.
VESSEL_PARTS = {"Munfalke 1": 39, "Munfalke 1 no MechJeb": 38,
                "Munfalke 1 ohne MechJeb": 38}  # older German craft name
G0 = 9.80665


def warp_factor_for(remaining, cycle_seconds):
    """Leave at least five real seconds for RPC latency and rate transitions."""
    budget = max(5.0, 8.0 * cycle_seconds)
    for factor, rate in ((6, 10000), (5, 1000), (4, 100),
                         (3, 50), (2, 10), (1, 5)):
        if remaining > rate * budget:
            return factor
    return 0


def reentry_target_reached(body, periapsis):
    # Margin inside the 20–45 km entry window; never applies to outbound burns.
    return body == "Kerbin" and math.isfinite(periapsis) and 28000 < periapsis < 36000


def should_arm_chute_on_abort(body, stage, situation):
    """06.12.2026: an abort (low power, time limit, exception) during the return
    used to leave the parachute unarmed, so the capsule hit the ground. The stock
    chute is set to 'deploy when safe' (automateSafeDeploy = 0), so arming it
    early is harmless: it stays packed until the air is slow and dense enough."""
    return (body == "Kerbin" and stage == 1
            and situation not in ("landed", "splashed", "pre_launch"))


def braking_handover(surface_altitude, vertical_speed, minimum_altitude=1500.0,
                     minimum_time=25.0):
    """06.12.2026: the horizontal braking burn before a Mun landing ran at full
    throttle without looking at the ground. Hand over to the descent controller
    (which brakes vertically first) once the ground gets close."""
    if not (math.isfinite(surface_altitude) and math.isfinite(vertical_speed)):
        return True
    if surface_altitude < minimum_altitude:
        return True
    return vertical_speed < 0 and surface_altitude / -vertical_speed < minimum_time


def check_burn_time(now, planned_start):
    if now > planned_start + 2:
        raise FlightError(f"Maneuver missed by {now - planned_start:.1f} game seconds; "
                          "no thrust on a stale maneuver plan. Check the orbit.")

MIN_DIVERT_ACCELERATION = 0.6   # m/s^2 sideways while diverting (~ .35 x Mun gravity)


class FlightError(RuntimeError):
    pass


@dataclass(frozen=True)
class State:
    body: str
    situation: str
    stage: int
    periapsis: float
    eccentricity: float
    mun_encounter: bool = False


def mission_phase(state: State) -> str:
    """Infer from the actual vessel, never from an old local progress file.

    26.09.2026: the return leg reuses Kerbin/Mun and low stage numbers, so the
    ordering here matters. Stage 3 only ever occurs on the outbound leg (it is
    dropped for good once land() starts), and stage 1/2 at Kerbin only ever
    occurs on the return leg (the outbound leg never gets below stage 3 until
    it is at the Mun) -- that stage split is what keeps outbound and return
    states from colliding without needing extra bookkeeping.
    """
    if state.body == "Kerbin":
        if state.situation in ("landed", "splashed") and state.stage <= 1:
            return "recovered"
        if state.situation == "pre_launch" and state.stage == 6:
            return "launch"
        if state.mun_encounter and state.stage in (3, 4):
            return "coast"
        if state.periapsis > 70000 and state.eccentricity < 1 and state.stage in (3, 4):
            return "transfer"
        # 06.12.2026 (found on Minmus): a return can be slightly hyperbolic at
        # Kerbin (e = 1.02, periapsis 37.8 km); a pass through the air is a return too.
        if (state.situation not in ("landed", "splashed") and state.stage in (1, 2)
                and (state.eccentricity < 1 or state.periapsis < 70000)):
            return "reentry" if 20000 < state.periapsis < 45000 else "reentry_prep"
    if state.body == "Mun":
        if state.situation == "landed":
            return "landed"
        if state.stage == 3:
            if state.eccentricity >= 1:
                return "capture"
            if state.periapsis > 15000:
                return "land"
        if state.stage == 2:
            if state.eccentricity >= 1:
                return "return_coast"
            if state.periapsis > 10000:
                return "return_transfer"
            return "descent"
    raise FlightError("This flight state cannot be resumed automatically. "
                      "Check the status or explicitly load a checkpoint.")


def booster_separation_ready(solid_fuel: float, altitude: float, dynamic_pressure: float) -> bool:
    # Avoid the dense-air, high-load separation that destroyed the carrier.
    return solid_fuel < .1 and altitude >= 15000 and dynamic_pressure <= 8000


def liquid_propellant_mass(liquid_fuel: float, oxidizer: float) -> float:
    return max(0.0, min(liquid_fuel / .9, oxidizer / 1.1) * 10.0)


def rocket_delta_v(mass: float, propellant: float, isp: float = 345) -> float:
    if not (0 < propellant < mass) or isp <= 0:
        return 0.0
    return isp * G0 * math.log(mass / (mass - propellant))


def burn_duration(mass: float, thrust: float, isp: float, delta_v: float) -> float:
    if min(mass, thrust, isp) <= 0 or delta_v < 0:
        raise FlightError("Invalid engine data for the burn duration.")
    ve = isp * G0
    return mass * ve / thrust * (1 - math.exp(-delta_v / ve))


def capture_delta_v(mu: float, periapsis_radius: float, sma: float,
                    target_apoapsis_radius: float) -> float:
    if target_apoapsis_radius <= periapsis_radius:
        raise FlightError("Target apoapsis must be above the periapsis.")
    incoming = math.sqrt(mu * (2 / periapsis_radius - 1 / sma))
    target = math.sqrt(mu * (2 / periapsis_radius -
                             2 / (periapsis_radius + target_apoapsis_radius)))
    return target - incoming


def circularization_components(position, velocity, mu):
    """Node components (prograde, normal, radial-out) of the burn that turns the
    velocity into a horizontal circular one at this point.
    06.12.2026 (flight 3): the ascent is a vertical hop on Minmus (apoapsis
    20 km reached ~500 m up, ~3 m/s sideways). There "prograde" depends on
    seconds of timing; the node sat a few seconds early, prograde pointed ~20°
    up and the 145 m/s burn gave 39 x 1.7 km (below the terrain). The vector
    burn cancels the vertical part and does not care where prograde points."""
    r = math.sqrt(sum(c * c for c in position))
    up = [c / r for c in position]
    radial_speed = sum(a * b for a, b in zip(velocity, up))
    horizontal = [a - radial_speed * b for a, b in zip(velocity, up)]
    size = math.sqrt(sum(c * c for c in horizontal))
    if size < 1e-6:
        raise FlightError("No horizontal direction for the circularization.")
    circular = math.sqrt(mu / r)
    dv = [circular * h / size - c for h, c in zip(horizontal, velocity)]
    speed = math.sqrt(sum(c * c for c in velocity))
    pro = [c / speed for c in velocity]
    n = [position[1] * velocity[2] - position[2] * velocity[1],
         position[2] * velocity[0] - position[0] * velocity[2],
         position[0] * velocity[1] - position[1] * velocity[0]]
    n_size = math.sqrt(sum(c * c for c in n))
    nor = [c / n_size for c in n]
    rad = [pro[1] * nor[2] - pro[2] * nor[1], pro[2] * nor[0] - pro[0] * nor[2],
           pro[0] * nor[1] - pro[1] * nor[0]]          # radial out = prograde x normal
    component = lambda axis: sum(a * b for a, b in zip(dv, axis))
    return component(pro), component(nor), component(rad)


def circularize_delta_v(mu: float, radius: float, sma: float) -> float:
    """Prograde dv to circularize at the given point of an orbit with this sma."""
    if radius <= 0 or sma <= 0:
        raise FlightError("Invalid orbit data for circularization.")
    current = math.sqrt(mu * (2 / radius - 1 / sma))
    target = math.sqrt(mu / radius)
    return target - current


def return_score(periapsis, prograde, normal):
    """Kerbin pass near 35 km, as cheap as possible."""
    return abs(periapsis - 35000) + 2 * math.hypot(prograde, normal)


def compass_search(evaluate, start, steps, max_evals=500):
    """Derivative-free minimisation (copied from Dunabussard): try +-step on every axis, shrink when stuck.

    `steps` is a list of step sizes, each a number (all axes) or a tuple per axis.
    Returns (best point, best score, evaluations)."""
    best_x = tuple(float(x) for x in start)
    best = evaluate(best_x)
    evals = 1
    for step in steps:
        sizes = step if isinstance(step, (tuple, list)) else (step,) * len(best_x)
        improved = True
        while improved and evals < max_evals:
            improved = False
            for axis, size in enumerate(sizes):
                for sign in (1, -1):
                    if evals >= max_evals:
                        break
                    x = list(best_x)
                    x[axis] += sign * size
                    x = tuple(x)
                    score = evaluate(x)
                    evals += 1
                    if score < best:
                        best, best_x, improved = score, x, True
                        break
    return best_x, best, evals


def descent_command(altitude: float, velocity: tuple[float, float, float],
                    gravity: float, maximum_acceleration: float):
    """Velocity is BODY-relative, rotated into surface axes (up, north, east)."""
    if maximum_acceleration <= gravity:
        raise FlightError("Landing thrust is too weak to brake.")
    up, north, east = velocity
    high = descent_rate(maximum_acceleration, gravity, 4.4)
    low = descent_rate(maximum_acceleration, gravity, 1.6)
    target = -min(250.0, math.sqrt(high * max(0.0, altitude - 15)) + 1)
    # Brake early enough to allow for the two-second controller response lag.
    # The old 30-metre transition contacted at over 5 m/s in the offline model.
    if altitude < 500:
        target = -min(35.0, math.sqrt(low * max(0.0, altitude - 40)) + 1)
    if altitude < 80:
        target = -min(6.0, max(.7, (altitude - 5) * .08))
    vertical = max(0.0, gravity + (target - up) / 2)
    # Free fall with no vertical braking wanted: below 1 m/s the horizontal speed
    # is mostly noise whose sign keeps flipping. Chasing it swung the lander back
    # and forth for 80 s and drained ~20 EC (27.09.2026). Hold straight up instead.
    if vertical == 0 and math.hypot(north, east) < 1.0:
        return (1, 0, 0), 0.0
    limit = max(.3, vertical * .5)
    lateral = [max(-limit, min(limit, -x / 2)) for x in (north, east)]
    direction = (vertical, *lateral)
    acceleration = math.sqrt(sum(x * x for x in direction))
    return ((direction if acceleration > .05 else (1, 0, 0)),
            min(1.0, acceleration / maximum_acceleration))


def braking_start_safe(surface_altitude, horizontal_speed, acceleration, gravity,
                       align_seconds=35.0, margin=1500.0):
    """Enough height to align, kill the horizontal speed and stop the fall.
    06.12.2026 (fake-KSP test): the fixed 8 km rule refused landings from a
    legal 9 km periapsis over Minmus highlands although ~2 km are enough."""
    if acceleration <= gravity:
        return False
    fall = align_seconds + horizontal_speed / acceleration
    drop = gravity * fall ** 2 / 2
    stop = (gravity * fall) ** 2 / (2 * (acceleration - gravity))
    return surface_altitude > drop + stop + margin


def descent_rate(maximum_acceleration, gravity, nominal):
    """Speed-profile gain v^2 = rate * height: never more than ~60 % of what
    the engine can stop. 06.12.2026 (fake KSP): a TWR 1.8 lander on the Mun
    followed the fixed 4.4 profile and hit the ground at 79 m/s."""
    return min(nominal, 1.2 * (maximum_acceleration - gravity))


def rescue_command(altitude, velocity, gravity, maximum_acceleration):
    """Straight-down controller for the rescue, but first brake the sideways
    speed with all thrust the fall does not need. 06.12.2026 (fake KSP, Mun):
    alignment lost 2 s into the braking burn; descent_command pushes sideways
    with at most half its vertical demand and the lander hit the ground at
    ~500 m/s horizontal."""
    up, north, east = velocity
    horizontal = math.hypot(north, east)
    if horizontal < 20:
        return descent_command(altitude, velocity, gravity, maximum_acceleration)
    # Pure vertical demand: its throttle times the engine is the needed acceleration.
    _, vertical_throttle = descent_command(altitude, (up, 0.0, 0.0), gravity, maximum_acceleration)
    vertical = min(vertical_throttle * maximum_acceleration, maximum_acceleration)
    side = math.sqrt(max(0.0, maximum_acceleration ** 2 - vertical ** 2))
    direction = (vertical, -side * north / horizontal, -side * east / horizontal)
    return direction, 1.0


def surface_offset(latitude, longitude, north, east, radius):
    cosine = math.cos(math.radians(latitude))
    if abs(cosine) < .1:
        raise FlightError("Landing site search near the poles is not supported.")
    return (latitude + math.degrees(north / radius),
            (longitude + math.degrees(east / (radius * cosine)) + 180) % 360 - 180)


def surface_distance(latitude, longitude, target_latitude, target_longitude, radius):
    north = math.radians(target_latitude - latitude) * radius
    east = math.radians((target_longitude - longitude + 180) % 360 - 180) * radius * math.cos(math.radians(latitude))
    return north, east


def terrain_patch(height_at, latitude, longitude, radius):
    height = height_at(latitude, longitude)
    offsets = ((12, 0), (-12, 0), (0, 12), (0, -12),
               (12, 12), (12, -12), (-12, 12), (-12, -12))
    heights = [height_at(*surface_offset(latitude, longitude, n, e, radius))
               for n, e in offsets]
    north_gradient = (heights[0] - heights[1]) / 24
    east_gradient = (heights[2] - heights[3]) / 24
    slope = math.degrees(math.atan(math.hypot(north_gradient, east_gradient)))
    roughness = max(abs(h - height - n*north_gradient - e*east_gradient)
                    for h, (n, e) in zip(heights, offsets))
    if not all(math.isfinite(v) for v in (height, slope, roughness)):
        raise FlightError("Invalid terrain data.")
    return height, slope, roughness


def stable_ground(landed, horizontal_speed, vertical_speed, tilt, angular_speed):
    return (landed and all(math.isfinite(v) for v in
            (horizontal_speed, vertical_speed, tilt, angular_speed))
            and horizontal_speed < .15 and abs(vertical_speed) < .15
            and tilt < 10 and angular_speed < .03)


def divert_time_limit(gravity, base=180.0, mun_gravity=1.63):
    """Real seconds allowed to reach the chosen landing site; longer in weak
    gravity, at most 10 minutes. When it runs out the lander comes straight
    down (land()). 06.12.2026, found on Minmus: the abort switched the engine
    off ~800 m above the ground."""
    return min(600.0, base * max(1.0, mun_gravity / max(gravity, .05)))


def descent_rescue_possible(situation, available_thrust, same_vessel):
    """After an error in the descent: hand over to the straight-down controller
    instead of switching the engine off, unless nothing can be steered."""
    return same_vessel and available_thrust > 0 and situation in ("flying", "sub_orbital")


def guided_descent_command(altitude, velocity, gravity, maximum_acceleration,
                           north_distance, east_distance, divert):
    if maximum_acceleration <= gravity:
        raise FlightError("Landing thrust is too weak to brake.")
    up, north, east = velocity
    distance = math.hypot(north_distance, east_distance)
    if divert:
        vertical_target = max(-20, min(8, (800 - altitude) / 6))
    else:
        low = descent_rate(maximum_acceleration, gravity, 1.6)
        vertical_target = -min(35, math.sqrt(low * max(0, altitude - 40)) + 1)
        if altitude < 80:
            vertical_target = -min(6, max(.45, (altitude - 5) * .08))
    vertical = max(.3, gravity + (vertical_target - up) / 2)
    limit = vertical * (.35 if altitude > 80 else .12)
    if altitude > 80:
        # 06.12.2026 (found on Minmus, ported here): while hovering vertical ~ g,
        # so the sideways push was .35 g; the speed target distance/10 needed
        # more braking than that and the divert overshot. Offline simulation:
        # a 2.4 km site took 200 s on the Mun, over the 180 s limit.
        limit = max(limit, MIN_DIVERT_ACCELERATION)
    # Never faster than the sideways push can stop again before the site.
    speed_limit = min(20, distance / 10, math.sqrt(limit * distance))
    if not divert:
        speed_limit = min(speed_limit, 2 if altitude > 50 else .3)
    target_north = speed_limit * north_distance / distance if distance else 0
    target_east = speed_limit * east_distance / distance if distance else 0
    lateral = [(target_north - north) / 3, (target_east - east) / 3]
    size = math.hypot(*lateral)
    if size > limit:
        lateral = [value * limit / size for value in lateral]
    direction = (vertical, *lateral)
    throttle = min(1, math.sqrt(sum(v*v for v in direction)) / maximum_acceleration)
    return direction, throttle


@contextmanager
def flight_lock(path: Path):
    """Protect against two instances of THIS script; other autopilots must be off."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a+") as file:
        if os.name == "nt":
            import msvcrt  # Windows: lock the first byte of the lock file.
            file.seek(0)
            try:
                msvcrt.locking(file.fileno(), msvcrt.LK_NBLCK, 1)
            except OSError as exc:
                raise FlightError("Another Munfalke autopilot is already running.") from exc
            try:
                yield
            finally:
                file.seek(0)
                msvcrt.locking(file.fileno(), msvcrt.LK_UNLCK, 1)
            return
        import fcntl  # Linux/macOS.
        try:
            fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise FlightError("Another Munfalke autopilot is already running.") from exc
        try:
            yield
        finally:
            fcntl.flock(file, fcntl.LOCK_UN)


# Photo shoot (only with --fotoshooting): one UI-free screenshot per mission
# milestone. Checkpoint names end in "-<label>", see Mission.save().
CHECKPOINT_SHOTS = {"KerbinOrbit": "kerbin-orbit", "MunOrbit": "mun-orbit",
                    "MunAscent": "mun-ascent", "MunDeparture": "mun-departure"}
EVENT_SHOTS = {"transfer_plan": "transfer", "landed": "mun-landing",
               "recovered": "kerbin-landing"}
PHASE_SHOTS = {"launch": "launch", "land": "pre-landing", "reentry": "reentry"}


def screenshot_label(event: str, fields: dict) -> str | None:
    if event == "checkpoint":
        return CHECKPOINT_SHOTS.get(str(fields.get("name", "")).rsplit("-", 1)[-1])
    if event == "phase":
        return PHASE_SHOTS.get(fields.get("phase"))
    if event == "stage" and fields.get("old") == 1 and fields.get("new") == 0:
        return "parachute"
    return EVENT_SHOTS.get(event)


class Photographer:
    """Windows counterpart of screenshot_on_events.sh: F2 hides every UI including
    the kRPC window, F1 saves the picture, F2 restores the UI. Runs in its own
    thread so the flight control loop never waits for a photo."""

    def __init__(self, out_dir: Path, prefix: str):
        if os.name != "nt":
            raise FlightError("--photoshoot is Windows only; "
                              "on Linux use screenshot_on_events.sh.")
        import ctypes
        from ctypes import wintypes
        self.user32, self.wintypes, self.ctypes = ctypes.windll.user32, wintypes, ctypes
        self.window = self.user32.FindWindowW(None, "Kerbal Space Program")
        if not self.window:
            raise FlightError("KSP window for the photo shoot not found.")
        self.shot_dir = self._game_dir() / "Screenshots"
        self.out_dir, self.prefix, self.count = out_dir, prefix, 0
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.jobs: queue.Queue = queue.Queue()
        self.thread = threading.Thread(target=self._work, daemon=True)
        self.thread.start()

    def _game_dir(self) -> Path:
        ctypes, wintypes = self.ctypes, self.wintypes
        pid = wintypes.DWORD()
        self.user32.GetWindowThreadProcessId(self.window, ctypes.byref(pid))
        kernel32 = ctypes.windll.kernel32
        handle = kernel32.OpenProcess(0x1000, False, pid.value)  # QUERY_LIMITED_INFORMATION
        buffer, size = ctypes.create_unicode_buffer(1024), wintypes.DWORD(1024)
        try:
            if not kernel32.QueryFullProcessImageNameW(handle, 0, buffer, ctypes.byref(size)):
                raise FlightError("Cannot read the KSP program path for screenshots.")
        finally:
            kernel32.CloseHandle(handle)
        return Path(buffer.value).parent

    def request(self, label: str):
        self.jobs.put(label)

    def close(self, timeout=15.0):
        """Let the last photo (usually the Kerbin landing) finish before exit."""
        self.jobs.put(None)
        self.thread.join(timeout)

    def _key(self, vk):
        scan = self.user32.MapVirtualKeyW(vk, 0)
        self.user32.keybd_event(vk, scan, 0, 0)
        time.sleep(.05)
        self.user32.keybd_event(vk, scan, 2, 0)  # KEYEVENTF_KEYUP

    def _work(self):
        while (label := self.jobs.get()) is not None:
            try:
                self._shoot(label)
            except Exception as exc:  # A missed photo must never stop the flight.
                print(f"Screenshot {label} failed: {exc}", flush=True)

    def _shoot(self, label):
        if self.user32.GetForegroundWindow() != self.window:
            # Windows only hands focus to a process that just saw input: tap Alt.
            self.user32.keybd_event(0x12, 0, 0, 0)
            self.user32.SetForegroundWindow(self.window)
            self.user32.keybd_event(0x12, 0, 2, 0)
            time.sleep(.3)
        before = set(self.shot_dir.glob("*.png"))
        self._key(0x71)  # F2: hide UI
        time.sleep(.6)
        self._key(0x70)  # F1: screenshot
        time.sleep(1.0)
        self._key(0x71)  # F2: UI back
        deadline = time.monotonic() + 5
        new = []
        while not new and time.monotonic() < deadline:
            new = sorted(set(self.shot_dir.glob("*.png")) - before, key=lambda p: p.stat().st_mtime)
            time.sleep(.2)
        if not new:
            raise FlightError("KSP did not save a new picture.")
        self.count += 1
        target = self.out_dir / f"{self.prefix}-{self.count:02d}-{label}.png"
        shutil.copy2(new[-1], target)
        print(f"Screenshot: {target.name}", flush=True)


class Mission:
    def __init__(self, conn, log_path: Path | None = None):
        self.conn = conn
        self.sc = conn.space_center
        self.v = self.sc.active_vessel
        self.log_path = log_path
        self.last_report = 0.0
        self.last_stage = -math.inf
        self.session = datetime.now().strftime("%Y%m%d-%H%M%S")
        self.checkpoint_number = 0
        self.stay_seconds = 60.0
        self.photographer: Photographer | None = None
        if self.v.name not in VESSEL_PARTS:
            raise FlightError(f"Expected {' or '.join(VESSEL_PARTS)}, active vessel is {self.v.name!r}.")

    def emit(self, event, **fields):
        row = {"time": datetime.now(timezone.utc).isoformat(), "event": event, **fields}
        print(json.dumps(row, ensure_ascii=False), flush=True)
        if self.log_path:
            with self.log_path.open("a", encoding="utf-8") as file:
                file.write(json.dumps(row, ensure_ascii=False) + "\n")
        if self.photographer and (label := screenshot_label(event, fields)):
            self.photographer.request(label)

    @staticmethod
    def encounter(orbit, body_name="Mun"):
        for _ in range(6):
            if orbit is None:
                break
            if orbit.body.name == body_name:
                return orbit
            orbit = orbit.next_orbit
        return None

    def state(self):
        o = self.v.orbit
        return State(o.body.name, self.v.situation.name, self.v.control.current_stage,
                     o.periapsis_altitude, o.eccentricity,
                     o.body.name == "Kerbin" and self.encounter(o) is not None)

    def snapshot(self):
        v = self.v
        f = v.flight(v.orbit.body.reference_frame)
        return dict(vessel=v.name, body=v.orbit.body.name, situation=v.situation.name,
                    stage=v.control.current_stage, ut=self.sc.ut,
                    altitude=f.mean_altitude, altitude_agl=f.surface_altitude,
                    vertical_speed=f.vertical_speed, horizontal_speed=f.horizontal_speed,
                    apoapsis=v.orbit.apoapsis_altitude, periapsis=v.orbit.periapsis_altitude,
                    mass=v.mass, fuel=v.resources.amount("LiquidFuel"),
                    electricity=v.resources.amount("ElectricCharge"), throttle=v.control.throttle)

    def report(self, force=False):
        if force or time.monotonic() - self.last_report >= 5:
            self.emit("telemetry", **self.snapshot())
            self.last_report = time.monotonic()

    def guard(self, deadline=None, require_power=True):
        if self.sc.active_vessel != self.v:
            raise FlightError("Active vessel changed; autopilot stopped.")
        if deadline is not None and time.monotonic() > deadline:
            raise FlightError("Flight phase time limit exceeded.")
        if require_power and self.v.resources.amount("ElectricCharge") < 3:
            raise FlightError("Electric charge below 3 units.")

    def save(self, label):
        # 06.12.2026: "TargetAscent" was saved right after throttle = 0 with the
        # engine still burning; loading it started a burn. Wait for zero thrust.
        if self.v.control.throttle == 0:
            deadline = time.monotonic() + 3
            while getattr(self.v, "thrust", 0.0) > 1 and time.monotonic() < deadline:
                time.sleep(.1)
        self.checkpoint_number += 1
        name = f"Munfalke-auto-{self.session}-{self.checkpoint_number:02d}-{label}"
        self.sc.save(name)
        self.emit("checkpoint", name=name, **self.snapshot())

    def _activate_stage(self, expected):
        """One command, then acknowledge the new stage. No policy on which stage."""
        self.guard()
        if self.v.control.current_stage != expected:
            raise FlightError(f"Staging refused: expected {expected}, "
                              f"current {self.v.control.current_stage}.")
        if time.monotonic() - self.last_stage < 2:
            raise FlightError("Staging events too close together.")
        self.v.control.activate_next_stage()
        self.last_stage = time.monotonic()
        deadline = time.monotonic() + 6
        while self.v.control.current_stage == expected:
            self.guard(deadline)
            time.sleep(.1)
        time.sleep(1)
        if self.v.control.current_stage != expected - 1:
            raise FlightError("Unexpected extra staging; check autostage.")
        self.emit("stage", old=expected, new=expected - 1)

    def stage(self, expected):
        """Outbound/landing staging only: never drop stage 1 (capsule) or 0 (chute)."""
        if expected <= 2:
            raise FlightError(f"Staging refused: expected {expected}, "
                              f"current {self.v.control.current_stage}.")
        self._activate_stage(expected)

    def stage_resource(self, decouple_stage, resource):
        return sum(p.resources.amount(resource) for p in self.v.parts.all
                   if p.decouple_stage == decouple_stage)

    def reserve(self):
        detach = {4: 3, 3: 2, 2: 1}.get(self.v.control.current_stage)
        if detach is None:
            return 0.0
        prop = liquid_propellant_mass(self.stage_resource(detach, "LiquidFuel"),
                                      self.stage_resource(detach, "Oxidizer"))
        return rocket_delta_v(self.v.mass, prop, 320 if detach == 3 else 345)

    def align(self, reference_frame, direction, timeout=35):
        a = self.v.auto_pilot
        self.v.control.sas = False
        a.reference_frame = reference_frame
        a.target_direction = direction
        a.engaged = True  # kRPC 0.6: NOT the old engage() method.
        deadline = time.monotonic() + timeout
        while a.error > 3:
            self.guard(deadline)
            time.sleep(.1)

    def stop_warp(self, timeout=15):
        """A requested factor of zero is not an acknowledgement of actual 1x."""
        self.v.control.throttle = 0
        self.sc.rails_warp_factor = 0
        if self.sc.physics_warp_factor != 0:
            self.sc.physics_warp_factor = 0
        deadline = time.monotonic() + timeout
        stable_since = None
        while True:
            now = time.monotonic()
            rate = self.sc.warp_rate
            if math.isfinite(rate) and abs(rate - 1) < .01:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= .3:
                    return
            else:
                stable_since = None
            if now > deadline:
                raise FlightError("Time warp did not confirm 1x; maneuver not started.")
            time.sleep(.05)

    def warp(self, target_ut, expected_body, timeout=600):
        """Conservative polling, without slow full telemetry at high warp."""
        self.v.control.throttle = 0
        self.v.auto_pilot.engaged = False
        self.stop_warp()
        deadline = time.monotonic() + timeout
        cycle = .2
        next_report = time.monotonic()
        self.emit("warp_start", target_ut=target_ut, ut=self.sc.ut,
                  expected_body=expected_body)
        try:
            while True:
                tick = time.monotonic()
                self.guard(deadline)
                if self.v.orbit.body.name != expected_body:
                    break
                body = self.v.orbit.body
                if (body.has_atmosphere and
                        self.v.flight(body.reference_frame).mean_altitude
                        < body.atmosphere_depth + 1000):
                    raise FlightError("No rails warp inside the atmosphere.")
                ut = self.sc.ut
                remaining = target_ut - ut
                if remaining <= .5:
                    break
                factor = warp_factor_for(remaining, cycle)
                if self.sc.rails_warp_factor != factor:
                    self.sc.rails_warp_factor = factor
                rate = self.sc.warp_rate
                if tick >= next_report:
                    self.emit("warp_progress", ut=ut, remaining=remaining,
                              factor=factor, actual_rate=rate, cycle_seconds=cycle)
                    next_report = tick + 5
                time.sleep(.05)
                cycle = max(cycle, time.monotonic() - tick)
        finally:
            self.stop_warp()
            ut = self.sc.ut
            self.emit("warp_end", target_ut=target_ut, ut=ut,
                      overshoot=max(0.0, ut - target_ut), actual_rate=self.sc.warp_rate)

    def verify_parts(self, expected):
        actual = set(self.v.parts.all)
        if actual != expected:
            self.v.control.throttle = 0
            raise FlightError("Unexpected part loss after booster separation; flight stopped.")

    def launch(self):
        v = self.v
        if self.state().situation != "pre_launch" or v.control.current_stage != 6:
            raise FlightError("Launch only from the unchanged launch pad, stage 6.")
        if len(v.parts.all) != VESSEL_PARTS[v.name]:
            raise FlightError(f"Munfalke build: {len(v.parts.all)} parts present, "
                              f"{VESSEL_PARTS[v.name]} expected.")
        if len(v.parts.engines) != 9:
            raise FlightError(f"Munfalke build: {len(v.parts.engines)} engines present, 9 expected.")
        if v.crew_count != 1:
            raise FlightError(f"Munfalke crew: {v.crew_count} Kerbals in the capsule, 1 expected. "
                              "Assign a pilot in the VAB crew tab and roll out again.")
        if sum(p.name in ("radialDecoupler", "radialDecoupler2") for p in v.parts.all) != 2:
            raise FlightError("Expected two radial booster decouplers.")
        sepratrons = [p for p in v.parts.all if p.name == "sepMotor1"]
        if (len(sepratrons) != 4
                or any(p.stage != 4 or p.decouple_stage != 4
                       or p.resources.amount("SolidFuel") < 7.9 for p in sepratrons)):
            raise FlightError("Expected four full Sepratrons on the boosters in stage 4.")
        carrier_parts = set(p for p in v.parts.all if p.decouple_stage != 4)
        if (v.resources.amount("LiquidFuel") < 3500
                or v.resources.amount("Oxidizer") < 4280
                or v.resources.amount("SolidFuel") < 1630):
            raise FlightError("Launch tanks are not full.")
        self.save("PreLaunch")
        self.align(v.surface_reference_frame, (1, 0, 0))
        v.control.rcs = False
        v.control.throttle = 1
        self.stage(6)
        f = v.flight(v.orbit.body.reference_frame)
        deadline = time.monotonic() + 1100
        booster_done = core_done = False
        while v.orbit.periapsis_altitude < 80000:
            self.guard(deadline)
            stage = v.control.current_stage
            expected_stage = 3 if core_done else (4 if booster_done else 5)
            if stage != expected_stage:
                raise FlightError("External staging detected; flight stopped.")
            if (not booster_done and stage == 5
                    and booster_separation_ready(sum(p.resources.amount("SolidFuel") for p in v.parts.all
                                                if p.name == "solidBooster1-1"),
                                                 f.mean_altitude, f.dynamic_pressure)):
                booster_done = True  # Set BEFORE issuing the RPC; avoid duplicate commands.
                self.stage(5)
                self.verify_parts(carrier_parts)
            if booster_done and not core_done and v.control.current_stage == 4:
                if self.stage_resource(3, "LiquidFuel") < .2:
                    core_done = True
                    v.control.throttle = 0
                    self.stage(4)
            if booster_done and not core_done:
                self.verify_parts(carrier_parts)
            if v.control.current_stage not in (3, 4, 5):
                raise FlightError("Unexpected stage during ascent.")
            alt = f.mean_altitude
            vs = f.vertical_speed
            apo, tta = v.orbit.apoapsis_altitude, v.orbit.time_to_apoapsis
            if alt < 1000:
                pitch = 90
            elif alt < 10000:
                pitch = 90 - 45 * (alt - 1000) / 9000
            elif alt < 40000:
                pitch = 45 - 35 * (alt - 10000) / 30000
            else:
                pitch = max(-5, min(20, (45 - tta) * .7))
            # 26.09.2026: time_to_apoapsis is only meaningful on the way UP.
            # Once the vessel has coasted past its actual apoapsis without the
            # periapsis-raising burn finishing, KSP reports the time to the
            # NEXT lap's apoapsis instead -- nearly a full orbital period away
            # -- which satisfied "tta > 45" again and left the throttle stuck
            # at 0 while the vessel fell straight back toward the atmosphere
            # with an unsafe periapsis. vertical_speed has no such ambiguity:
            # only coast while genuinely still climbing with time to spare.
            coasting = apo > 100000 and vs > 0 and tta > 45
            throttle = 0 if coasting else 1
            if apo > 100000 and not coasting:
                pitch = max(-10, min(15, (20 - min(tta, 45)) * .6))
            v.auto_pilot.target_pitch_and_heading(pitch, 90)
            v.control.throttle = throttle
            if alt > 5000 and vs < -150:
                raise FlightError("Ascent failed: descending too fast.")
            self.report()
            time.sleep(.15)
        v.control.throttle = 0
        self.save("KerbinOrbit")

    def transfer(self):
        if self.v.orbit.periapsis_altitude <= 70000:
            raise FlightError("Transfer needs a safe Kerbin orbit.")
        if self.v.control.current_stage == 4:
            # Deliberate discard of the carrier IN ORBIT, not a flameout heuristic.
            self.v.control.throttle = 0
            self.save("PreCoreSeparation")
            self.stage(4)
        if self.v.control.current_stage != 3 or self.reserve() < 1300:
            raise FlightError("Not enough transfer reserve; check the ascent.")
        self.save("PreTransfer")
        self.sc.target_body = self.sc.bodies["Mun"]
        # 26.09.2026: a single node covering the whole ~900 m/s Mun transfer sweeps
        # enough orbital arc during the (necessarily long) burn that periapsis can
        # dip into the atmosphere even though burn() aborts safely before that
        # becomes dangerous (see burn()'s periapsis guard). Rather than just giving
        # up on a safe abort, replan and finish the transfer over several shorter
        # passes: each partial burn raises apoapsis, which makes the next pass's
        # remaining burn shorter and safer, converging quickly in practice.
        for attempt in range(4):
            node = self._plan_transfer_node()
            if self.burn(node):
                self.correct_course()
                return
            self.emit("transfer_retry", attempt=attempt + 1)
        raise FlightError("Transfer not safely completed after several partial burns.")

    def _plan_transfer_node(self):
        o = self.v.orbit
        mu, radius = o.body.gravitational_parameter, o.semi_major_axis
        moon_radius = self.sc.bodies["Mun"].orbit.semi_major_axis
        seed = math.sqrt(mu / radius) * (math.sqrt(2 * moon_radius / (radius + moon_radius)) - 1)
        period = o.period
        base = self.sc.ut + 480
        node = self.v.control.add_node(base, prograde=seed)
        best = None
        deadline = time.monotonic() + 180
        try:
            def evaluate(ut, prograde):
                nonlocal best
                self.guard(deadline)
                node.ut, node.prograde = ut, prograde
                time.sleep(.02)
                encounter = self.encounter(node.orbit)
                if encounter:
                    pe = encounter.periapsis_altitude
                    score = abs(pe - 40000) + 2 * prograde
                    if best is None or score < best[0]:
                        best = (score, ut, prograde, pe)
            for i in range(73):
                for extra in (0, 20, 40, 70, 100):
                    evaluate(base + period * i / 72, seed + extra)
            if best is None:
                raise FlightError("No Mun encounter found; no thrust applied.")
            for dt, dv in [(period / 72, 15), (period / 300, 4), (period / 1200, 1)]:
                center = best
                for ti in range(-4, 5):
                    for di in range(-4, 5):
                        evaluate(center[1] + ti * dt / 4, center[2] + di * dv / 4)
            node.ut, node.prograde = best[1:3]
            if not 20000 < best[3] < 100000:
                raise FlightError("Planned Mun pass is outside the safe altitude band.")
            self.emit("transfer_plan", delta_v=node.delta_v, mun_periapsis=best[3])
        except BaseException:
            node.remove()
            raise
        return node

    def burn(self, node, target_reached=None):
        v = self.v
        v.control.throttle = 0
        dv = node.delta_v
        if dv + 5 > self.reserve():
            raise FlightError(f"Maneuver {dv:.1f} m/s exceeds the stage reserve.")
        duration = burn_duration(v.mass, v.available_thrust, v.specific_impulse, dv)
        start = node.ut - duration / 2
        if start < self.sc.ut + 20:
            raise FlightError("Maneuver time too close or past; replan.")
        self.emit("burn_start", delta_v=dv, duration=duration)
        # 26.09.2026: a long warp can leave the vessel tumbling in whatever
        # orientation it happened to freeze in; 25 s wasn't always enough real
        # time left to turn all the way to the burn vector before the ignition
        # deadline below (observed: missed the Mun capture window entirely,
        # ending up on an uncaptured flyby). align()'s own timeout is 35 s, so
        # 90 s of lead time leaves real slack even for a near-180 deg turn.
        self.warp(start - 90, v.orbit.body.name)
        self.align(node.reference_frame, (0, 1, 0))
        # A late node is no longer the same trajectory. Never move ignition
        # to "now" and blindly execute the old burn after passing periapsis.
        now = self.sc.ut
        if now > start + 2:
            self.emit("maneuver_missed", planned_start=start, ut=now,
                      overshoot=now - start)
        check_burn_time(now, start)
        deadline = time.monotonic() + duration * 3 + 100
        while self.sc.ut < start:
            self.guard(deadline)
            time.sleep(.1)
        self.stop_warp()
        check_burn_time(self.sc.ut, start)
        self.emit("ignition_ready", planned_start=start, ut=self.sc.ut,
                  actual_rate=self.sc.warp_rate, alignment_error=v.auto_pilot.error)
        # 26.09.2026: a long, high-dv burn split around the node still sweeps a real
        # orbital arc, which can pull periapsis down toward/into the atmosphere even
        # though the impulsive node math looked safe (observed: TMI burn from an
        # 85 km Kerbin parking orbit grazed down to ~56 km at Mach 10). Abort the
        # burn early rather than complete it once periapsis crosses into that danger
        # zone; skip the check if periapsis was already unsafe before ignition (e.g.
        # a deliberate deorbit), since this guard is only meant to catch a burn
        # dragging a previously-safe orbit down, not to block an intentional one.
        body = v.orbit.body
        safe_periapsis = body.atmosphere_depth + 5000 if body.has_atmosphere else None
        if safe_periapsis is not None and v.orbit.periapsis_altitude < safe_periapsis:
            safe_periapsis = None
        minimum = node.remaining_delta_v
        cut_short = False
        try:
            while node.remaining_delta_v > .5:
                self.guard(deadline)
                remaining = node.remaining_delta_v
                # A small reentry correction can reach its actual orbital goal
                # before the ideal impulsive node is exhausted. Stop on measured
                # success instead of chasing the residual vector under thrust.
                if target_reached is not None and target_reached():
                    self.emit("burn_target_reached", remaining_delta_v=remaining,
                              periapsis=v.orbit.periapsis_altitude)
                    break
                if remaining > minimum + 3 and minimum < 10:
                    raise FlightError("Remaining delta-v rising again; thrust stopped, check the orbit.")
                minimum = min(minimum, remaining)
                if v.available_thrust < 1 or not any(e.active and e.has_fuel for e in v.parts.engines):
                    raise FlightError("Engine out of fuel; no automatic staging.")
                error = v.auto_pilot.error
                if not math.isfinite(error) or error > 10:
                    v.control.throttle = 0
                    self.emit("burn_alignment_lost", alignment_error=error,
                              remaining_delta_v=remaining, **self.snapshot())
                    raise FlightError("Alignment lost during the burn.")
                if safe_periapsis is not None and v.orbit.periapsis_altitude < safe_periapsis:
                    self.emit("burn_cut_short", periapsis=v.orbit.periapsis_altitude,
                              remaining_delta_v=remaining)
                    cut_short = True
                    break
                acceleration = v.available_thrust / v.mass
                v.control.throttle = min(1, max(.015, remaining / (acceleration * 2)))
                self.report()
                time.sleep(.08)
        finally:
            v.control.throttle = 0
        node.remove()
        if cut_short:
            return False
        self.save("PostBurn")
        return True

    def correct_course(self):
        encounter = self.encounter(self.v.orbit)
        if encounter and 25000 < encounter.periapsis_altitude < 100000:
            self.save("SafeMunCourse")
            return
        node = self.v.control.add_node(self.sc.ut + 360, prograde=0)
        best = None
        deadline = time.monotonic() + 120
        try:
            for step in (20, 5, 1, .2):
                center = (0, 0) if best is None else best[1:3]
                for i in range(-4, 5):
                    for j in range(-4, 5):
                        self.guard(deadline)
                        pro, radial = center[0] + i * step, center[1] + j * step
                        node.prograde, node.radial = pro, radial
                        time.sleep(.02)
                        encounter = self.encounter(node.orbit)
                        if encounter:
                            pe = encounter.periapsis_altitude
                            score = abs(pe - 40000) + 10 * math.hypot(pro, radial)
                            if best is None or score < best[0]:
                                best = (score, pro, radial, pe)
            if best is None or not 25000 < best[3] < 100000:
                raise FlightError("No safe course correction found.")
            node.prograde, node.radial = best[1:3]
            self.emit("course_correction", delta_v=node.delta_v, periapsis=best[3])
        except BaseException:
            node.remove()
            raise
        self.burn(node)
        encounter = self.encounter(self.v.orbit)
        if not encounter or not 20000 < encounter.periapsis_altitude < 120000:
            raise FlightError("Actual orbit after correction is not safe; no further warp.")
        self.save("SafeMunCourse")

    def coast(self):
        self.correct_course()
        transition = self.v.orbit.time_to_soi_change
        if not math.isfinite(transition) or transition <= 0:
            raise FlightError("No valid Mun SOI change.")
        self.warp(self.sc.ut + transition + 5, "Kerbin")
        if self.v.orbit.body.name != "Mun":
            raise FlightError("Mun sphere of influence not reached.")
        self.save("MunArrival")

    def capture(self):
        o = self.v.orbit
        if o.body.name != "Mun" or o.periapsis_altitude < 20000:
            raise FlightError("Mun arrival is not on a safe capture trajectory.")
        target_apoapsis = max(400000, o.periapsis_altitude + 50000)
        dv = capture_delta_v(o.body.gravitational_parameter, o.periapsis,
                             o.semi_major_axis, o.body.equatorial_radius + target_apoapsis)
        if dv >= 0:
            raise FlightError("No valid retrograde capture burn.")
        node = self.v.control.add_node(self.sc.ut + o.time_to_periapsis, prograde=dv)
        self.burn(node)
        if self.v.orbit.eccentricity >= 1 or self.v.orbit.periapsis_altitude < 15000:
            raise FlightError("No safe Mun orbit reached.")
        self.save("MunOrbit")

    def ground_status(self):
        v = self.v
        body = v.orbit.body
        f = v.flight(body.reference_frame)
        direction = v.direction(v.surface_reference_frame)
        tilt = math.degrees(math.acos(max(-1, min(1, direction[0]))))
        angular = math.sqrt(sum(x*x for x in v.angular_velocity(body.reference_frame)))
        return dict(landed=v.situation == self.sc.VesselSituation.landed,
                    horizontal_speed=f.horizontal_speed, vertical_speed=f.vertical_speed,
                    tilt=tilt, angular_speed=angular)

    def ground_hold(self):
        v = self.v
        v.control.throttle = 0
        v.auto_pilot.engaged = False
        v.control.pitch = v.control.yaw = v.control.roll = 0
        v.control.sas = True
        v.control.sas_mode = self.sc.SASMode.stability_assist

    def confirm_ground(self, timeout=30):
        self.ground_hold()
        deadline = time.monotonic() + timeout
        stable_since = None
        while True:
            self.guard(deadline)
            state = self.ground_status()
            if state['tilt'] > 15 or state['horizontal_speed'] > .6:
                self.emit("unsafe_ground", **state)
                raise FlightError("Lander is tipping or sliding; no automatic liftoff.")
            if stable_ground(**state):
                if stable_since is None:
                    stable_since = time.monotonic()
                if time.monotonic() - stable_since >= 8:
                    self.emit("ground_stable", **state)
                    return
            else:
                stable_since = None
            time.sleep(.2)

    def select_landing_site(self, latitude, longitude, body):
        radius = body.equatorial_radius
        fallback = []
        for ring in (0, 300, 600, 900, 1200, 1800, 2400):
            candidates = []
            for index in range(1 if ring == 0 else 12):
                angle = index * math.tau / 12
                north, east = ring * math.cos(angle), ring * math.sin(angle)
                lat, lon = surface_offset(latitude, longitude, north, east, radius)
                height, slope, roughness = terrain_patch(body.surface_height, lat, lon, radius)
                fallback.append((slope + roughness * 5, north, east))
                if slope < 6 and roughness < .35:
                    candidates.append((slope + roughness * 5, lat, lon, height, slope, roughness))
            if candidates:
                _, lat, lon, height, slope, roughness = min(candidates)
                self.emit("landing_site", latitude=lat, longitude=lon,
                          elevation=height, slope=slope, roughness=roughness, distance=ring)
                return lat, lon
        # 06.12.2026 (fake KSP, steep hills): raising here made the rescue land
        # straight down on a 51 deg slope. Walk downhill in slope from the least
        # steep spot seen (few evaluations: each one is 9 terrain queries).
        def score(x):
            if math.hypot(*x) > 2400:
                return math.inf
            lat, lon = surface_offset(latitude, longitude, *x, radius)
            _, slope, roughness = terrain_patch(body.surface_height, lat, lon, radius)
            return slope + roughness * 5
        _, north, east = min(fallback)
        (north, east), _, _ = compass_search(score, (north, east), (100, 40, 15, 5), max_evals=100)
        lat, lon = surface_offset(latitude, longitude, north, east, radius)
        height, slope, roughness = terrain_patch(body.surface_height, lat, lon, radius)
        ring = math.hypot(north, east)
        if slope > 25:
            raise FlightError("No landing site under 25 deg slope within 2.4 km.")
        self.emit("landing_site", latitude=lat, longitude=lon, elevation=height, slope=slope,
                  roughness=roughness, distance=ring, compromise=True)
        return lat, lon

    def land(self, resume_descent=False):
        v, b = self.v, self.v.orbit.body
        if b.name != "Mun" or v.control.current_stage not in (2, 3):
            raise FlightError("Landing needs the Munfalke lander at the Mun.")
        if not resume_descent:
            self.save("PreLanding")
            o = v.orbit
            if not 15000 < o.periapsis_altitude < 100000:
                raise FlightError("Landing only from an orbit with 15-100 km periapsis.")
            # The flown trajectory started braking just after periapsis near 40 km.
            if v.flight().mean_altitude > o.periapsis_altitude + 10000:
                self.warp(self.sc.ut + o.time_to_periapsis, "Mun")
            if v.control.current_stage == 3:
                v.control.throttle = 0
                self.stage(3)
        if v.control.current_stage != 2 or len(v.parts.legs) != 4:
            raise FlightError("Landing stage or landing legs missing.")
        if not resume_descent and self.reserve() < 1500:
            raise FlightError("Landing stage has less than 1500 m/s reserve.")
        f = v.flight(b.reference_frame)
        try:
            self._descend()
        except FlightError as exc:
            if not descent_rescue_possible(v.situation.name, v.available_thrust,
                                           self.sc.active_vessel == v):
                v.control.throttle = 0  # still in orbit: stop here, not only in shutdown()
                raise
            self.emit("descent_rescue", reason=str(exc), **self.snapshot())
            self.emergency_descent()
        v.control.throttle = 0
        # KSP's LANDED flag can remain true while a craft slides downhill.
        # Release the flight controller and require genuine stable contact.
        self.confirm_ground()
        self.save("MunLanding")
        self.emit("landed", latitude=f.latitude, longitude=f.longitude,
                  remaining_delta_v=self.reserve(), **self.snapshot())

    def _descend(self):
        """Braking burn and guided descent to the chosen site."""
        v, b = self.v, self.v.orbit.body
        for leg in v.parts.legs:
            leg.deployed = True
        f = v.flight(b.reference_frame)
        if f.horizontal_speed > 50:
            if not braking_start_safe(f.surface_altitude, f.horizontal_speed,
                                      v.available_thrust / v.mass,
                                      b.gravitational_parameter / (b.equatorial_radius + f.mean_altitude) ** 2):
                raise FlightError("Too low to start the horizontal braking burn.")
            self.align(v.surface_velocity_reference_frame, (0, -1, 0))
            deadline = time.monotonic() + 200
            while f.speed > 45:
                self.guard(deadline)
                if braking_handover(f.surface_altitude, f.vertical_speed):
                    self.emit("braking_handover", altitude=f.surface_altitude,
                              vertical_speed=f.vertical_speed, speed=f.speed)
                    break
                if v.available_thrust < 1:
                    raise FlightError("Landing engine produces no thrust.")
                if v.auto_pilot.error > 10:
                    raise FlightError("Bremsausrichtung verloren.")
                v.control.throttle = 1
                self.report()
                time.sleep(.1)
        v.control.throttle = 0
        a = v.auto_pilot
        v.control.sas = False
        a.reference_frame = v.surface_reference_frame
        a.target_direction = (1, 0, 0)
        a.engaged = True
        deadline = time.monotonic() + 1200
        site = None
        divert = False
        divert_deadline = None
        while v.situation != self.sc.VesselSituation.landed:
            self.guard(deadline)
            # The surface reference frame moves WITH the vessel. Direct velocity
            # in that frame is zero. Rotate body-relative velocity instead.
            velocity = self.sc.transform_direction(v.velocity(b.reference_frame),
                                                    b.reference_frame, v.surface_reference_frame)
            gravity = b.gravitational_parameter / (b.equatorial_radius + f.mean_altitude) ** 2
            altitude = f.surface_altitude
            if site is None and altitude < 3000:
                site = self.select_landing_site(f.latitude, f.longitude, b)
                divert = True
                divert_deadline = time.monotonic() + divert_time_limit(gravity)
            if site is not None:
                north, east = surface_distance(f.latitude, f.longitude, *site,
                                              b.equatorial_radius + f.elevation)
                if divert and math.hypot(north, east) < 8 and math.hypot(*velocity[1:]) < .3 and abs(velocity[0]) < 2:
                    divert = False
                    self.emit("landing_site_acquired", distance=math.hypot(north, east))
                if divert and time.monotonic() > divert_deadline:
                    # Never leave a descent: land straight down from here.
                    divert = False
                    site = (f.latitude, f.longitude)
                    north, east = 0.0, 0.0
                    self.emit("divert_given_up", altitude=altitude)
                direction, throttle = guided_descent_command(
                    altitude, velocity, gravity, v.available_thrust / v.mass, north, east, divert)
            else:
                direction, throttle = descent_command(altitude, velocity, gravity,
                                                       v.available_thrust / v.mass)
            a.target_direction = direction
            if a.error > 20 and f.surface_altitude > 1000:
                throttle = min(.1, throttle)
            v.control.throttle = throttle
            self.report()
            time.sleep(.1)

    def emergency_descent(self):
        """Straight down with the touchdown controller, no time limits, no site,
        no power rule: only a changed vessel or missing thrust stops it.
        06.12.2026 (found on Minmus): every FlightError in the descent switched
        the engine off; a descent is never left uncontrolled."""
        v, b = self.v, self.v.orbit.body
        f = v.flight(b.reference_frame)
        a = v.auto_pilot
        v.control.sas = False
        a.reference_frame = v.surface_reference_frame
        a.target_direction = (1, 0, 0)
        a.engaged = True
        while v.situation != self.sc.VesselSituation.landed:
            if self.sc.active_vessel != v:
                raise FlightError("Active vessel changed; autopilot stopped.")
            velocity = self.sc.transform_direction(v.velocity(b.reference_frame),
                                                    b.reference_frame, v.surface_reference_frame)
            gravity = b.gravitational_parameter / (b.equatorial_radius + f.mean_altitude) ** 2
            direction, throttle = rescue_command(f.surface_altitude, velocity, gravity,
                                                 v.available_thrust / v.mass)
            a.target_direction = direction
            v.control.throttle = throttle
            self.report()
            time.sleep(.1)

    def surface_stay(self, seconds):
        """Rest on the Mun before lifting off (26./27.09.2026: stay a bit longer
        to look around and take screenshots). Real seconds, no warp."""
        if seconds <= 0:
            return
        v = self.v
        v.control.throttle = 0
        self.ground_hold()
        self.emit("surface_stay", seconds=seconds, **self.snapshot())
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            state = self.ground_status()
            if not stable_ground(**state):
                self.emit("unsafe_ground", **state)
                raise FlightError("Lander no longer stable during the surface stay; no liftoff.")
            self.report()
            time.sleep(1)

    def ignite_ascent(self):
        """Align after liftoff: legs prevent vertical alignment on sloped ground."""
        v = self.v
        v.control.throttle = 0
        state = self.ground_status()
        if not stable_ground(**state) or state['tilt'] > 8:
            raise FlightError("Not standing stable within 8° for liftoff; throttle stays off.")
        v.control.sas = False
        v.control.rcs = False
        a = v.auto_pilot
        a.reference_frame = v.surface_reference_frame
        a.target_direction = (1, 0, 0)
        a.engaged = True
        # Do not wait for <3° while resting on the legs. The stable-ground and
        # tilt checks above gate ignition; vertical guidance acts during liftoff.
        self.emit("ascent_ignition", **state)
        v.control.throttle = 1

    def ascend(self):
        """Lift the lander (stage 2, same engine as the landing) back to a low,
        near-circular Mun orbit. Never stages further -- capsule separation only
        happens at Kerbin, in separate_capsule()."""
        v, b = self.v, self.v.orbit.body
        if b.name != "Mun" or v.situation != self.sc.VesselSituation.landed:
            raise FlightError("Ascent needs a landed Munfalke landing stage on the Mun.")
        if v.control.current_stage != 2 or len(v.parts.legs) != 4:
            raise FlightError("Landing stage or legs missing for the ascent.")
        if self.reserve() < 700:
            raise FlightError("Landing stage has less than 700 m/s reserve for the ascent.")
        self.confirm_ground()
        if not any(e.active and e.has_fuel for e in v.parts.engines) or v.available_thrust < 1:
            raise FlightError("No active, fueled landing engine with thrust; liftoff blocked.")
        self.save("PreMunLiftoff")
        self.ignite_ascent()
        f = v.flight(b.reference_frame)
        target_apoapsis = 20000.0
        deadline = time.monotonic() + 600
        while v.orbit.apoapsis_altitude < target_apoapsis or v.situation == self.sc.VesselSituation.landed:
            self.guard(deadline)
            if v.available_thrust < 1 or not any(e.active and e.has_fuel for e in v.parts.engines):
                raise FlightError("Engine out of fuel during the Mun ascent.")
            alt = f.surface_altitude
            # Airless body: no gravity turn needed for drag, just a gentle pitchover
            # once clear of local terrain so the burn also builds orbital speed.
            pitch = 90 if alt < 3000 else max(5, 90 - (alt - 3000) / 150)
            v.auto_pilot.target_pitch_and_heading(pitch, 90)
            self.report()
            time.sleep(.15)
        v.control.throttle = 0
        self.save("MunAscent")
        for attempt in range(3):
            self.circularize_at_apoapsis()
            o = v.orbit
            if o.eccentricity < 1 and o.periapsis_altitude >= 10000:
                break
            # 06.12.2026 (found on Minmus): stopping here can leave the crew on an
            # impact course. Circularize again at the next apoapsis.
            self.emit("ascent_orbit_fix", attempt=attempt + 1, periapsis=o.periapsis_altitude,
                      apoapsis=o.apoapsis_altitude)
        else:
            raise FlightError("No safe Mun orbit reached after the ascent.")
        self.save("MunOrbitReturn")

    def circularize_at_apoapsis(self):
        v = self.v
        o = v.orbit
        if o.eccentricity >= 1 or o.time_to_apoapsis < 130:
            raise FlightError("No apoapsis ahead for the circularization.")
        when = self.sc.ut + o.time_to_apoapsis
        frame = o.body.non_rotating_reference_frame
        position = o.position_at(when, frame)
        after, before = o.position_at(when + .5, frame), o.position_at(when - .5, frame)
        velocity = tuple(a - b for a, b in zip(after, before))
        prograde, normal, radial = circularization_components(position, velocity,
                                                               o.body.gravitational_parameter)
        node = v.control.add_node(when, prograde=prograde, normal=normal, radial=radial)
        self.emit("circularization_plan", prograde=prograde, normal=normal, radial=radial,
                  delta_v=node.delta_v)
        if not self.burn(node):
            raise FlightError("Circularization after the ascent aborted.")

    def return_transfer(self):
        if self.v.orbit.body.name != "Mun" or self.v.orbit.eccentricity >= 1:
            raise FlightError("Return transfer needs a safe Mun orbit.")
        if self.v.control.current_stage != 2 or self.reserve() < 500:
            raise FlightError("Not enough return reserve; check the ascent.")
        self.save("PreReturnTransfer")
        self.sc.target_body = self.sc.bodies["Kerbin"]
        for attempt in range(4):
            node = self._plan_return_node()
            if self.burn(node):
                self.save("MunDeparture")
                return
            self.emit("return_retry", attempt=attempt + 1)
        raise FlightError("Return transfer not safely completed after several partial burns.")

    def _plan_return_node(self):
        """Aim only for SOME safe Kerbin encounter here; reentry_prep() refines
        the periapsis into the tight reentry band once closer to Kerbin, the
        same two-stage approach transfer()/correct_course() use outbound.
        06.12.2026 (found on Minmus): after an ascent eastwards from 56.6 deg N
        the parking orbit was inclined 56.7 deg; prograde-only burns could not get
        below 8,400 km at Kerbin. Then a normal component is searched too."""
        o = self.v.orbit
        period = o.period
        base = self.sc.ut + 60
        node = self.v.control.add_node(base, prograde=200)
        best = None
        deadline = time.monotonic() + 300
        try:
            def evaluate(x):
                nonlocal best
                ut, prograde, normal = x
                self.guard(deadline)
                if ut < base or prograde < 0:
                    return math.inf
                node.ut, node.prograde, node.normal = ut, prograde, normal
                time.sleep(.02)
                encounter = self.encounter(node.orbit, "Kerbin")
                if not encounter:
                    return math.inf
                pe = encounter.periapsis_altitude
                score = return_score(pe, prograde, normal)
                if best is None or score < best[0]:
                    best = (score, ut, prograde, normal, pe)
                return score
            for i in range(37):
                for extra in (0, 50, 100, 150, 250):
                    evaluate((base + period * i / 36, 200 + extra, 0.0))
            if best is None:
                raise FlightError("No Kerbin return trajectory found; no thrust applied.")
            # Prograde only first (the cheap, usual case: Munfalke ~300 m/s).
            # 06.12.2026: searching the normal grid before this refinement left a
            # Mun return at 552 m/s (normal 50) instead of a prograde-only plan.
            steps = [(period / 72, 15, 0), (period / 300, 4, 0), (period / 1200, 1, 0)]
            compass_search(evaluate, best[1:4], steps, max_evals=300)
            if not 20000 < best[4] < 500000:
                self.emit("return_search_normal", best_periapsis=best[4],
                          inclination=math.degrees(o.inclination))
                for i in range(37):
                    for prograde in (300, 380, 460, 550):
                        for normal in (-200, -150, -100, -50, 50, 100, 150, 200):
                            evaluate((base + period * i / 36, prograde, normal))
                compass_search(evaluate, best[1:4],
                               [(period / 72, 15, 15), (period / 300, 4, 4), (period / 1200, 1, 1)],
                               max_evals=400)
            node.ut, node.prograde, node.normal = best[1:4]
            if not 20000 < best[4] < 500000:
                raise FlightError("Planned Kerbin pass is outside the safe altitude band.")
            self.emit("return_plan", delta_v=node.delta_v, kerbin_periapsis=best[4],
                      normal=best[3])
        except BaseException:
            node.remove()
            raise
        return node

    def return_coast(self):
        transition = self.v.orbit.time_to_soi_change
        if not math.isfinite(transition) or transition <= 0:
            raise FlightError("No valid Kerbin SOI change.")
        self.warp(self.sc.ut + transition + 5, "Mun")
        if self.v.orbit.body.name != "Kerbin":
            raise FlightError("Kerbin sphere of influence not reached.")
        self.save("KerbinArrival")

    def reentry_prep(self):
        encounter = self.encounter(self.v.orbit, "Kerbin")
        if encounter and 20000 < encounter.periapsis_altitude < 45000:
            self.save("SafeKerbinCourse")
            return
        node = self.v.control.add_node(self.sc.ut + 360, prograde=0)
        best = None
        deadline = time.monotonic() + 120
        try:
            for step in (20, 5, 1, .2):
                center = (0, 0) if best is None else best[1:3]
                for i in range(-4, 5):
                    for j in range(-4, 5):
                        self.guard(deadline)
                        pro, radial = center[0] + i * step, center[1] + j * step
                        node.prograde, node.radial = pro, radial
                        time.sleep(.02)
                        encounter = self.encounter(node.orbit, "Kerbin")
                        if encounter:
                            pe = encounter.periapsis_altitude
                            score = abs(pe - 32000) + 10 * math.hypot(pro, radial)
                            if best is None or score < best[0]:
                                best = (score, pro, radial, pe)
            if best is None or not 20000 < best[3] < 45000:
                raise FlightError("No safe Kerbin reentry trajectory found.")
            node.prograde, node.radial = best[1:3]
            self.emit("reentry_correction", delta_v=node.delta_v, periapsis=best[3])
        except BaseException:
            node.remove()
            raise
        self.burn(node, target_reached=lambda: reentry_target_reached(
            self.v.orbit.body.name, self.v.orbit.periapsis_altitude))
        encounter = self.encounter(self.v.orbit, "Kerbin")
        if not encounter or not 15000 < encounter.periapsis_altitude < 60000:
            raise FlightError("Actual orbit after correction is not safe; no further warp.")
        self.save("SafeKerbinCourse")

    def separate_capsule(self):
        """Drop the spent Mun lander; only the capsule/heat shield returns.
        Deliberately bypasses stage()'s "never below 2" guard -- this is the
        one place in the mission where dropping stage 2 is correct."""
        v = self.v
        if v.orbit.body.name != "Kerbin" or v.control.current_stage != 2:
            raise FlightError("Capsule separation only on Kerbin return from stage 2.")
        if not 15000 < v.orbit.periapsis_altitude < 100000:
            raise FlightError("Capsule separation only with a safe Kerbin periapsis (15-100 km).")
        v.control.throttle = 0
        v.auto_pilot.engaged = False
        self.save("PreCapsuleSeparation")
        self._activate_stage(2)

    def arm_parachute(self):
        """Deliberately bypasses stage()'s guard the same way; only valid low
        and slow enough in the atmosphere for a stock chute to survive opening."""
        v = self.v
        if v.control.current_stage != 1:
            raise FlightError("Parachute arming only from stage 1.")
        f = v.flight(v.orbit.body.reference_frame)
        if f.surface_altitude > 9000 or f.mach > 1.5:
            raise FlightError("Too high/fast to arm the parachute.")
        self._activate_stage(1)

    def reentry(self):
        v, b = self.v, self.v.orbit.body
        if b.name != "Kerbin":
            raise FlightError("Reentry needs Kerbin as the body.")
        o = v.orbit
        if not 20000 < o.periapsis_altitude < 45000:
            raise FlightError("Periapsis outside the safe reentry window (20-45 km).")
        # 26.09.2026: hold retrograde from here on -- BEFORE separating the capsule
        # and BEFORE the long coast to periapsis, not just right before the final
        # descent loop. Two Kerbals were lost when a mid-sequence abort (a warp()
        # safety trip) left the freshly-separated capsule with no attitude hold at
        # all while it kept falling in real time, heat shield not forward, with no
        # parachute armed either. sas=True alone only freezes whatever attitude it
        # last had; sas_mode has to be set explicitly to actually turn it.
        v.auto_pilot.engaged = False
        v.control.rcs = False
        v.control.sas = True
        v.control.sas_mode = self.sc.SASMode.retrograde
        if v.control.current_stage == 2:
            self.separate_capsule()
        if v.control.current_stage != 1:
            raise FlightError("Expected the return capsule in stage 1 before reentry.")
        # Re-assert: separation can reset SAS mode on the newly split-off vessel.
        v.control.sas = True
        v.control.sas_mode = self.sc.SASMode.retrograde
        ttp = v.orbit.time_to_periapsis
        if ttp > 90:
            # A refused/aborted warp here (already low, already close, a
            # transient reading) is not fatal for reentry() the way it is for
            # an outbound burn: we were heading into the atmosphere anyway, so
            # just fall through into real-time monitoring instead of losing
            # the capsule to an uncaught exception with SAS never re-checked.
            try:
                self.warp(self.sc.ut + ttp - 90, "Kerbin")
            except FlightError as exc:
                self.emit("reentry_warp_skipped", reason=str(exc))
        v.control.sas = True
        v.control.sas_mode = self.sc.SASMode.retrograde
        # 26.09.2026: a shallow-enough entry does not always capture/land on the
        # first pass -- it can skip back out to a much smaller apoapsis (seen:
        # 238 km after the first atmospheric brush) and need another orbit or
        # two to bleed off the rest. The capsule is safe and passive while
        # coasting, so give this real patience instead of the tight budget a
        # single-pass, actively-thrusting phase would need.
        deadline = time.monotonic() + 10800
        f = v.flight(b.reference_frame)
        landed_states = {self.sc.VesselSituation.landed, self.sc.VesselSituation.splashed}
        low_power_reported = False
        while v.situation not in landed_states:
            # A passive capsule falling into the atmosphere must not abort for low
            # power: an abort here would skip arming the parachute (06.12.2026).
            self.guard(deadline, require_power=False)
            if not low_power_reported and v.resources.amount("ElectricCharge") < 3:
                low_power_reported = True
                self.emit("low_power_reentry", electricity=v.resources.amount("ElectricCharge"))
            # Climbed back out after a first, incomplete atmospheric pass: warp
            # the rest of that climb-and-fall-back away instead of monitoring it
            # in real time, same safe/non-fatal warp as the approach above.
            if (v.control.current_stage == 1 and b.has_atmosphere
                    and f.mean_altitude > b.atmosphere_depth + 5000
                    and v.orbit.time_to_periapsis > 60):
                try:
                    self.warp(self.sc.ut + v.orbit.time_to_periapsis - 60, "Kerbin")
                except FlightError as exc:
                    self.emit("reentry_warp_skipped", reason=str(exc))
            if v.control.current_stage == 1 and f.surface_altitude < 9000 and f.mach < 1.5:
                self.arm_parachute()
            self.report()
            time.sleep(.2)
        self.save("KerbinLanding")
        self.emit("recovered", latitude=f.latitude, longitude=f.longitude,
                  remaining_delta_v=self.reserve(), **self.snapshot())

    def run(self, goal):
        if self.v.control.nodes:
            raise FlightError("Check/remove existing maneuver nodes first. "
                              "They are never silently overwritten.")
        self.sc.rails_warp_factor = self.sc.physics_warp_factor = 0
        self.v.control.throttle = 0
        for _ in range(14):
            phase = mission_phase(self.state())
            self.emit("phase", phase=phase)
            if phase == "recovered":
                self.report(force=True)
                return
            if phase == "landed":
                if goal != "return":
                    self.report(force=True)
                    return
                self.surface_stay(self.stay_seconds)
                self.ascend()
            elif phase == "launch":
                self.launch()
            elif phase == "transfer":
                self.transfer()
            elif phase == "coast":
                self.coast()
            elif phase == "capture":
                self.capture()
            elif phase == "land":
                if goal == "orbit":
                    self.report(force=True)
                    return
                self.land()
                if goal != "return":
                    return
            elif phase == "descent":
                if goal == "orbit":
                    raise FlightError("Already descending; goal orbit is not supported here.")
                self.land(resume_descent=True)
                if goal != "return":
                    return
            elif phase == "return_transfer":
                self.return_transfer()
            elif phase == "return_coast":
                self.return_coast()
            elif phase == "reentry_prep":
                self.reentry_prep()
            elif phase == "reentry":
                self.reentry()
                return
        raise FlightError("Too many phase changes; mission stopped.")

    def stop_sas(self, mode):
        self.v.control.sas = True
        if not self.v.control.sas:
            self.emit("sas_unavailable", reason="SAS unavailable; throttle and time warp are off.")
            return
        try:
            self.v.control.sas_mode = mode
        except Exception as exc:
            self.emit("sas_mode_unavailable", reason=str(exc).splitlines()[0])
            # Retain attitude hold if a more advanced mode is unavailable.
            self.v.control.sas_mode = self.sc.SASMode.stability_assist

    def arm_chute_on_abort(self):
        v = self.v
        if should_arm_chute_on_abort(v.orbit.body.name, v.control.current_stage,
                                     v.situation.name):
            v.control.activate_next_stage()
            self.emit("parachute_armed_on_abort")

    def stop(self):
        # Best effort only: an unavailable server cannot accept a throttle cutoff.
        # 26.09.2026: sas=True alone just freezes whatever attitude the vessel had
        # -- after an abort mid-return-leg that can mean tumbling, heat-shield-away,
        # toward Kerbin with nothing correcting it. Two Kerbals were lost this way
        # when a mission aborted after capsule separation and nothing held the
        # capsule retrograde while it kept falling in real time. Hold retrograde
        # in flight; on the ground use stability assist to avoid a ground turn.
        try:
            ground = self.v.situation.name in ("landed", "splashed", "pre_launch")
        except Exception:
            ground = False
        mode = self.sc.SASMode.stability_assist if ground else self.sc.SASMode.retrograde
        for action in (lambda: setattr(self.v.control, "throttle", 0),
                       lambda: setattr(self.sc, "rails_warp_factor", 0),
                       lambda: setattr(self.sc, "physics_warp_factor", 0),
                       lambda: setattr(self.v.auto_pilot, "engaged", False),
                       lambda: self.stop_sas(mode),
                       self.arm_chute_on_abort):
            try:
                action()
            except Exception as exc:
                print(f"Shutdown not confirmed: {exc}", flush=True)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true", help="actually fly the vessel")
    parser.add_argument("--goal", choices=("orbit", "land", "return"), default="orbit",
                        help="orbit: Mun orbit (default); land: experimental landing; "
                             "return: landing plus flight back to a Kerbin landing (experimental)")
    parser.add_argument("--address", default="127.0.0.1")
    parser.add_argument("--rpc-port", type=int, default=50000)
    parser.add_argument("--stream-port", type=int, default=50001)
    parser.add_argument("--load-checkpoint", help="explicitly load this KSP save first")
    parser.add_argument("--surface-stay", type=float, default=60.0,
                        help="real-time seconds to wait on the Mun before liftoff (default 60)")
    parser.add_argument("--photoshoot", "--fotoshooting", dest="fotoshooting", action="store_true",
                        help="UI-free screenshot at every milestone (Windows only); "
                             "pictures in munfalke/screenshots/")
    args = parser.parse_args(argv)
    if args.load_checkpoint and not args.execute:
        parser.error("--load-checkpoint needs --execute; the default mode is read-only.")
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        client_version = importlib.metadata.version("krpc")
    except importlib.metadata.PackageNotFoundError as exc:
        raise FlightError("kRPC is missing in this Python environment: "
                          "python -m pip install -r requirements.txt") from exc
    if client_version != "0.6.0":
        raise FlightError("Python client 0.6.0 required: python -m pip install -r requirements.txt")
    with socket.create_connection((args.address, args.rpc_port), timeout=3):
        pass
    import krpc
    conn = krpc.connect(name="Munfalke Autoflight" if args.execute else "Munfalke Status",
                        address=args.address, rpc_port=args.rpc_port, stream_port=args.stream_port)
    try:
        if conn.krpc.get_status().version != "0.6.0":
            raise FlightError("This script needs kRPC server 0.6.0.")
        if not args.execute:
            mission = Mission(conn)
            mission.report(force=True)
            try:
                mission.emit("detected_phase", phase=mission_phase(mission.state()))
            except FlightError as exc:
                mission.emit("unsupported_state", reason=str(exc))
            return 0
        with flight_lock(ROOT / "logs/munfalke-autoflight.lock"):
            if args.load_checkpoint:
                conn.space_center.load(args.load_checkpoint)
                time.sleep(3)
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
            mission = Mission(conn, ROOT / f"logs/munfalke-autoflight-{stamp}.jsonl")
            mission.stay_seconds = args.surface_stay
            if args.fotoshooting:
                mission.photographer = Photographer(ROOT / "screenshots",
                                                    f"munfalke-autoflight-{stamp}")
            try:
                mission.run(args.goal)
            finally:
                mission.stop()
                if mission.photographer:
                    mission.photographer.close()
    finally:
        conn.close()
    return 0


if __name__ == "__main__":
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("Autopilot interrupted; shutdown was attempted.")
        raise SystemExit(130)
    except (FlightError, OSError) as exc:
        print(f"Not started / stopped: {exc}")
        raise SystemExit(1)
