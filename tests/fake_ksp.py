"""A small fake of KSP + kRPC for offline flight tests of the landing code.

The real Mission methods run unchanged against it: the fake offers the parts
of the kRPC interface the landing uses (vessel, flight, orbit, auto pilot,
control, frames, terrain) and simulates a point-mass lander around a
spherical, non-rotating body. Time is simulated too: time.sleep() advances the
physics, time.monotonic() returns simulated seconds (see `simulated_time`).

Simplifications (chosen to be pessimistic where it matters):
- the attitude turns towards the autopilot target at a fixed rate (default
  20 deg/s), so pointing lags like a small reaction wheel;
- thrust acts exactly along the pointing direction, fuel flow from Isp;
- touchdown = surface altitude reaches 0; crash above 6 m/s down or 3 m/s
  sideways; after touchdown the lander rests tilted like the local slope;
- no rotation of the body;
- atmosphere (Duna, optional): drag = 1/2 * K(h) * v^2 with one calibrated
  K(h) = rho*Cd*A for the whole craft (fitted to Dunabussard flight 4), times
  `chute_factor` once the parachute is fully open (below its deployAltitude);
- aerodynamic attitude (optional `aero_limit`): above K*v^2 > aero_limit the air
  turns the craft faster than the reaction wheel: nose-first (prograde) without
  the open chute, nose-back (retrograde) with it. That is how flight 4 flew.
Mission-agnostic: the vessel name is a parameter, the autopilot module is
passed to simulated_time(). Master copy: KSP/Werkzeuge/fake_ksp.py in the
project notes; the copies in each repo's tests/ must stay identical.
Usage: see tests/test_flight_sim.py.
"""
from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass, field
import math

G0 = 9.80665


# --- vectors ---------------------------------------------------------------

def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def mul(a, k):
    return tuple(x * k for x in a)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return mul(a, 1 / n) if n else (0.0, 0.0, 0.0)


def angle_deg(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, dot(unit(a), unit(b))))))


def rotate_towards(current, target, max_angle):
    """Turn unit vector `current` towards `target` by at most max_angle (rad)."""
    current, target = unit(current), unit(target)
    angle = math.acos(max(-1.0, min(1.0, dot(current, target))))
    if angle <= max_angle or angle < 1e-9:
        return target
    axis = cross(current, target)
    if norm(axis) < 1e-12:            # opposite: pick any perpendicular axis
        axis = cross(current, (0.0, 0.0, 1.0)) if abs(current[2]) < .9 else cross(current, (1.0, 0.0, 0.0))
    axis = unit(axis)
    c, s = math.cos(max_angle), math.sin(max_angle)
    return add(add(mul(current, c), mul(cross(axis, current), s)), mul(axis, dot(axis, current) * (1 - c)))


# --- bodies and terrain -------------------------------------------------------

@dataclass
class Body:
    name: str
    gravitational_parameter: float
    equatorial_radius: float
    terrain: object = None                 # callable(lat, lon) -> height in m
    has_atmosphere: bool = False
    atmosphere_depth: float = 0.0
    drag_factor: object = None             # callable(altitude) -> rho*Cd*A in kg/m

    def __post_init__(self):
        self.reference_frame = Frame("body", self)
        self.non_rotating_reference_frame = self.reference_frame

    def surface_height(self, latitude, longitude):
        return self.terrain(latitude, longitude) if self.terrain else 0.0


def flat(height):
    return lambda lat, lon: height


def hills(base, amplitude, wavelength_m, radius):
    """Smooth rolling hills (slopes up to ~atan(2 pi A / L))."""
    k = 2 * math.pi / wavelength_m

    def height(lat, lon):
        north = math.radians(lat) * radius
        east = math.radians(lon) * radius * math.cos(math.radians(lat))
        return base + amplitude * math.sin(k * north) * math.cos(k * east)
    return height


def rough_except_far_patch(base, patch_lat, patch_lon, radius, patch_radius=150.0):
    """Bumpy everywhere (fails the flatness check), flat only around one spot."""
    def height(lat, lon):
        north = math.radians(lat - patch_lat) * radius
        east = math.radians(lon - patch_lon) * radius * math.cos(math.radians(lat))
        if math.hypot(north, east) < patch_radius:
            return base
        n = math.radians(lat) * radius
        e = math.radians(lon) * radius
        return base + 3.0 * math.sin(n / 5.0) * math.sin(e / 5.0)
    return height


def duna_drag(altitude):
    """K = rho*Cd*A of the Dunabussard lander with the Mk16 packed/semi-open,
    fitted to flight 4 (06.12.2026): 0.0212 at 20.5 km, 0.141 at 10.4 km,
    0.43 at 5 km above sea level."""
    if altitude >= 50_000:
        return 0.0
    return 0.141 * math.exp(-(altitude - 10_400) / 5_300)


DUNA = dict(name="Duna", gravitational_parameter=3.0136321e11, equatorial_radius=320_000.0,
            has_atmosphere=True, atmosphere_depth=50_000.0, drag_factor=duna_drag)
MUN = dict(name="Mun", gravitational_parameter=6.5138398e10, equatorial_radius=200_000.0)
MINMUS = dict(name="Minmus", gravitational_parameter=1.7658e9, equatorial_radius=60_000.0)


# --- frames -----------------------------------------------------------------------

class Frame:
    """kind: body (body-centred, inertial here), surface (x up, y north, z east,
    at the vessel), surface_velocity (y along the surface velocity)."""

    def __init__(self, kind, owner):
        self.kind, self.owner = kind, owner

    def axes(self):
        if self.kind == "body":
            return (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
        v = self.owner
        up = unit(v.r)
        north = unit(sub((0.0, 0.0, 1.0), mul(up, up[2])))
        east = cross(north, up)
        if self.kind == "surface":
            return up, north, east
        forward = unit(v.vel) if norm(v.vel) > 1e-6 else north
        side = unit(cross(up, forward)) if norm(cross(up, forward)) > 1e-9 else east
        return unit(cross(forward, side)), forward, side

    def to_body(self, vector):
        a, b, c = self.axes()
        return add(add(mul(a, vector[0]), mul(b, vector[1])), mul(c, vector[2]))

    def from_body(self, vector):
        a, b, c = self.axes()
        return (dot(vector, a), dot(vector, b), dot(vector, c))


# --- kRPC-like objects ------------------------------------------------------------

class Situation:
    def __init__(self, name):
        self.name = name

    def __repr__(self):
        return f"Situation({self.name})"


SITUATIONS = {n: Situation(n) for n in ("landed", "splashed", "sub_orbital", "orbiting", "flying",
                                         "crashed")}


class VesselSituation:
    landed = SITUATIONS["landed"]
    splashed = SITUATIONS["splashed"]
    sub_orbital = SITUATIONS["sub_orbital"]
    orbiting = SITUATIONS["orbiting"]


class SASMode:
    stability_assist = "stability_assist"
    retrograde = "retrograde"


class Flight:
    def __init__(self, vessel, frame):
        self.vessel, self.frame = vessel, frame

    @property
    def mean_altitude(self):
        return norm(self.vessel.r) - self.vessel.body.equatorial_radius

    @property
    def latitude(self):
        r = self.vessel.r
        return math.degrees(math.asin(r[2] / norm(r)))

    @property
    def longitude(self):
        r = self.vessel.r
        return math.degrees(math.atan2(r[1], r[0]))

    @property
    def elevation(self):
        return self.vessel.body.surface_height(self.latitude, self.longitude)

    @property
    def surface_altitude(self):
        return self.mean_altitude - self.elevation

    @property
    def speed(self):
        return norm(self.vessel.vel)

    @property
    def vertical_speed(self):
        return dot(self.vessel.vel, unit(self.vessel.r))

    @property
    def horizontal_speed(self):
        v = self.vessel.vel
        up = unit(self.vessel.r)
        return norm(sub(v, mul(up, dot(v, up))))


class Orbit:
    def __init__(self, vessel):
        self.vessel = vessel
        self.body = vessel.body
        self.next_orbit = None

    def _elements(self):
        mu = self.body.gravitational_parameter
        r, v = self.vessel.r, self.vessel.vel
        rn = norm(r)
        energy = dot(v, v) / 2 - mu / rn
        h = cross(r, v)
        e_vec = sub(mul(cross(v, h), 1 / mu), mul(r, 1 / rn))
        e = norm(e_vec)
        a = -mu / (2 * energy) if abs(energy) > 1e-12 else math.inf
        return a, e

    @property
    def eccentricity(self):
        return self._elements()[1]

    @property
    def semi_major_axis(self):
        return self._elements()[0]

    @property
    def periapsis(self):
        a, e = self._elements()
        return a * (1 - e)

    @property
    def apoapsis(self):
        a, e = self._elements()
        return a * (1 + e) if e < 1 else -math.inf

    @property
    def periapsis_altitude(self):
        return self.periapsis - self.body.equatorial_radius

    @property
    def apoapsis_altitude(self):
        return self.apoapsis - self.body.equatorial_radius

    @property
    def time_to_periapsis(self):
        a, e = self._elements()
        if e >= 1 or e < 1e-6:
            return 0.0
        mu = self.body.gravitational_parameter
        r, v = self.vessel.r, self.vessel.vel
        cos_E = (1 - norm(r) / a) / e
        E = math.acos(max(-1.0, min(1.0, cos_E)))
        if dot(r, v) < 0:
            E = 2 * math.pi - E
        M = E - e * math.sin(E)
        n = math.sqrt(mu / a ** 3)
        return (2 * math.pi - M) / n

    @property
    def time_to_soi_change(self):
        return math.nan


class Resources:
    def __init__(self, vessel):
        self.vessel = vessel

    def amount(self, name):
        v = self.vessel
        if name == "ElectricCharge":
            return v.electric_charge
        if name == "LiquidFuel":
            return v.fuel / 10.0 * 0.9 if v.tank_owner is self else 0.0
        if name == "Oxidizer":
            return v.fuel / 10.0 * 1.1 if v.tank_owner is self else 0.0
        return 0.0


class Field:
    def __init__(self, name, value, on_set=None):
        self.name, self._value, self.on_set = name, value, on_set

    @property
    def float_value(self):
        return self._value

    @float_value.setter
    def float_value(self, value):
        self._value = float(value)
        if self.on_set:
            self.on_set(self._value)


class Module:
    def __init__(self, name, fields):
        self.name, self.field_list = name, fields


class Part:
    def __init__(self, vessel, decouple_stage, name="part", tank=False, modules=()):
        self.vessel = vessel
        self.decouple_stage = decouple_stage
        self.name = name
        self.title = name
        self.resources = Resources(vessel)
        self.modules = list(modules)
        if tank:
            vessel.tank_owner = self.resources

    @property
    def mass(self):
        v = self.vessel
        return v.mass if self.resources is v.tank_owner else 0.0


class Leg:
    def __init__(self):
        self.deployed = False


class Parts:
    def __init__(self, vessel, tank_stage=1):
        self.legs = [Leg() for _ in range(4)]
        self.all = [Part(vessel, tank_stage, "lander tank", tank=True)]
        if tank_stage != -1:
            self.all.append(Part(vessel, -1, "capsule"))
        if vessel.chute_stage is not None:
            def set_altitude(value):
                vessel.chute_deploy_altitude = value
            self.all.append(Part(vessel, -1, "Mk16 parachute", modules=[Module("ModuleParachute", [
                Field("minAirPressureToOpen", 0.04),
                Field("deployAltitude", vessel.chute_deploy_altitude, set_altitude)])]))
        self.engines = []


class AutoPilot:
    def __init__(self, vessel):
        self.vessel = vessel
        self.reference_frame = None
        self.target_direction = (1.0, 0.0, 0.0)
        self.engaged = False

    def target_in_body(self):
        frame = self.reference_frame or self.vessel.body.reference_frame
        return frame.to_body(self.target_direction)

    @property
    def error(self):
        if self.vessel.forced_error is not None:
            return self.vessel.forced_error
        if not self.engaged:
            return 0.0
        return angle_deg(self.vessel.pointing, self.target_in_body())


class Control:
    def __init__(self, vessel):
        self.vessel = vessel
        self._throttle = 0.0
        self.sas = False
        self.sas_mode = None
        self.pitch = self.yaw = self.roll = 0.0
        self.current_stage = 2
        self.legs = False

    @property
    def throttle(self):
        return self._throttle

    @throttle.setter
    def throttle(self, value):
        self._throttle = max(0.0, min(1.0, float(value)))

    def activate_next_stage(self):
        self.current_stage -= 1
        if self.current_stage == self.vessel.chute_stage:
            self.vessel.chute_armed = True


class Vessel:
    def __init__(self, sim, body, r, vel, dry_mass, fuel, thrust, isp, turn_rate_deg=20.0,
                 name="Minmusmeise", tank_stage=1, chute_stage=None, chute_deploy_altitude=1000.0,
                 chute_factor=8.0, aero_limit=None, stage=2):
        self.sim, self.body, self.r, self.vel = sim, body, r, vel
        self.chute_stage = chute_stage            # stage whose activation arms the chute
        self.chute_armed = False
        self.chute_open = False
        self.chute_deploy_altitude = chute_deploy_altitude
        self.chute_factor = chute_factor
        self.aero_limit = aero_limit
        self.name = name
        self.dry_mass, self.fuel, self.thrust, self.isp = dry_mass, fuel, thrust, isp
        self.turn_rate = math.radians(turn_rate_deg)
        self.pointing = unit(mul(vel, -1)) if norm(vel) else unit(r)
        self.electric_charge = 200.0
        self.tank_owner = None
        self.forced_error = None          # error injection: auto_pilot.error override
        self.landed = False
        self.crashed = None
        self.touchdown = None
        self.control = Control(self)
        self.control.current_stage = stage
        self.auto_pilot = AutoPilot(self)
        self.parts = Parts(self, tank_stage)
        self.resources = Resources(self)
        self.surface_reference_frame = Frame("surface", self)
        self.surface_velocity_reference_frame = Frame("surface_velocity", self)
        self.reference_frame = Frame("surface", self)
        self.crew = []

    # kRPC surface
    @property
    def mass(self):
        return self.dry_mass + self.fuel

    @property
    def available_thrust(self):
        return self.thrust if self.fuel > 0 and not self.crashed else 0.0

    @property
    def specific_impulse(self):
        return self.isp

    @property
    def orbit(self):
        return Orbit(self)

    @property
    def situation(self):
        if self.crashed:
            return SITUATIONS["crashed"]
        if self.landed:
            return SITUATIONS["landed"]
        b = self.body
        if b.has_atmosphere and norm(self.r) - b.equatorial_radius < b.atmosphere_depth:
            return SITUATIONS["flying"]
        return SITUATIONS["sub_orbital" if self.orbit.periapsis_altitude < 0 else "orbiting"]

    def flight(self, frame=None):
        return Flight(self, frame)

    def velocity(self, frame):
        return frame.from_body(self.vel) if frame.kind != "body" else self.vel

    def direction(self, frame):
        return frame.from_body(self.pointing)

    def angular_velocity(self, frame):
        return (0.0, 0.0, 0.0)

    # physics
    def step(self, dt):
        if self.crashed or self.landed:
            if self.landed and self.control.throttle > 0 and self.available_thrust > 0:
                lift = self.available_thrust * self.control.throttle / self.mass
                gravity = self.body.gravitational_parameter / dot(self.r, self.r)
                if lift > gravity * 1.05 and dot(self.pointing, unit(self.r)) > .5:
                    self.landed = False      # lifting off again
            if self.landed or self.crashed:
                return
        mu = self.body.gravitational_parameter
        drag_k = self.drag_k()
        speed = norm(self.vel)
        if self.aero_limit is not None and drag_k * speed ** 2 > self.aero_limit and speed > 1:
            stable = mul(self.vel, -1 if self.chute_open else 1)
            self.pointing = rotate_towards(self.pointing, stable, math.radians(30) * dt)
        elif self.auto_pilot.engaged:
            self.pointing = rotate_towards(self.pointing, self.auto_pilot.target_in_body(),
                                           self.turn_rate * dt)
        thrust = self.available_thrust * self.control.throttle
        if thrust > 0:
            used = thrust / (self.isp * G0) * dt
            if used >= self.fuel:
                thrust *= self.fuel / used
                used = self.fuel
            self.fuel -= used
        rn = norm(self.r)
        acc = add(mul(self.r, -mu / rn ** 3), mul(self.pointing, thrust / self.mass))
        if drag_k:
            acc = add(acc, mul(self.vel, -.5 * drag_k * speed / self.mass))
        self.vel = add(self.vel, mul(acc, dt))
        self.r = add(self.r, mul(self.vel, dt))
        f = self.flight()
        if f.surface_altitude <= 0:
            down = -f.vertical_speed
            side = f.horizontal_speed
            self.touchdown = dict(vertical=down, horizontal=side, latitude=f.latitude,
                                  longitude=f.longitude, time=self.sim.t, fuel=self.fuel)
            if down > 6 or side > 3:
                self.crashed = f"crashed at {down:.1f} m/s down, {side:.1f} m/s sideways"
                return
            self.landed = True
            up = unit(self.r)
            self.r = mul(up, self.body.equatorial_radius + f.elevation)
            self.vel = (0.0, 0.0, 0.0)
            self.pointing = self._ground_normal()

    def drag_k(self):
        b = self.body
        if not b.drag_factor:
            return 0.0
        altitude = norm(self.r) - b.equatorial_radius
        if self.chute_armed and not self.chute_open:
            if altitude - b.surface_height(self.flight().latitude, self.flight().longitude) \
                    < self.chute_deploy_altitude:
                self.chute_open = True
                self.sim.events.append((self.sim.t, "chute_open", altitude))
        return b.drag_factor(altitude) * (self.chute_factor if self.chute_open else 1.0)

    def _ground_normal(self):
        f = self.flight()
        lat, lon = f.latitude, f.longitude
        radius = self.body.equatorial_radius
        h = self.body.surface_height
        d = 5.0
        dlat = math.degrees(d / radius)
        dlon = math.degrees(d / (radius * max(.1, math.cos(math.radians(lat)))))
        gn = (h(lat + dlat, lon) - h(lat - dlat, lon)) / (2 * d)
        ge = (h(lat, lon + dlon) - h(lat, lon - dlon)) / (2 * d)
        local = unit((1.0, -gn, -ge))
        return self.surface_reference_frame.to_body(local)


class SpaceCenter:
    VesselSituation = VesselSituation
    SASMode = SASMode

    def __init__(self, sim):
        self.sim = sim
        self.active_vessel = None
        self.bodies = {}
        self.rails_warp_factor = 0
        self.physics_warp_factor = 0
        self.saves = []

    @property
    def ut(self):
        return self.sim.t

    def save(self, name):
        self.saves.append(name)

    def transform_direction(self, vector, from_frame, to_frame):
        return to_frame.from_body(from_frame.to_body(vector))


@dataclass
class Sim:
    t: float = 0.0
    dt: float = .02
    space_center: SpaceCenter = None
    vessel: Vessel = None
    events: list = field(default_factory=list)
    hooks: list = field(default_factory=list)   # callables(sim) run every step (error injection)

    def advance(self, seconds):
        end = self.t + max(seconds, 0.0)
        while self.t < end - 1e-9:
            step = min(self.dt, end - self.t)
            self.vessel.step(step)
            self.t += step
            for hook in self.hooks:
                hook(self)
        if self.t > 4 * 3600:
            raise RuntimeError("Simulation ran longer than 4 hours; something is stuck.")


def lander_in_orbit(body_kwargs, periapsis_altitude, terrain=None, dry_mass=1600.0, fuel=1200.0,
                    thrust=60_000.0, isp=345.0, turn_rate_deg=20.0, latitude=0.0,
                    name="Minmusmeise", **vessel_options):
    """A lander at the periapsis of a circular orbit, moving east."""
    sim = Sim()
    body = Body(terrain=terrain, **body_kwargs)
    r_mag = body.equatorial_radius + periapsis_altitude
    lat = math.radians(latitude)
    r = (r_mag * math.cos(lat), 0.0, r_mag * math.sin(lat))
    speed = math.sqrt(body.gravitational_parameter / r_mag)
    vel = (0.0, speed, 0.0)                 # east at longitude 0
    vessel = Vessel(sim, body, r, vel, dry_mass, fuel, thrust, isp, turn_rate_deg, name=name,
                    **vessel_options)
    sc = SpaceCenter(sim)
    sc.active_vessel = vessel
    sc.bodies[body.name] = body
    sim.space_center, sim.vessel = sc, vessel
    return sim


def duna_entry(altitude=58_000.0, speed=1005.0, vertical_speed=-225.0, terrain=None,
               dry_mass=1294.0, fuel=980.0, thrust=57_000.0, aero_limit=2000.0,
               chute_deploy_altitude=1000.0, turn_rate_deg=10.0, latitude=0.0):
    """Dunabussard lander entering Duna's air as in flight 4 (58 km, 1,005 m/s,
    225 m/s down, 2,274 kg, chute armed by staging 1 -> 0, Terrier ~57 kN)."""
    sim = Sim()
    body = Body(terrain=terrain, **DUNA)
    r_mag = body.equatorial_radius + altitude
    lat = math.radians(latitude)
    up = (math.cos(lat), 0.0, math.sin(lat))
    horizontal = math.sqrt(max(0.0, speed ** 2 - vertical_speed ** 2))
    r = mul(up, r_mag)
    vel = add(mul(up, vertical_speed), (0.0, horizontal, 0.0))
    vessel = Vessel(sim, body, r, vel, dry_mass, fuel, thrust, 345.0, turn_rate_deg,
                    name="Dunabussard", tank_stage=-1, chute_stage=0,
                    chute_deploy_altitude=chute_deploy_altitude, aero_limit=aero_limit, stage=1)
    vessel.pointing = unit(vel)               # flight 4: nose-first when the air took over
    sc = SpaceCenter(sim)
    sc.active_vessel = vessel
    sc.bodies[body.name] = body
    sim.space_center, sim.vessel = sc, vessel
    return sim


class FakeTime:
    """Replaces the `time` module inside the autopilot: sleep advances the sim."""

    def __init__(self, sim):
        self.sim = sim

    def sleep(self, seconds):
        self.sim.advance(seconds)

    def monotonic(self):
        return self.sim.t

    def time(self):
        return self.sim.t


@contextmanager
def simulated_time(module, sim):
    """Swap module.time for the simulation clock during the block."""
    real = module.time
    module.time = FakeTime(sim)
    try:
        yield
    finally:
        module.time = real


class Conn:
    def __init__(self, sim):
        self.space_center = sim.space_center
