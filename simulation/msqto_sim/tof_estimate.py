"""ToF-only state estimate (roadmap M3): position and velocity from the six ToF sensors
and the IMU's attitude. No ground-truth position, no optical flow, no map file.

What the real drone has, and what this uses of it:
  * IMU (Betaflight's attitude): roll, pitch, yaw. From the bridge packet only the
    time and the attitude are used; Gazebo's position and velocity are thrown away
    (kept for logging only, as true_state()).
  * six VL53L5CX ToF sensors, 4 x 4 zones each = 96 distances, 30 times a second.

How it works, each time a ToF frame arrives:

 1. Hit points. Every zone is a ray with a known direction (mounting + zone angle,
    rotated by the IMU attitude). range x direction + sensor position = the 3-D point
    the ray hit, relative to the drone.
 2. Walls (planes). The world is assumed to be made of flat walls lined up with the
    x / y axes, plus the floor (z = 0, known). A hit point lying on a known wall says
    where the drone is along that wall's axis: drone_x = wall_x - (hit_x relative to
    the drone). So a side wall fixes y, an end wall fixes x, the floor fixes height.
    Rays are tilted, so this uses the true perpendicular distance, not the raw range:
    a wall 0.5 m away seen by a ray 22.5 deg off reads 0.54 m.
 3. Learning walls (a tiny 1-D SLAM). A hit pattern that is flat (several zones
    agree on the same x or y) and belongs to no known wall is a new wall; it is placed
    using the current position estimate. At take-off this finds the side walls and
    the wall behind; flying down a corridor, the end wall comes into range (4 m) and
    is learned while the back wall still pins x, so x is handed over without a jump.
 4. Kalman filter per axis, state [position, velocity, unmodelled acceleration]:
      predict  a = g tan(tilt) from the IMU (ANGLE mode tilts to accelerate), rotated
               into the world by the yaw; integrates to velocity and position.
      correct  with each wall's position measurement. Velocity is never measured
               directly: the filter infers it from how the wall distances change,
               smoothed by the motion model (raw differences of 1 cm noise at 30 Hz
               would be 0.3 m/s of noise).
    Measurements that disagree with the prediction by more than `gate` sigmas are
    rejected (a person walking past, a ray clipping a doorway). If an axis rejects
    everything for a while, the filter re-synchronises to the measurements.

Frame: x = 0 at the take-off point, y = 0 on the centre line between the two side
walls seen at take-off (or the take-off point if there are not two), z = height of
base_link above the floor. Put the drone at the corridor's centre at the world origin
(worlds/corridor.sdf does) and this frame is the Gazebo world frame, so the log's
x/y/z (estimate) and true_x/y/z (Gazebo) compare directly.

Limits (and what M4 adds): walls must be flat and axis-aligned and extend beyond what
the sensors see (planes are infinite here); with no wall in range on an axis, that
axis drifts on the motion model alone (the std grows; est_std_* in the log); a long
featureless corridor has no x information except its end walls. M4 replaces the
learned planes with the known map (tof_model.predict) and a particle filter.
"""
import math
import statistics
import threading
from dataclasses import dataclass

from .tof import DIRECTIONS
from .tof_model import PARAMS, sensor_rays

G = 9.81


@dataclass
class ToFEstimatorConfig:
    sigma_acc_xy: float = 0.6   # m/s^2, how wrong the tilt -> acceleration model may be
    sigma_acc_z: float = 1.5    # m/s^2, vertical: no thrust model, so mostly guessed
    sigma_bias: float = 0.1     # m/s^2 per sqrt(s), drift of the unmodelled acceleration (drag, trim)
    sigma_meas: float = 0.015   # m, one wall's position measurement (1 cm sensor noise, median of zones)
    gate: float = 4.0           # sigmas: measurements further off are rejected
    plane_tol: float = 0.15     # m, at most this far from a known wall and a hit still belongs to it
                                # (the tolerance used is 3 cm + 3 sigma of the position + 1 % of range)
    learn_spread: float = 0.04  # m, a new wall needs zones agreeing to within this
    min_zones: int = 3          # ...and at least this many of them
    learn_margin: float = 0.06  # m per m of range: a hit this close to a known wall is never used to
                                # learn a NEW wall (covers ~3.5 deg of attitude error)
    rest_z: float = 0.029       # m, base_link height when standing on the floor (model geometry)


class AxisFilter:
    """Kalman filter on one axis: x = [position, velocity, unmodelled acceleration]."""

    def __init__(self, p0, var_p, sigma_acc, sigma_bias):
        self.x = [p0, 0.0, 0.0]
        self.P = [[var_p, 0, 0], [0, 0.01, 0], [0, 0, 0.04]]
        self.sa, self.sb = sigma_acc, sigma_bias
        self.rejects = 0            # consecutive rejected measurements

    def predict(self, dt, a):
        if dt <= 0:
            return
        p, v, b = self.x
        acc = a + b
        self.x = [p + v * dt + 0.5 * acc * dt * dt, v + acc * dt, b]
        F = [[1, dt, 0.5 * dt * dt], [0, 1, dt], [0, 0, 1]]
        g = [0.5 * dt * dt, dt, 0.0]                # how acceleration noise enters
        FP = [[sum(F[i][k] * self.P[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        self.P = [[sum(FP[i][k] * F[j][k] for k in range(3)) + g[i] * g[j] * self.sa ** 2
                   for j in range(3)] for i in range(3)]
        self.P[2][2] += self.sb ** 2 * dt

    def update(self, z, sigma, gate):
        """Correct with a position measurement z (+- sigma). False if rejected."""
        y = z - self.x[0]
        S = self.P[0][0] + sigma ** 2
        if abs(y) > gate * math.sqrt(S):
            self.rejects += 1
            if self.rejects < 15:                   # ~0.5 s of disagreement at 30 Hz
                return False
            self.P[0][0] += y * y                   # lost: trust the measurements again
            S = self.P[0][0] + sigma ** 2
        self.rejects = 0
        K = [self.P[i][0] / S for i in range(3)]
        self.x = [self.x[i] + K[i] * y for i in range(3)]
        row = self.P[0][:]
        self.P = [[self.P[i][j] - K[i] * row[j] for j in range(3)] for i in range(3)]
        return True

    @property
    def std(self):
        return math.sqrt(max(0.0, self.P[0][0]))


@dataclass
class Plane:
    axis: int          # 0 = x, 1 = y, 2 = z
    coord: float       # where it is along that axis (estimator frame)
    facing: int        # +1: rays travelling in +axis hit it, -1: rays travelling in -axis
    name: str
    var: float = 0.0   # uncertainty of coord (m^2): 0 = exact (the floor); learned walls start
                       # with the position uncertainty at the moment they were learned


class ToFEstimator:
    """State source for Flight (same .start() / .get() / .true_state() as NoisyTruth)."""

    LOG_COLUMNS = ['est_std_x', 'est_std_y', 'est_std_z', 'est_walls', 'est_rejected']

    def __init__(self, tof, imu=None, cfg=None):
        from .bf_link import GroundTruth
        self.tof = tof
        self.imu = imu or GroundTruth()
        self.cfg = cfg or ToFEstimatorConfig()
        self.lock = threading.Lock()
        self.f = None                   # [AxisFilter x, y, z] once initialised
        self.planes = [Plane(2, 0.0, -1, 'floor')]
        self.seen = {}                  # sensor -> last frame number processed
        self.t = None                   # time of the last prediction (IMU clock)
        self.last_tof_t = None          # IMU-clock time of the last ToF frame
        self.used = 0                   # walls used in the last update
        self.rejected = 0               # measurements rejected in the last update

    def start(self):
        self.imu.start()

    def true_state(self):
        return self.imu.get()[0]

    def log_values(self):
        if self.f is None:
            return ['nan'] * len(self.LOG_COLUMNS)
        return [f'{a.std:.4f}' for a in self.f] + [str(self.used), str(self.rejected)]

    def walls(self):
        return [(p.name, 'xyz'[p.axis], round(p.coord, 3)) for p in self.planes]

    # ------------------------------------------------------------ main entry
    def get(self):
        """(estimated state or None, age in seconds), like GroundTruth.get()."""
        st, age = self.imu.get()
        if st is None:
            return None, age
        with self.lock:
            frames = self.tof.frames()
            new = {n: z for n, (k, z) in frames.items() if k != self.seen.get(n)}
            if self.f is None:
                if len(frames) < len(DIRECTIONS):
                    return None, age                # wait for every sensor once
                self._init(st, frames)
                new = {}
            else:
                self._predict(st)
            if new:
                for n in new:
                    self.seen[n] = frames[n][0]
                self._correct(st, new)
                self.last_tof_t = st['t']
            out = dict(st)
            out['pos'] = tuple(a.x[0] for a in self.f)
            out['vel'] = tuple(a.x[1] for a in self.f)
            tof_age = st['t'] - self.last_tof_t
            return out, age + (tof_age if tof_age > 0.2 else 0.0)   # no ToF for 0.2 s -> stale

    # ------------------------------------------------------------ steps
    def _init(self, st, frames):
        c = self.cfg
        self.f = [AxisFilter(0.0, 1e-4, c.sigma_acc_xy, c.sigma_bias),
                  AxisFilter(0.0, 1e-4, c.sigma_acc_xy, c.sigma_bias),
                  AxisFilter(c.rest_z, 1e-4, c.sigma_acc_z, c.sigma_bias)]
        self.t = self.last_tof_t = st['t']
        self.seen = {n: k for n, (k, _) in frames.items()}
        zones = {n: z for n, (_, z) in frames.items()}
        hits = self._hits(st, zones)
        self._learn(hits, st)
        for p in self.planes:
            p.var = 0.0 if p.name == 'floor' else 1e-5    # walls seen at start define the frame
        # Centre line: if the drone starts in a corridor (two facing side walls < 2 m apart),
        # put y = 0 midway between them. In a wider space (e.g. worlds/loop.sdf, whose start
        # corner sees a wall 3.5 m away) keep the start point as y = 0.
        side = [p for p in self.planes if p.axis == 1]
        left = [p for p in side if p.facing > 0]
        right = [p for p in side if p.facing < 0]
        if left and right and min(p.coord for p in left) - max(p.coord for p in right) < 2.0:
            mid = (min(p.coord for p in left) + max(p.coord for p in right)) / 2
            for p in side:
                p.coord -= mid
            self.f[1].x[0] -= mid
        self._correct(st, zones)

    def _predict(self, st):
        dt = st['t'] - self.t
        self.t = st['t']
        if dt <= 0 or dt > 0.5:
            return
        r, p, y = (math.radians(st[k]) for k in ('roll', 'pitch', 'yaw'))
        fwd, left = G * math.tan(p), -G * math.tan(r)      # ANGLE mode: tilt -> acceleration
        ax = fwd * math.cos(y) - left * math.sin(y)
        ay = fwd * math.sin(y) + left * math.cos(y)
        for f, a in zip(self.f, (ax, ay, 0.0)):
            f.predict(dt, a)

    def _hits(self, st, zones):
        """[(sensor, offset (3), direction d (3), range r, zone index)] for every valid zone
        reading: the hit point relative to the drone is offset + r * d."""
        rays = sensor_rays(st['roll'], st['pitch'], st['yaw'])
        out = []
        for name, ranges in zones.items():
            offset, dirs = rays[name]
            for k, (r, d) in enumerate(zip(ranges, dirs)):
                if math.isfinite(r) and r > 0:
                    out.append((name, offset, d, r, k))
        return out

    def _correct(self, st, zones):
        c = self.cfg
        hits = self._hits(st, zones)
        pos = [a.x[0] for a in self.f]
        per_plane = {id(p): [] for p in self.planes}
        free = []
        for h in hits:
            p, rel = self._plane_of(h, pos)
            if p is None:
                free.append(h)
            elif h[2][p.axis] * p.facing > 0.7:
                # Implied drone coordinate, only from rays within ~45 deg of the wall's
                # normal (x walls: front/back sensors, y walls: left/right, z: up/down).
                # Walls are infinite planes here, so a slanting ray that hits a DIFFERENT
                # surface where it crosses a known wall's coordinate (a side ray meeting
                # the tunnel wall just behind the tunnel's entrance face) would claim the
                # drone is at the same place every frame, whatever it really does.
                per_plane[id(p)].append(p.coord - rel[p.axis])
        # On or near the ground the down sensor (3 cm below base_link) is closer than its 4 cm
        # minimum range (-inf), or, in Gazebo, sits just below the floor surface and may see
        # nothing at all (+inf). Either way, with no valid down reading: height ~ rest_z.
        down = zones.get('down')
        if down and not any(math.isfinite(r) and r > 0 for r in down) and (
                sum(1 for r in down if r == -math.inf) >= len(down) // 2 or self.f[2].x[0] < 0.12):
            self.f[2].update(c.rest_z + 0.005, 0.01, c.gate)
        self.used = self.rejected = 0
        for axis in range(3):
            meas = [(p, statistics.median(per_plane[id(p)])) for p in self.planes
                    if p.axis == axis and len(per_plane[id(p)]) >= 2]
            accepted = []
            for p, m in meas:
                ok = self.f[axis].update(m, math.sqrt(c.sigma_meas ** 2 + p.var), c.gate)
                self.used += ok
                self.rejected += not ok
                if ok:
                    accepted.append((p, m))
            # Refine learned walls (a little SLAM): when two or more walls pinned this axis,
            # each learned wall moves towards where the combined estimate says it is. A wall
            # learned a few cm off (estimate error at that moment, or two surfaces 5 cm apart
            # seen as one) would otherwise bias the estimate for the rest of the flight.
            if len(accepted) >= 2:
                f = self.f[axis]
                for p, m in accepted:
                    if p.var > 0:
                        k = p.var / (p.var + c.sigma_meas ** 2 + f.P[0][0])
                        p.coord -= k * (m - f.x[0])
                        p.var = max(1e-5, p.var * (1 - k))
        if free:
            self._learn(free, st)

    def _plane_of(self, hit, pos, learning=False):
        """(known wall this zone hit, or None; hit point relative to the drone). Grazing hits
        count too: a ray 7.5 deg off the corridor axis meets a side wall 3.8 m away, and
        that hit must not be mistaken for a new wall ahead. learning=True uses a much wider
        tolerance (learn_margin): a hit that MIGHT be on a known wall, given a few degrees
        of attitude error, is not evidence of a new one. Learning a wall from side-wall
        hits is the worst failure: those hits move with the drone, so the phantom wall
        says "you are not moving" while the drone flies off."""
        _, off, d, r, _ = hit
        rel = [off[i] + r * d[i] for i in range(3)]
        best = None
        for p in self.planes:
            err = abs(pos[p.axis] + rel[p.axis] - p.coord)
            # As tight as the uncertainty allows: walls are infinite planes here, so a hit on
            # the end wall near a corner is also close to the side wall's plane.
            if learning:
                tol = 0.05 + 3 * self.f[p.axis].std + self.cfg.learn_margin * r
            else:
                tol = min(self.cfg.plane_tol, 0.03 + 3 * self.f[p.axis].std + 0.01 * r)
            if d[p.axis] * p.facing > 0.02 and err < tol and (best is None or err < best[0]):
                best = (err, p)
        return (best[1] if best else None), rel

    def _learn(self, hits, st):
        """New walls from hits that belong to no known wall: per sensor, along the axis it
        points (front/back -> x, left/right -> y, up -> z), if enough zones agree."""
        c = self.cfg
        pos = [a.x[0] for a in self.f]
        by_sensor = {}
        n = PARAMS['zones_per_side']
        for h in hits:
            if h[0] != 'down':                                     # the floor is known
                by_sensor.setdefault(h[0], []).append(h)
        # Nearest walls first, and drop hits that a wall found meanwhile explains: a
        # centred drone's front sensor sees the left wall in one column and the right
        # wall in another, both at the same x, which looks like a wall ahead.
        unexplained = lambda name: [h for h in by_sensor[name] if self._plane_of(h, pos, True)[0] is None]  # noqa: E731
        order = sorted((name for name in by_sensor if unexplained(name)),
                       key=lambda name: statistics.median(h[3] for h in unexplained(name)))
        for name in order:
            rays = [h[1:] for h in unexplained(name)]
            if not rays:
                continue
            mean = [sum(d[i] for _, d, _, _ in rays) / len(rays) for i in range(3)]
            axis = max(range(3), key=lambda i: abs(mean[i]))
            facing = 1 if mean[axis] > 0 else -1
            pts = sorted((pos[axis] + off[axis] + r * d[axis], k) for off, d, r, k in rays
                         if d[axis] * facing > 0.7)
            # The largest cluster of zones agreeing to within learn_spread, spanning at least
            # 2 zone rows AND 2 columns. The hits of one column all lie on one vertical
            # line (same horizontal direction), and ANY vertical wall through that line
            # fits them, whichever way it faces: a second column fixes the orientation.
            best = None
            for i in range(len(pts)):
                j = i
                while j + 1 < len(pts) and pts[j + 1][0] - pts[i][0] <= c.learn_spread:
                    j += 1
                group = pts[i:j + 1]
                if (len(group) >= c.min_zones and len({k // n for _, k in group}) >= 2
                        and len({k % n for _, k in group}) >= 2 and (best is None or len(group) > len(best))):
                    best = group
            if best is None:
                continue
            coord = statistics.median(v for v, _ in best)
            if any(p.axis == axis and p.facing == facing and abs(p.coord - coord) < 0.5 for p in self.planes):
                continue                                           # already known (or nearly)
            var = self.f[axis].P[0][0] + (c.learn_spread / 2) ** 2
            self.planes.append(Plane(axis, coord, facing, f'{name}@{"xyz"[axis]}={coord:+.2f}', var))
