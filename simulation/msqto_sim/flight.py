"""Flight: arming, take-off, moving between waypoints, landing, logging, safety.

Every control step (`tick`, 50 Hz):
  1. read the state (ground truth from the bridge, or a noisy/estimated stand-in)
  2. OuterLoop turns the current setpoint into throttle / roll / pitch / yaw sticks
  3. RcSender streams those sticks to Betaflight, which flies the attitude
  4. safety checks, one CSV log row

Missions only move the setpoint: `self.sp` = [x, y (world, m), height above ground (m)],
`self.vsp` its velocity and `self.asp` its horizontal acceleration. go_to() slides the
setpoint along a straight line with a speed profile (accelerate, cruise, brake) so the
drone is never asked to jump; velocity and acceleration are fed forward so the drone
tracks the moving point closely instead of lagging behind it.
"""
import csv
import math
import time
from dataclasses import dataclass
from pathlib import Path

from .bf_link import RC_HIGH, RC_LOW, RC_MID, BetaflightMonitor, GroundTruth, RcSender
from .control import Gains, OuterLoop, angle_to_stick
from .tof import DIRECTIONS, closest_ahead

LOG_DIR = Path(__file__).resolve().parent.parent / 'logs'


class Abort(Exception):
    pass


@dataclass
class FlightConfig:
    rate_hz: float = 50.0       # outer-loop rate
    climb_rate: float = 0.3     # m/s, height setpoint speed
    land_rate: float = 0.25     # m/s
    xy_speed: float = 0.3       # m/s, cruise speed between waypoints
    xy_accel: float = 0.5       # m/s^2, setpoint acceleration/braking
    max_tilt_abort: float = 30.0  # deg
    tof_stop_m: float = 0.10    # stop the setpoint if a ToF facing the motion reads less
    tof_block_s: float = 5.0    # ...and abort if it stays blocked this long
    log_dir: Path = LOG_DIR


class Flight:
    def __init__(self, gains=None, cfg=None, tof=None, source=None):
        self.g = gains or Gains()
        self.cfg = cfg or FlightConfig()
        self.dt = 1.0 / self.cfg.rate_hz
        self.rc = RcSender()
        self.truth = source or GroundTruth()   # anything with .start() and .get()
        self.ctl = OuterLoop(self.g)
        self.tof = tof                  # a tof.ToFArray, or None
        self.mon = None
        self.home = None                # (x, y) world position at start
        self.ground_z = None            # z of base_link when resting on the floor
        self.yaw_sp = None
        self.sp = [0.0, 0.0, 0.0]
        self.vsp = [0.0, 0.0, 0.0]
        self.asp = [0.0, 0.0]
        self.ceiling = 0.0              # highest commanded height so far
        self.airborne = False
        self.t0 = None
        self._next = None
        self._log = self._log_file = None

    # ------------------------------------------------------------ basics
    def state(self):
        st, age = self.truth.get()
        if st is None or age > 0.3:
            raise Abort(f'ground-truth state stale ({age:.2f} s); is Gazebo running with the bridge?')
        return st

    def true_state(self):
        """Where the drone really is (differs from state() when the source is an estimate)."""
        true = getattr(self.truth, 'true_state', None)
        return true() if true else self.state()

    def height(self, st):
        return st['pos'][2] - self.ground_z

    def note(self, msg):
        print(f'[{time.monotonic() - self.t0:6.1f}s] {msg}', flush=True)

    def safety(self, st):
        lim = self.cfg.max_tilt_abort
        if abs(st['roll']) > lim or abs(st['pitch']) > lim:
            raise Abort(f'tilt roll={st["roll"]:.1f} pitch={st["pitch"]:.1f} deg exceeds {lim}')
        if self.height(st) > self.ceiling + 0.8:
            raise Abort(f'height {self.height(st):.2f} m is 0.8 m above the highest setpoint')
        if self.airborne and not self.mon.armed:
            raise Abort('Betaflight disarmed unexpectedly')
        if not self.mon.ok:
            raise Abort('MSP connection to Betaflight lost')

    def tick(self, phase, override=None, thr_cap=None):
        """One control step towards the current setpoint. Returns (state, tof ranges)."""
        st = self.state()
        thr = self.ctl.altitude(self.ground_z + self.sp[2], self.vsp[2], st, self.dt)
        if thr_cap is not None:
            thr = min(thr, thr_cap)
        roll_deg, pitch_deg = self.ctl.position(self.sp[:2], st, self.vsp[:2], self.asp)
        if override:                       # used by the recovery check to force a tilt
            roll_deg = override.get('roll', roll_deg)
            pitch_deg = override.get('pitch', pitch_deg)
        self.rc.set(throttle=thr, roll=angle_to_stick(roll_deg), pitch=angle_to_stick(pitch_deg),
                    yaw=self.ctl.heading(self.yaw_sp, st))
        if self.height(st) > 0.08:
            self.airborne = True
        self.safety(st)
        ranges = self.tof.ranges() if self.tof else {}
        self.log(phase, st, ranges)
        self._sleep()
        return st, ranges

    def _sleep(self):
        now = time.monotonic()
        if self._next is None or now - self._next > 0.1:   # first tick, or fell far behind
            self._next = now
        self._next += self.dt
        time.sleep(max(0.0, self._next - time.monotonic()))

    def _ramp_height(self, h_target, rate):
        """Move the height setpoint one step towards h_target at `rate` m/s. True when there."""
        step = rate * self.dt
        if abs(h_target - self.sp[2]) <= step:
            self.sp[2], self.vsp[2] = h_target, 0.0
            return True
        sign = 1.0 if h_target > self.sp[2] else -1.0
        self.sp[2] += sign * step
        self.vsp[2] = sign * rate
        return False

    # ------------------------------------------------------------ logging
    COLUMNS = ['t_s', 'phase', 'sp_x', 'sp_y', 'sp_z', 'x', 'y', 'z', 'vx', 'vy', 'vz',
               'roll_deg', 'pitch_deg', 'yaw_deg', 'rc_roll', 'rc_pitch', 'rc_thr', 'rc_yaw', 'armed',
               'bf_roll', 'bf_pitch', 'bf_yaw'] + [f'tof_{n}' for n in DIRECTIONS] + \
              ['true_x', 'true_y', 'true_z']

    def open_log(self, name):
        self.cfg.log_dir.mkdir(parents=True, exist_ok=True)
        path = self.cfg.log_dir / f'flight_{name}_{time.strftime("%Y%m%d_%H%M%S")}.csv'
        self._log_file = path.open('w', newline='')
        self._log = csv.writer(self._log_file)
        self._log.writerow(self.COLUMNS)
        return path

    def log(self, phase, st, ranges):
        if not self._log:
            return
        rc = self.rc.snapshot()
        self._log.writerow([
            f'{time.monotonic() - self.t0:.3f}', phase,
            f'{self.sp[0]:.3f}', f'{self.sp[1]:.3f}', f'{self.ground_z + self.sp[2]:.3f}',
            *(f'{v:.4f}' for v in st['pos']), *(f'{v:.4f}' for v in st['vel']),
            f'{st["roll"]:.2f}', f'{st["pitch"]:.2f}', f'{st["yaw"]:.2f}',
            rc[0], rc[1], rc[2], rc[3], int(self.mon.armed),
            self.mon.roll, self.mon.pitch, self.mon.yaw,
            *(f'{ranges[n]:.3f}' if n in ranges else 'nan' for n in DIRECTIONS),
            *(f'{v:.4f}' for v in self.true_state()['pos'])])

    def close_log(self):
        if self._log_file:
            self._log_file.close()
            self._log = self._log_file = None

    # ------------------------------------------------------------ phases
    def preflight(self):
        self.t0 = time.monotonic()
        self.truth.start()
        self.rc.start()
        deadline = time.monotonic() + 5.0
        while self.truth.get()[0] is None:
            if time.monotonic() > deadline:
                raise Abort('no ground truth on UDP 9005: start Betaflight, then Gazebo, first')
            time.sleep(0.05)
        try:
            self.mon = BetaflightMonitor()
        except OSError as e:
            raise Abort(f'cannot reach Betaflight MSP on TCP 5761 ({e}); close Configurator') from e
        self.mon.start()
        if self.tof and not self.tof.wait(5.0):
            raise Abort('no ToF data: use a world with the Sensors system (obstacle_course)')
        st = self.state()
        self.home = st['pos'][:2]
        self.ground_z = st['pos'][2]
        self.yaw_sp = st['yaw']
        self.sp = [self.home[0], self.home[1], 0.0]
        self.note(f'home x={self.home[0]:+.3f} y={self.home[1]:+.3f}, ground z={self.ground_z:.4f} m, '
                  f'heading {self.yaw_sp:.1f} deg')

    def arm(self):
        """Betaflight only arms if throttle is low and it has seen the arm switch OFF first."""
        self.rc.set(throttle=RC_LOW, angle=RC_HIGH, arm=RC_LOW)
        for attempt in range(2):
            time.sleep(3.0 if attempt == 0 else 2.0)
            self.rc.set(arm=RC_HIGH)
            end = time.monotonic() + 3.0
            while time.monotonic() < end:
                if self.mon.armed:
                    self.note('armed (ANGLE mode)')
                    return
                time.sleep(0.05)
            self.rc.set(arm=RC_LOW)
        raise Abort('Betaflight would not arm (type `status` in the CLI to see the arming flags)')

    def hold(self, seconds, phase, override=None, judge=None):
        end = time.monotonic() + seconds
        st = self.state()
        while time.monotonic() < end:
            st, _ = self.tick(phase, override)
            if judge:
                judge(st)
        return st

    def takeoff(self, h):
        self.ceiling = max(self.ceiling, h)
        self.ctl.reset()
        self.note(f'take-off to {h:.2f} m')
        while not self._ramp_height(h, self.cfg.climb_rate):
            self.tick('takeoff')
        self.hold(1.0, 'takeoff')

    def go_to(self, x, y, h, hold=2.0, phase='goto'):
        """Fly the setpoint in a straight line to world (x, y) at height h, then hold.
        Returns the 3-D distance (m) between drone and target at the end of the hold."""
        self.ceiling = max(self.ceiling, h)
        start = self.sp[:2]
        length = math.dist(start, (x, y))
        ux, uy = ((x - start[0]) / length, (y - start[1]) / length) if length > 1e-6 else (0.0, 0.0)
        self.note(f'{phase}: to x={x:+.2f} y={y:+.2f} h={h:.2f} m ({length:.2f} m)')
        s = v = 0.0                    # distance travelled along the line, setpoint speed
        blocked_since = None
        at_height = False
        while s < length or not at_height:
            at_height = self._ramp_height(h, self.cfg.climb_rate)
            if s < length:
                ahead = None
                if self.tof:
                    st = self.state()
                    yaw = math.radians(st['yaw'])   # world direction -> body frame
                    ahead = closest_ahead(self.tof.ranges(),
                                          (ux * math.cos(yaw) + uy * math.sin(yaw),
                                           -ux * math.sin(yaw) + uy * math.cos(yaw)), min_dot=0.5)
                if ahead is not None and ahead < self.cfg.tof_stop_m:
                    if blocked_since is None:
                        blocked_since = time.monotonic()
                        self.note(f'  ToF: obstacle {ahead:.2f} m ahead, holding')
                    if time.monotonic() - blocked_since > self.cfg.tof_block_s:
                        raise Abort(f'path blocked for {self.cfg.tof_block_s:.0f} s (ToF {ahead:.2f} m)')
                    v = acc = 0.0
                else:
                    blocked_since = None
                    a = self.cfg.xy_accel
                    v_prev = v
                    v = min(self.cfg.xy_speed, v + a * self.dt, math.sqrt(2 * a * (length - s)))
                    s = min(length, s + v * self.dt)
                    acc = (v - v_prev) / self.dt
                self.sp[0], self.sp[1] = start[0] + ux * s, start[1] + uy * s
                self.vsp[0], self.vsp[1] = ux * v, uy * v
                self.asp = [ux * acc, uy * acc]
            self.tick(phase)
        # Arrived: park the setpoint exactly on the target with no feed-forward left over.
        self.sp[0], self.sp[1], self.vsp[0], self.vsp[1] = x, y, 0.0, 0.0
        self.asp = [0.0, 0.0]
        self.hold(hold, phase)
        st = self.true_state()
        err = math.dist((st['pos'][0], st['pos'][1], self.height(st)), (x, y, h))
        self.note(f'  reached within {err * 100:.1f} cm')
        return err

    def follow(self, waypoints, hold=1.0, phase='waypoint'):
        """waypoints: list of world (x, y, h). Returns the list of final errors (m)."""
        return [self.go_to(x, y, h, hold, f'{phase} {i + 1}/{len(waypoints)}')
                for i, (x, y, h) in enumerate(waypoints)]

    def land(self):
        self.note('landing')
        self.vsp[0] = self.vsp[1] = 0.0
        settled = 0.0
        while settled < 0.5:
            self.sp[2] = max(-0.3, self.sp[2] - self.cfg.land_rate * self.dt)  # aim below the floor
            self.vsp[2] = -self.cfg.land_rate
            st = self.state()
            cap = self.g.hover - 150 if self.height(st) < 0.03 else None
            st, _ = self.tick('land', thr_cap=cap)
            touching = self.height(st) < 0.01 and abs(st['vel'][2]) < 0.05
            settled = settled + self.dt if touching else 0.0
        self.rc.set(throttle=RC_LOW, roll=RC_MID, pitch=RC_MID, yaw=RC_MID)
        time.sleep(0.3)
        self.rc.set(arm=RC_LOW)
        self.airborne = False
        time.sleep(0.5)
        self.note(f'landed and disarmed (armed flag now {self.mon.armed})')

    def recovery_check(self, h):
        """+-5 deg roll and pitch steps: the drone must tilt the commanded way and
        come back level. Catches sign/mapping errors before you fly real missions."""
        for axis in ('roll', 'pitch'):
            for sign in (+1, -1):
                cmd = 5.0 * sign
                peak = {'v': 0.0}

                def judge(st, axis=axis):
                    if abs(st[axis]) > abs(peak['v']):
                        peak['v'] = st[axis]
                self.hold(0.8, f'step {axis} {cmd:+.0f}', override={axis: cmd}, judge=judge)
                st = self.hold(2.5, 'recover')
                ok = peak['v'] * sign > 2.0 and abs(st[axis]) < 2.0
                self.note(f'  {axis} step {cmd:+.0f} deg: peak {peak["v"]:+.1f}, after 2.5 s '
                          f'{st[axis]:+.1f} -> {"PASS" if ok else "FAIL"}')
                if not ok:
                    raise Abort(f'recovery check FAILED on {axis} {cmd:+.0f} deg; do not fly missions')
