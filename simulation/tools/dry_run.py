#!/usr/bin/env python3
"""Dry run: fly a mission through the real fly.py / Flight code against a SIMPLE
simulated drone, with no Betaflight and no Gazebo. Runs faster than real time on any
computer (Mac included) and writes the same CSV log as a real run.

  python3 tools/dry_run.py waypoints missions/helix.csv --z-offset 0.3 --smooth
  python3 tools/dry_run.py waypoints missions/square.json --yaw-mode face
  (any fly.py mission and options; logs go to logs/ as usual)

The drone model is deliberately crude: a point mass that tilts towards the commanded
angle with a 0.08 s lag (standing in for Betaflight's ANGLE mode), thrust proportional
to throttle (hover at 1640 us), linear drag, and the same stick/rate maps as the real
Betaflight config. Use it to check that a mission, a guidance change or a plot works
before spending time in Gazebo. Its numbers are NOT predictions of the Gazebo results:
in particular its height response is cruder than Gazebo's (it overshoots take-off by
~15 cm), and there are no ToF sensors.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from msqto_sim import flight as flight_mod  # noqa: E402
from msqto_sim.control import RATE_CENTER_DPS, RATE_MAX_DPS  # noqa: E402

G = 9.81
HOVER_US = 1640.0       # throttle that holds height in this model (= Gains.hover)
ATT_TAU = 0.08          # s, how fast the tilt follows the command
DRAG = 0.15             # 1/s, linear drag on velocity
PHYSICS_DT = 0.005      # s, physics steps per control step: 4


class SimDrone:
    """State in the same form as bf_link.GroundTruth.get() returns it."""

    def __init__(self, rc, z0=0.029):
        self.rc, self.z0 = rc, z0
        self.p, self.v = [0.0, 0.0, z0], [0.0, 0.0, 0.0]
        self.roll = self.pitch = self.yaw = 0.0
        self.t = 0.0

    # GroundTruth interface
    def start(self):
        pass

    def get(self):
        return {'t': self.t, 'pos': tuple(self.p), 'vel': tuple(self.v), 'rates': (0.0, 0.0, 0.0),
                'roll': self.roll, 'pitch': self.pitch, 'yaw': self.yaw}, 0.0

    def advance(self, seconds):
        roll_us, pitch_us, thr_us, yaw_us = self.rc.snapshot()[:4]
        armed = self.rc.get('arm') > 1500
        roll_cmd, pitch_cmd = stick_to_angle(roll_us), stick_to_angle(pitch_us)
        x = (yaw_us - 1500) / 500.0                       # yaw stick right = clockwise
        yaw_rate = -(RATE_CENTER_DPS * x + (RATE_MAX_DPS - RATE_CENTER_DPS) * x * abs(x))
        steps = max(1, round(seconds / PHYSICS_DT))
        dt = seconds / steps
        for _ in range(steps):
            self.roll += (roll_cmd - self.roll) * dt / ATT_TAU
            self.pitch += (pitch_cmd - self.pitch) * dt / ATT_TAU
            self.yaw = (self.yaw + yaw_rate * dt + 180.0) % 360.0 - 180.0
            r, pt, y = (math.radians(a) for a in (self.roll, self.pitch, self.yaw))
            thrust = G * max(0.0, thr_us - 1000) / (HOVER_US - 1000) if armed else 0.0
            fwd, left = thrust * math.sin(pt), -thrust * math.sin(r)
            acc = [fwd * math.cos(y) - left * math.sin(y) - DRAG * self.v[0],
                   fwd * math.sin(y) + left * math.cos(y) - DRAG * self.v[1],
                   thrust * math.cos(r) * math.cos(pt) - G]
            for i in range(3):
                self.v[i] += acc[i] * dt
                self.p[i] += self.v[i] * dt
            if self.p[2] <= self.z0:                       # floor
                self.p[2] = self.z0
                self.v = [0.0, 0.0, max(0.0, self.v[2])]
        self.t += seconds


def stick_to_angle(us):
    """Inverse of control.angle_to_stick (Betaflight ANGLE mode, ACTUAL rates)."""
    from msqto_sim.control import ANGLE_LIMIT_DEG
    x = (us - 1500) / 500.0
    rate = RATE_CENTER_DPS * x + (RATE_MAX_DPS - RATE_CENTER_DPS) * x * abs(x)
    return ANGLE_LIMIT_DEG * rate / RATE_MAX_DPS


class SimClock:
    """Replaces the `time` module inside flight.py: sleeping advances the simulation."""

    def __init__(self, drone):
        self.drone, self.now = drone, 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        if seconds > 0:
            self.drone.advance(seconds)
            self.now += seconds

    @staticmethod
    def strftime(fmt):
        import time
        return time.strftime(fmt)


class FakeMonitor:
    """Stands in for bf_link.BetaflightMonitor: armed follows the arm switch."""

    def __init__(self, rc, drone):
        self.rc, self.drone, self.ok = rc, drone, True

    def start(self):
        pass

    @property
    def armed(self):
        return self.rc.get('arm') > 1500

    roll = property(lambda self: self.drone.roll)
    pitch = property(lambda self: self.drone.pitch)
    yaw = property(lambda self: self.drone.yaw)


class OfflineRc:
    """RcSender without the network thread."""

    def __init__(self):
        from msqto_sim.bf_link import RcSender
        self._rc = RcSender.__new__(RcSender)
        import threading
        self._rc.lock = threading.Lock()
        self._rc.ch = [1500, 1500, 1000, 1500] + [1000] * 12
        self.set, self.get, self.snapshot = self._rc.set, self._rc.get, self._rc.snapshot

    def start(self):
        pass

    def kill(self):
        self.set(throttle=1000, roll=1500, pitch=1500, yaw=1500, arm=1000)


def install():
    """Patch msqto_sim.flight so Flight() runs against the simulated drone. Returns the drone."""
    rc = OfflineRc()
    drone = SimDrone(rc)
    clock = SimClock(drone)
    flight_mod.time = clock
    flight_mod.RcSender = lambda: rc
    flight_mod.GroundTruth = lambda: drone
    flight_mod.BetaflightMonitor = lambda: FakeMonitor(rc, drone)
    return drone


def main():
    install()
    if ('--tof' in sys.argv or 'navigate' in sys.argv) and '--no-tof' not in sys.argv:
        sys.argv = [a for a in sys.argv if a != '--tof'] + ['--no-tof']
        print('[dry run] ToF sensors are not simulated: flying with --no-tof')
    import fly
    print('[dry run] simple simulated drone, no Betaflight/Gazebo; not a prediction of Gazebo results')
    fly.main()


if __name__ == '__main__':
    main()
