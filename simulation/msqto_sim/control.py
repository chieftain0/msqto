"""Outer-loop control: turns position/height/heading errors into RC stick values.

Betaflight (inner loop, ~1-8 kHz) holds the ATTITUDE we ask for in ANGLE mode.
This outer loop (50 Hz) decides which attitude and throttle to ask for:

  height error  --PID-->  throttle stick        (more throttle = climb)
  position error --PD-->  desired acceleration --> tilt angle --> roll/pitch sticks
  heading error  --P-->   yaw-rate --> yaw stick

All positions are in the ENU world frame (x east/forward, y north/left, z up).
"""
import math
from dataclasses import dataclass

from .bf_link import RC_LOW, RC_MID

G = 9.81

# Betaflight config (betaflight/eeprom.bin): ANGLE mode angle_limit 60 deg and ACTUAL
# rates with expo 0 on all axes (rc_rate 7 -> 70 deg/s centre, srate 67 -> 670 deg/s max):
#   rate(x) = CENTER*x + (MAX-CENTER)*x*|x|   (deg/s, x = stick deflection -1..1)
# In ANGLE mode the target angle is ANGLE_LIMIT * rate(x) / MAX, so angle is NOT linear
# in stick. Change these if you change rates or angle_limit in Betaflight.
ANGLE_LIMIT_DEG = 60.0
RATE_CENTER_DPS = 70.0
RATE_MAX_DPS = 670.0


def rate_to_deflection(rate_dps):
    """Invert the ACTUAL-rates curve: stick deflection x (-1..1) that gives rate_dps."""
    a = RATE_MAX_DPS - RATE_CENTER_DPS
    r = min(abs(rate_dps), RATE_MAX_DPS)
    x = (-RATE_CENTER_DPS + math.sqrt(RATE_CENTER_DPS ** 2 + 4 * a * r)) / (2 * a)
    return math.copysign(x, rate_dps)


def angle_to_stick(deg):
    """Stick value (us) that makes Betaflight ANGLE mode target `deg` degrees."""
    return RC_MID + rate_to_deflection(deg / ANGLE_LIMIT_DEG * RATE_MAX_DPS) * 500.0


@dataclass
class Gains:
    hover: float = 1640.0       # throttle (us) that roughly holds height; lift-off was 1660
    kp_z: float = 130.0         # us of throttle per metre of height error
    ki_z: float = 40.0          # us per (metre * second): removes steady height error
    kd_z: float = 100.0         # us per m/s of vertical speed error: damping
    kp_xy: float = 1.2          # (m/s^2) per metre of position error
    kd_xy: float = 1.6          # (m/s^2) per m/s of velocity error
    kp_yaw: float = 2.0         # (deg/s) per degree of heading error
    max_acc: float = 2.0        # horizontal acceleration limit, m/s^2
    max_tilt: float = 12.0      # tilt limit, deg
    thr_min_air: float = 1150.0
    thr_max: float = 1850.0


class OuterLoop:
    def __init__(self, gains: Gains):
        self.g = gains
        self.iz = 0.0

    def reset(self):
        self.iz = 0.0

    def altitude(self, z_sp, vz_sp, st, dt):
        """Throttle (us) to reach height z_sp (m) with vertical speed vz_sp (m/s)."""
        g = self.g
        ez = z_sp - st['pos'][2]
        evz = vz_sp - st['vel'][2]
        self.iz = max(-150.0, min(150.0, self.iz + g.ki_z * ez * dt))
        thr = g.hover + g.kp_z * ez + g.kd_z * evz + self.iz
        # Tilted thrust has less vertical component: scale up by 1/cos(roll)cos(pitch).
        tilt = math.cos(math.radians(st['roll'])) * math.cos(math.radians(st['pitch']))
        thr = RC_LOW + (thr - RC_LOW) / max(0.7, tilt)
        return max(g.thr_min_air, min(g.thr_max, thr))

    def position(self, xy_sp, st, vel_sp=(0.0, 0.0), acc_sp=(0.0, 0.0)):
        """Roll and pitch angles (deg) that track a setpoint at xy_sp moving with
        velocity vel_sp and acceleration acc_sp. The PD terms correct errors; the
        feed-forward terms (vel_sp, acc_sp) do what the setpoint is known to be doing."""
        g = self.g
        ax = acc_sp[0] + g.kp_xy * (xy_sp[0] - st['pos'][0]) + g.kd_xy * (vel_sp[0] - st['vel'][0])
        ay = acc_sp[1] + g.kp_xy * (xy_sp[1] - st['pos'][1]) + g.kd_xy * (vel_sp[1] - st['vel'][1])
        amag = math.hypot(ax, ay)
        if amag > g.max_acc:
            ax, ay = ax * g.max_acc / amag, ay * g.max_acc / amag
        # World acceleration -> body forward/left using the current heading.
        yaw = math.radians(st['yaw'])
        fwd = ax * math.cos(yaw) + ay * math.sin(yaw)
        left = -ax * math.sin(yaw) + ay * math.cos(yaw)
        pitch_deg = math.degrees(math.atan2(fwd, G))     # nose down -> accelerate forward
        roll_deg = math.degrees(math.atan2(-left, G))    # roll right -> accelerate right (-left)
        lim = g.max_tilt
        return max(-lim, min(lim, roll_deg)), max(-lim, min(lim, pitch_deg))

    def heading(self, yaw_sp, st):
        """Yaw stick (us) that turns towards heading yaw_sp (deg)."""
        err = (yaw_sp - st['yaw'] + 180.0) % 360.0 - 180.0   # + : need to turn left (CCW)
        rate_ccw = max(-60.0, min(60.0, self.g.kp_yaw * err))
        return RC_MID - rate_to_deflection(rate_ccw) * 500.0  # yaw stick right = clockwise
