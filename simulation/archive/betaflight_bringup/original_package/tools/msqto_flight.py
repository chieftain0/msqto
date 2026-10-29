#!/usr/bin/env python3
"""
MSQTO outer-loop flight controller for Betaflight SITL + Gazebo (custom msqto_1003).

Betaflight stabilises attitude in ANGLE mode; this script "flies the sticks":
  * altitude hold  -> throttle around the hover point (PID on height error)
  * position hold  -> roll/pitch angle commands (PD on position error)
  * heading hold   -> yaw-rate command
It reads ground-truth state from the bridge (UDP 9005, like an indoor motion-capture
system), sends RC on UDP 9004, and reads Betaflight's ARMED flag over MSP (TCP 5761).

Missions (positions relative to the take-off point, heights above the ground):
  check      take off to 0.5 m, hold, RECOVERY CHECK (+-5 deg roll/pitch steps:
             must tilt the commanded way and return level), land.   <- run first
  hover      1.0 m, hold 10 s, land                       (like the old hover mission)
  rise       1.0 -> 1.4 -> 0.6 -> 1.0 m, land             (like the old rise mission)
  waypoints  0.5 m square at 1.0 m, back home, land       (like the old waypoints mission)

Safety: aborts (throttle cut + disarm) on tilt > 30 deg, stale state (> 0.3 s),
unexpected disarm, or > 0.8 m above the highest setpoint.
Ctrl+C cuts throttle and disarms immediately (it is a simulation).
Close Betaflight Configurator first (only one MSP client on TCP 5761).
"""
import argparse
import csv
import math
import os
import socket
import struct
import threading
import time

RC_LOW, RC_MID, RC_HIGH = 1000, 1500, 2000
ROLL, PITCH, THROTTLE, YAW, AUX_ARM, AUX_ANGLE = 0, 1, 2, 3, 4, 5
ANGLE_LIMIT_DEG = 60.0        # Betaflight angle_limit (ANGLE mode)
# Betaflight ACTUAL rates with expo 0 (your config, all axes: rc_rate 7, srate 67):
#   rate(x) = CENTER*x + (MAX-CENTER)*x*|x|   (deg/s, x = stick deflection -1..1)
# ANGLE mode target angle = ANGLE_LIMIT_DEG * rate(x) / MAX.  Not linear!
RATE_CENTER_DPS = 70.0
RATE_MAX_DPS = 670.0
MSP_STATUS, MSP_ATTITUDE, MSP_BOXIDS = 101, 108, 119
G = 9.81


# ----------------------------------------------------------------------------- I/O
class RcSender(threading.Thread):
    def __init__(self, port=9004, period=0.02):
        super().__init__(daemon=True)
        self.addr, self.period = ('127.0.0.1', port), period
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lock = threading.Lock()
        self.ch = [RC_MID, RC_MID, RC_LOW, RC_MID] + [RC_LOW] * 12
        self.stop_evt = threading.Event()

    def set(self, **kw):
        idx = {'roll': ROLL, 'pitch': PITCH, 'throttle': THROTTLE, 'yaw': YAW,
               'arm': AUX_ARM, 'angle': AUX_ANGLE}
        with self.lock:
            for k, v in kw.items():
                self.ch[idx[k]] = int(round(min(max(v, 1000), 2000)))

    def snapshot(self):
        with self.lock:
            return list(self.ch)

    def _send(self):
        self.sock.sendto(struct.pack('<d16H', time.time(), *self.snapshot()), self.addr)

    def run(self):
        nxt = time.monotonic()
        while not self.stop_evt.is_set():
            self._send()
            nxt += self.period
            time.sleep(max(0.0, nxt - time.monotonic()))

    def kill(self):
        self.set(throttle=RC_LOW, roll=RC_MID, pitch=RC_MID, yaw=RC_MID, arm=RC_LOW)
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            self._send()
            time.sleep(self.period)


class Truth(threading.Thread):
    """Latest ground-truth state from the bridge: '<14d' = t, pos ENU, vel ENU, quat wxyz, body rates FLU."""

    def __init__(self, port=9005):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', port))
        self.sock.settimeout(0.2)
        self.lock = threading.Lock()
        self.state, self.rx_time = None, 0.0

    def run(self):
        while True:
            try:
                data = self.sock.recv(256)
            except socket.timeout:
                continue
            if len(data) != 112:
                continue
            v = struct.unpack('<14d', data)
            w, x, y, z = v[7:11]
            st = {
                't': v[0], 'pos': v[1:4], 'vel': v[4:7], 'rates': v[11:14],
                'roll': math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))),
                'pitch': math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))),
                'yaw': math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))),
            }
            with self.lock:
                self.state, self.rx_time = st, time.monotonic()

    def get(self):
        with self.lock:
            return self.state, time.monotonic() - self.rx_time


class ArmedMonitor(threading.Thread):
    """Polls Betaflight's ARMED flag over MSP (the only MSP client)."""

    def __init__(self, port=5761):
        super().__init__(daemon=True)
        self.s = socket.create_connection(('127.0.0.1', port), timeout=1.0)
        self.s.settimeout(1.0)
        self.buf = b''
        boxids = list(self._req(MSP_BOXIDS))
        self.arm_bit = boxids.index(0)
        self.armed, self.ok = False, True
        self.bf_roll = self.bf_pitch = self.bf_yaw = 0.0

    def _req(self, cmd):
        self.s.sendall(b'$M<' + bytes([0, cmd, cmd]))
        deadline = time.monotonic() + 1.0
        while True:
            i = self.buf.find(b'$M')
            if i >= 0:
                self.buf = self.buf[i:]
                if len(self.buf) >= 5:
                    size, c = self.buf[3], self.buf[4]
                    if len(self.buf) >= 6 + size:
                        data, rck, d = self.buf[5:5 + size], self.buf[5 + size], self.buf[2:3]
                        self.buf = self.buf[6 + size:]
                        ck = size ^ c
                        for b in data:
                            ck ^= b
                        if ck == rck and d == b'>' and c == cmd:
                            return data
                        continue
            else:
                self.buf = self.buf[-1:]
            if time.monotonic() > deadline:
                raise TimeoutError(f'MSP {cmd} timeout')
            chunk = self.s.recv(4096)
            if not chunk:
                raise ConnectionError('MSP closed')
            self.buf += chunk

    def run(self):
        while True:
            try:
                st = self._req(MSP_STATUS)
                flags, = struct.unpack_from('<I', st, 6)
                self.armed = bool((flags >> self.arm_bit) & 1)
                att = self._req(MSP_ATTITUDE)
                r, p_, y = struct.unpack_from('<hhh', att)
                self.bf_roll, self.bf_pitch, self.bf_yaw = r / 10.0, p_ / 10.0, float(y)
            except Exception:
                self.ok = False
                return
            time.sleep(0.05)


# ----------------------------------------------------------------------- control
class Abort(Exception):
    pass


class Controller:
    def __init__(self, args):
        self.a = args
        self.iz = 0.0

    def reset(self):
        self.iz = 0.0

    def altitude(self, z_sp, vz_sp, st, dt):
        ez = z_sp - st['pos'][2]
        evz = vz_sp - st['vel'][2]
        self.iz = max(-150.0, min(150.0, self.iz + self.a.ki_z * ez * dt))
        thr = self.a.hover + self.a.kp_z * ez + self.a.kd_z * evz + self.iz
        tilt = math.cos(math.radians(st['roll'])) * math.cos(math.radians(st['pitch']))
        thr = RC_LOW + (thr - RC_LOW) / max(0.7, tilt)
        return max(self.a.thr_min_air, min(self.a.thr_max, thr))

    def position(self, xy_sp, st):
        ax = self.a.kp_xy * (xy_sp[0] - st['pos'][0]) - self.a.kd_xy * st['vel'][0]
        ay = self.a.kp_xy * (xy_sp[1] - st['pos'][1]) - self.a.kd_xy * st['vel'][1]
        amag = math.hypot(ax, ay)
        if amag > self.a.max_acc:
            ax, ay = ax * self.a.max_acc / amag, ay * self.a.max_acc / amag
        yaw = math.radians(st['yaw'])
        fwd = ax * math.cos(yaw) + ay * math.sin(yaw)
        left = -ax * math.sin(yaw) + ay * math.cos(yaw)
        pitch_deg = math.degrees(math.atan2(fwd, G))     # nose down -> accelerate forward
        roll_deg = math.degrees(math.atan2(-left, G))    # roll right -> accelerate right (-left)
        lim = self.a.max_tilt
        return max(-lim, min(lim, roll_deg)), max(-lim, min(lim, pitch_deg))

    def heading(self, yaw_sp, st):
        err = (yaw_sp - st['yaw'] + 180.0) % 360.0 - 180.0   # +err: need to turn left (CCW)
        rate_ccw = max(-60.0, min(60.0, self.a.kp_yaw * err))
        return RC_MID - rate_to_deflection(rate_ccw) * 500.0    # yaw stick right = clockwise


def rate_to_deflection(rate_dps):
    """Invert Betaflight's ACTUAL-rates curve: stick deflection x (-1..1) giving rate_dps."""
    a = RATE_MAX_DPS - RATE_CENTER_DPS
    r = min(abs(rate_dps), RATE_MAX_DPS)
    x = (-RATE_CENTER_DPS + math.sqrt(RATE_CENTER_DPS ** 2 + 4 * a * r)) / (2 * a)
    return math.copysign(x, rate_dps)


def angle_to_stick(deg):
    """Stick value (us) that makes Betaflight ANGLE mode target `deg` degrees."""
    return RC_MID + rate_to_deflection(deg / ANGLE_LIMIT_DEG * RATE_MAX_DPS) * 500.0


# ------------------------------------------------------------------------ flight
class Flight:
    def __init__(self, args):
        self.a = args
        self.rc = RcSender()
        self.truth = Truth()
        self.ctl = Controller(args)
        self.log_rows, self.events = [], []
        self.home = None
        self.ground_z = None
        self.yaw_sp = None
        self.t0 = None
        self.ceiling = 0.0
        self.airborne = False

    # -- helpers
    def state(self):
        st, age = self.truth.get()
        if st is None or age > 0.3:
            raise Abort(f'ground-truth state stale ({age:.2f} s); is bridge v3 running?')
        return st

    def note(self, msg):
        t = time.monotonic() - self.t0
        self.events.append((t, msg))
        print(f'[{t:6.1f}s] {msg}')

    def log(self, phase, st, sp, rc):
        self.log_rows.append([
            f'{time.monotonic() - self.t0:.3f}', phase,
            f'{sp[0]:.3f}', f'{sp[1]:.3f}', f'{sp[2]:.3f}',
            *(f'{v:.4f}' for v in st['pos']), *(f'{v:.4f}' for v in st['vel']),
            f'{st["roll"]:.2f}', f'{st["pitch"]:.2f}', f'{st["yaw"]:.2f}',
            rc[ROLL], rc[PITCH], rc[THROTTLE], rc[YAW], int(self.mon.armed),
            self.mon.bf_roll, self.mon.bf_pitch, self.mon.bf_yaw])

    def safety(self, st, allow_tilt=30.0):
        if abs(st['roll']) > allow_tilt or abs(st['pitch']) > allow_tilt:
            raise Abort(f'tilt roll={st["roll"]:.1f} pitch={st["pitch"]:.1f} deg exceeds {allow_tilt}')
        if st['pos'][2] - self.ground_z > self.ceiling + 0.8:
            raise Abort(f'altitude {st["pos"][2] - self.ground_z:.2f} m above ceiling')
        if self.airborne and not self.mon.armed:
            raise Abort('Betaflight disarmed unexpectedly')
        if not self.mon.ok:
            raise Abort('MSP connection lost')

    def fly(self, seconds, phase, target, *, z_rate=None, override=None, judge=None):
        """Fly towards target (x, y, h above ground) for `seconds`.
        z_rate: move the height setpoint at this rate (m/s) towards target instead of stepping.
        override: dict(roll=deg or None, pitch=deg or None) replaces the position controller per axis."""
        dt = 1.0 / self.a.rate
        end = time.monotonic() + seconds
        nxt = time.monotonic()
        x_sp, y_sp, h_target = self.home[0] + target[0], self.home[1] + target[1], target[2]
        while time.monotonic() < end:
            st = self.state()
            h = st['pos'][2] - self.ground_z
            if z_rate is None:
                self.h_sp = h_target
                vz_sp = 0.0
            else:
                step = z_rate * dt
                if abs(h_target - self.h_sp) <= step:
                    self.h_sp, vz_sp = h_target, 0.0
                else:
                    sgn = 1 if h_target > self.h_sp else -1
                    self.h_sp += sgn * step
                    vz_sp = sgn * z_rate
            thr = self.ctl.altitude(self.ground_z + self.h_sp, vz_sp, st, dt)
            roll_deg, pitch_deg = self.ctl.position((x_sp, y_sp), st)
            if override:
                if override.get('roll') is not None:
                    roll_deg = override['roll']
                if override.get('pitch') is not None:
                    pitch_deg = override['pitch']
            self.rc.set(throttle=thr, roll=angle_to_stick(roll_deg), pitch=angle_to_stick(pitch_deg),
                        yaw=self.ctl.heading(self.yaw_sp, st))
            if h > 0.08:
                self.airborne = True
            self.safety(st)
            self.log(phase, st, (x_sp, y_sp, self.ground_z + self.h_sp), self.rc.snapshot())
            if judge:
                judge(st)
            nxt += dt
            time.sleep(max(0.0, nxt - time.monotonic()))
        return self.state()

    # -- phases
    def preflight(self):
        self.truth.start()
        self.rc.start()
        deadline = time.monotonic() + 5.0
        while self.truth.get()[0] is None:
            if time.monotonic() > deadline:
                raise Abort('no ground-truth packets on UDP 9005 (install bridge v3 and restart Gazebo)')
            time.sleep(0.05)
        self.mon = ArmedMonitor()
        self.mon.start()
        st = self.state()
        self.home = st['pos'][:2]
        self.ground_z = st['pos'][2]
        self.yaw_sp = st['yaw']
        self.h_sp = 0.0
        self.note(f'ground z={self.ground_z:.4f} m, heading {self.yaw_sp:.1f} deg')

    def arm(self):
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
        raise Abort('Betaflight would not arm (check `status` arming flags in the CLI)')

    def takeoff(self, h):
        self.ceiling = max(self.ceiling, h)
        self.ctl.reset()
        self.note(f'take-off to {h:.2f} m')
        self.fly(h / self.a.climb_rate + 1.0, 'takeoff', (0.0, 0.0, h), z_rate=self.a.climb_rate)

    def land(self):
        self.note('landing')
        dt = 1.0 / self.a.rate
        settled = 0.0
        nxt = time.monotonic()
        while True:
            st = self.state()
            target_h = -0.3        # descend through the ground; stop when settled
            self.h_sp = max(target_h, self.h_sp - self.a.land_rate * dt)
            thr = self.ctl.altitude(self.ground_z + self.h_sp, -self.a.land_rate, st, dt)
            h = st['pos'][2] - self.ground_z
            if h < 0.03:
                thr = min(thr, self.a.hover - 150)
            roll_deg, pitch_deg = self.ctl.position((self.home[0] + self.cur_xy[0], self.home[1] + self.cur_xy[1]), st)
            self.rc.set(throttle=thr, roll=angle_to_stick(roll_deg), pitch=angle_to_stick(pitch_deg),
                        yaw=self.ctl.heading(self.yaw_sp, st))
            self.safety(st)
            self.log('land', st, (self.home[0], self.home[1], self.ground_z + self.h_sp), self.rc.snapshot())
            settled = settled + dt if (h < 0.01 and abs(st['vel'][2]) < 0.05) else 0.0
            if settled > 0.5:
                break
            nxt += dt
            time.sleep(max(0.0, nxt - time.monotonic()))
        self.rc.set(throttle=RC_LOW, roll=RC_MID, pitch=RC_MID, yaw=RC_MID)
        time.sleep(0.3)
        self.rc.set(arm=RC_LOW)
        self.airborne = False
        time.sleep(0.5)
        self.note(f'landed and disarmed (armed flag now {self.mon.armed})')

    def goto(self, x, y, h, hold, phase):
        self.ceiling = max(self.ceiling, h)
        self.cur_xy = (x, y)
        self.note(f'{phase}: go to x={x:+.2f} y={y:+.2f} h={h:.2f} m, hold {hold:.0f} s')
        st = self.fly(hold, phase, (x, y, h), z_rate=self.a.climb_rate)
        err = math.dist((st['pos'][0] - self.home[0], st['pos'][1] - self.home[1], st['pos'][2] - self.ground_z), (x, y, h))
        self.note(f'  reached within {err * 100:.1f} cm')
        return err

    def recovery_check(self, h):
        """+-5 deg steps on roll then pitch. Must tilt the commanded way and return level."""
        results = []
        for axis in ('roll', 'pitch'):
            for sign in (+1, -1):
                cmd = 5.0 * sign
                peak = {'v': 0.0}

                def judge(st, axis=axis):
                    if abs(st[axis]) > abs(peak['v']):
                        peak['v'] = st[axis]
                self.fly(0.8, f'step {axis} {cmd:+.0f}', (0.0, 0.0, h),
                         override={axis: cmd}, judge=judge)
                st = self.fly(2.5, 'recover', (0.0, 0.0, h))
                tilted_right_way = peak['v'] * sign > 2.0
                recovered = abs(st[axis]) < 2.0
                ok = tilted_right_way and recovered
                results.append((axis, cmd, peak['v'], st[axis], ok))
                self.note(f'  {axis} step {cmd:+.0f} deg: peak {peak["v"]:+.1f} deg, '
                          f'after 2.5 s {st[axis]:+.1f} deg -> {"PASS" if ok else "FAIL"}')
                if not ok:
                    raise Abort(f'recovery check FAILED on {axis} {cmd:+.0f} deg; do not fly missions')
        return results

    def save(self, name):
        os.makedirs(self.a.log_dir, exist_ok=True)
        path = os.path.join(self.a.log_dir, f'flight_{name}_{time.strftime("%Y%m%d_%H%M%S")}.csv')
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'phase', 'sp_x', 'sp_y', 'sp_z', 'x', 'y', 'z', 'vx', 'vy', 'vz',
                        'roll_deg', 'pitch_deg', 'yaw_deg', 'rc_roll', 'rc_pitch', 'rc_thr', 'rc_yaw', 'armed', 'bf_roll', 'bf_pitch', 'bf_yaw'])
            w.writerows(self.log_rows)
        return path

    # -- missions
    def run(self, mission):
        self.t0 = time.monotonic()
        self.cur_xy = (0.0, 0.0)
        self.preflight()
        self.arm()
        if mission == 'check':
            self.takeoff(0.5)
            self.goto(0, 0, 0.5, 3, 'hold')
            self.note('recovery check (+-5 deg steps)')
            self.recovery_check(0.5)
            self.land()
        elif mission == 'hover':
            self.takeoff(1.0)
            self.goto(0, 0, 1.0, 10, 'hold')
            self.land()
        elif mission == 'rise':
            self.takeoff(1.0)
            for h in (1.0, 1.4, 0.6, 1.0):
                self.goto(0, 0, h, 5, 'rise')
            self.land()
        elif mission == 'waypoints':
            self.takeoff(1.0)
            self.goto(0, 0, 1.0, 3, 'hold')
            for x, y in ((0.5, 0.0), (0.5, 0.5), (0.0, 0.5), (0.0, 0.0)):
                self.goto(x, y, 1.0, 4, 'waypoint')
            self.land()


def main():
    ap = argparse.ArgumentParser(description='MSQTO outer-loop flight controller')
    ap.add_argument('mission', choices=['check', 'hover', 'rise', 'waypoints'])
    ap.add_argument('--hover', type=float, default=1640, help='hover throttle (us); lift-off was 1660')
    ap.add_argument('--kp-z', type=float, default=130.0)
    ap.add_argument('--ki-z', type=float, default=40.0)
    ap.add_argument('--kd-z', type=float, default=100.0)
    ap.add_argument('--kp-xy', type=float, default=1.2)
    ap.add_argument('--kd-xy', type=float, default=1.6)
    ap.add_argument('--kp-yaw', type=float, default=2.0)
    ap.add_argument('--max-acc', type=float, default=2.0, help='m/s^2 horizontal')
    ap.add_argument('--max-tilt', type=float, default=12.0, help='deg')
    ap.add_argument('--thr-min-air', type=float, default=1150)
    ap.add_argument('--thr-max', type=float, default=1850)
    ap.add_argument('--climb-rate', type=float, default=0.3)
    ap.add_argument('--land-rate', type=float, default=0.25)
    ap.add_argument('--rate', type=float, default=50.0, help='control loop Hz')
    ap.add_argument('--log-dir', default=os.path.expanduser('~/msqto_sitl/logs'))
    args = ap.parse_args()

    fl = Flight(args)
    status = 'COMPLETE'
    try:
        fl.run(args.mission)
    except Abort as e:
        status = f'ABORTED: {e}'
    except KeyboardInterrupt:
        status = 'ABORTED: Ctrl+C'
    except Exception as e:
        status = f'ABORTED (error): {e}'
    finally:
        fl.rc.kill()
        if fl.t0 is not None and fl.log_rows:
            path = fl.save(args.mission)
            print(f'[info] CSV: {path}')
        print(f'\n===== MISSION {args.mission.upper()}: {status} =====')


if __name__ == '__main__':
    main()
