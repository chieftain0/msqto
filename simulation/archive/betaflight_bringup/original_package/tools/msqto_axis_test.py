#!/usr/bin/env python3
"""
MSQTO Betaflight SITL ground tests for the custom micro-drone (Phase 7).

  --plan axes   Arms at LOW throttle (default 1150, below airmode start so the
                I-term stays reset on the ground), then applies one gentle stick
                pulse at a time: roll right, pitch forward, yaw right (each 1 s, tiny +20 us,
                with neutral gaps). Records Betaflight motor outputs (MSP) and,
                if a Gazebo log is found, the bridge rotor targets. Prints a
                PASS/FAIL table against the expected rotor pattern for this model.

  --plan hover  ONLY run after "axes" passes. Arms in ANGLE mode and slowly ramps
                throttle to find the lift-off point (estimated altitude > 0.10 m).
                Aborts (throttle low + disarm) if |roll| or |pitch| > 25 deg or
                altitude > 0.6 m. Reports the lift-off throttle and motor value.

Always disarms on exit (Ctrl+C, error, or normal end). Close Configurator and
websockify first: only one client may use TCP 5761.

Expected rotor pattern (model rotors, body FLU; from model.sdf geometry and
spin directions: 0 FL CCW, 1 RR CCW, 2 FR CW, 3 RL CW):
  roll right    -> left rotors 0 (FL), 3 (RL) faster than 1 (RR), 2 (FR)
  pitch forward -> rear rotors 1 (RR), 3 (RL) faster than 0 (FL), 2 (FR)
  yaw right     -> CCW rotors 0, 1 faster than CW rotors 2, 3
                   (a CCW prop's drag torque turns the body clockwise = nose right)
Betaflight motor order is RR, FR, RL, FL = motor 1..4; the bridge maps them to
model rotors 1, 2, 3, 0.
"""
import argparse
import csv
import glob
import os
import re
import socket
import struct
import threading
import time
from datetime import datetime

MSP_STATUS, MSP_MOTOR, MSP_ATTITUDE, MSP_ALTITUDE, MSP_BOXIDS = 101, 104, 108, 109, 119
RC_LOW, RC_MID, RC_HIGH = 1000, 1500, 2000
ROLL, PITCH, THROTTLE, YAW, AUX_ARM, AUX_ANGLE = 0, 1, 2, 3, 4, 5
STICK = 20                           # tiny deflection (us): on the ground the drone cannot rotate,
                                     # so the rate controller keeps pushing; big inputs saturate motors
PULSE_S = 1.0                        # short pulse keeps the differential small
MOTOR_LIMIT = 1450                   # abort if any motor exceeds this during the axes plan
BF_TO_ROTOR = [1, 2, 3, 0]           # BF motor index (RR,FR,RL,FL) -> model rotor
ROTOR_NAMES = {0: 'FL', 1: 'RR', 2: 'FR', 3: 'RL'}

TESTS = [
    # name, channel, stick value, rotors expected to speed up
    ('roll right',    ROLL,  RC_MID + STICK, {0, 3}),
    ('pitch forward', PITCH, RC_MID + STICK, {1, 3}),
    ('yaw right',     YAW,   RC_MID + STICK, {0, 1}),
]


class RcSender(threading.Thread):
    def __init__(self, host, port, period=0.02):
        super().__init__(daemon=True)
        self.addr, self.period = (host, port), period
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lock = threading.Lock()
        self.ch = [RC_MID, RC_MID, RC_LOW, RC_MID] + [RC_LOW] * 12
        self.stop_evt = threading.Event()

    def set(self, idx, val):
        with self.lock:
            self.ch[idx] = int(val)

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

    def safe_disarm(self):
        for idx, val in ((AUX_ARM, RC_LOW), (THROTTLE, RC_LOW), (ROLL, RC_MID),
                         (PITCH, RC_MID), (YAW, RC_MID), (AUX_ANGLE, RC_LOW)):
            self.set(idx, val)
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            self._send()
            time.sleep(self.period)


class Msp:
    def __init__(self, host, port, timeout=1.0):
        self.timeout = timeout
        self.s = socket.create_connection((host, port), timeout=timeout)
        self.s.settimeout(timeout)
        self.buf = b''

    def close(self):
        try:
            self.s.close()
        except OSError:
            pass

    def request(self, cmd):
        self.s.sendall(b'$M<' + bytes([0, cmd, cmd]))
        deadline = time.monotonic() + self.timeout
        while True:
            i = self.buf.find(b'$M')
            if i < 0:
                self.buf = self.buf[-1:]
            else:
                self.buf = self.buf[i:]
                if len(self.buf) >= 5:
                    direction, size, c = self.buf[2:3], self.buf[3], self.buf[4]
                    if len(self.buf) >= 6 + size:
                        data, rck = self.buf[5:5 + size], self.buf[5 + size]
                        self.buf = self.buf[6 + size:]
                        calc = size ^ c
                        for b in data:
                            calc ^= b
                        if calc != rck:
                            continue
                        if direction == b'!' and c == cmd:
                            raise RuntimeError(f'MSP error for cmd {cmd}')
                        if direction == b'>' and c == cmd:
                            return data
                        continue
            if time.monotonic() > deadline:
                raise TimeoutError(f'MSP cmd {cmd} timed out')
            chunk = self.s.recv(4096)
            if not chunk:
                raise ConnectionError('MSP connection closed')
            self.buf += chunk


class Sampler:
    """Reads armed flag, motors, attitude and altitude in one go."""

    def __init__(self, msp):
        self.msp = msp
        boxids = list(msp.request(MSP_BOXIDS))
        if 0 not in boxids:
            raise RuntimeError('ARM box not found in MSP_BOXIDS')
        self.arm_bit = boxids.index(0)

    def read(self):
        st = self.msp.request(MSP_STATUS)
        cycle, _, _, flags = struct.unpack_from('<HHHI', st, 0)
        mot = self.msp.request(MSP_MOTOR)
        motors = list(struct.unpack_from('<4H', mot))
        att = self.msp.request(MSP_ATTITUDE)
        roll, pitch, yaw = struct.unpack_from('<hhh', att)
        alt = self.msp.request(MSP_ALTITUDE)
        alt_cm, = struct.unpack_from('<i', alt)
        return {
            'armed': bool((flags >> self.arm_bit) & 1), 'cycle': cycle,
            'motors': motors, 'roll': roll / 10.0, 'pitch': pitch / 10.0,
            'yaw': float(yaw), 'alt_m': alt_cm / 100.0,
        }


def newest_gz_log():
    logs = sorted(glob.glob(os.path.expanduser('~/msqto_sitl/logs/gz_*.log')), key=os.path.getmtime)
    return logs[-1] if logs else None


GZ_LINE = re.compile(r'^\((\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)\).*\[MSQTO\].*targets=([-\d.e+ ]+?) joint_rad_s=')


def gz_targets_between(path, t_start, t_end):
    """Bridge rotor targets (rad/s, rotor order 0..3) logged between two wall times."""
    rows = []
    if not path:
        return rows
    with open(path, errors='replace') as f:
        for line in f:
            m = GZ_LINE.match(line)
            if not m:
                continue
            ts = datetime.strptime(m.group(1), '%Y-%m-%d %H:%M:%S.%f').timestamp()
            if t_start <= ts <= t_end:
                vals = [float(v) for v in m.group(2).split()]
                if len(vals) == 4:
                    rows.append(vals)
    return rows


def arm(rc, sampler, writer, t0, throttle, angle_mode):
    rc.set(THROTTLE, RC_LOW)
    rc.set(AUX_ANGLE, RC_HIGH if angle_mode else RC_LOW)
    # Betaflight needs the RC link valid for a while, and the arm switch seen OFF
    # after the link recovers, before it accepts arming. Two attempts.
    armed = False
    for attempt in range(2):
        rc.set(AUX_ARM, RC_LOW)
        hold(rc, sampler, writer, t0, 3.0 if attempt == 0 else 2.0, 'pre-arm')
        rc.set(AUX_ARM, RC_HIGH)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            s = log_sample(sampler, writer, t0, rc, 'arming')
            if s['armed']:
                armed = True
                break
            time.sleep(0.1)
        if armed:
            break
    if not armed:
        raise RuntimeError('Betaflight did not arm (check arming flags with `status` in the CLI)')
    rc.set(THROTTLE, throttle)
    print(f'[info] armed; throttle {throttle}, {"ANGLE" if angle_mode else "ACRO"} mode')


def log_sample(sampler, writer, t0, rc, phase):
    s = sampler.read()
    ch = rc.snapshot()
    writer.writerow([f'{time.monotonic() - t0:.3f}', f'{time.time():.3f}', phase,
                     ch[ROLL], ch[PITCH], ch[THROTTLE], ch[YAW], ch[AUX_ARM], ch[AUX_ANGLE],
                     s['armed'], s['cycle'], *s['motors'], s['roll'], s['pitch'], s['yaw'], s['alt_m']])
    return s


def hold(rc, sampler, writer, t0, seconds, phase, poll=0.1, motor_limit=None):
    samples = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        s = log_sample(sampler, writer, t0, rc, phase)
        if motor_limit and max(s['motors']) > motor_limit:
            raise RuntimeError(f'ABORT: motor {max(s["motors"])} > {motor_limit} during "{phase}" '
                               f'(motors {s["motors"]}); stick input too strong for a ground test')
        if not s['armed'] and phase not in ('pre-arm', 'arming', 'disarmed', 'cut'):
            raise RuntimeError(f'Betaflight disarmed unexpectedly during "{phase}"')
        samples.append(s)
        time.sleep(poll)
    return samples


def mean_motors(samples):
    if not samples:
        return [0, 0, 0, 0]
    return [sum(s['motors'][i] for s in samples) / len(samples) for i in range(4)]


def judge(per_rotor, expected_up, min_gap):
    """per_rotor: change vs baseline for model rotors 0..3."""
    up = [per_rotor[r] for r in sorted(expected_up)]
    down = [per_rotor[r] for r in range(4) if r not in expected_up]
    gap = min(up) - max(down)
    return gap >= min_gap, gap


def disarm(rc, sampler, writer, t0, seconds=1.5):
    rc.set(THROTTLE, RC_LOW)
    for ch in (ROLL, PITCH, YAW):
        rc.set(ch, RC_MID)
    rc.set(AUX_ARM, RC_LOW)
    hold(rc, sampler, writer, t0, seconds, 'disarmed')


def plan_axes(rc, sampler, writer, t0, args):
    # Each axis gets its own arm -> baseline -> pulse -> disarm cycle. On the
    # ground the drone cannot rotate, so the controller's correction keeps
    # building; re-arming resets it so axes don't contaminate each other.
    results, base_bf = [], None
    for name, ch, val, expected_up in TESTS:
        arm(rc, sampler, writer, t0, args.throttle, angle_mode=False)
        base = hold(rc, sampler, writer, t0, 1.5, 'baseline', poll=0.05)
        base_bf = mean_motors(base[10:])
        rc.set(ch, val)
        w0 = time.time()
        samples = hold(rc, sampler, writer, t0, PULSE_S, name, poll=0.05, motor_limit=MOTOR_LIMIT)
        w1 = time.time()
        disarm(rc, sampler, writer, t0)
        bf = mean_motors(samples[2:])          # skip the first ~0.1 s transition
        bf_delta = [bf[i] - base_bf[i] for i in range(4)]
        rotor_delta = [0.0] * 4
        for i in range(4):
            rotor_delta[BF_TO_ROTOR[i]] = bf_delta[i]
        ok_bf, gap_bf = judge(rotor_delta, expected_up, args.min_gap)
        gz = gz_targets_between(args.gz_log, w0 + 0.1, w1 + 0.3)
        gz_result = None
        if gz:
            gz_mean = [sum(r[k] for r in gz) / len(gz) for k in range(4)]
            gz_res, gz_gap = judge(gz_mean, expected_up, 1e-6)
            gz_result = (gz_res, gz_mean)
        results.append((name, expected_up, rotor_delta, ok_bf, gap_bf, gz_result))
    return base_bf, results


def plan_hover(rc, sampler, writer, t0, args):
    arm(rc, sampler, writer, t0, RC_LOW, angle_mode=True)
    hold(rc, sampler, writer, t0, 1.0, 'armed-idle')
    ground = hold(rc, sampler, writer, t0, 1.0, 'ground-ref')
    alt0 = sum(s['alt_m'] for s in ground) / len(ground)
    throttle, liftoff = RC_LOW, None
    while throttle < args.max_throttle:
        throttle += 5
        rc.set(THROTTLE, throttle)
        for s in hold(rc, sampler, writer, t0, 0.25, 'ramp', poll=0.05):
            if abs(s['roll']) > 25 or abs(s['pitch']) > 25:
                raise RuntimeError(f'ABORT: attitude roll={s["roll"]} pitch={s["pitch"]} at throttle {throttle}')
            if s['alt_m'] - alt0 > 0.6:
                raise RuntimeError(f'ABORT: climbed above 0.6 m at throttle {throttle}')
            if liftoff is None and s['alt_m'] - alt0 > 0.10:
                liftoff = (throttle, s)
        if liftoff:
            break
    rc.set(THROTTLE, RC_LOW)
    hold(rc, sampler, writer, t0, 1.5, 'cut')
    return alt0, liftoff, throttle


def main():
    ap = argparse.ArgumentParser(description='MSQTO Betaflight SITL ground tests')
    ap.add_argument('--plan', choices=['axes', 'hover'], default='axes')
    ap.add_argument('--throttle', type=int, default=1150, help='axes plan throttle (keep low)')
    ap.add_argument('--max-throttle', type=int, default=1850, help='hover plan ramp limit')
    ap.add_argument('--min-gap', type=float, default=2.0,
                    help='min motor difference (BF units) between expected-up and other rotors')
    ap.add_argument('--gz-log', default=None, help='Gazebo log to read bridge targets from (default: newest)')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--log-dir', default=os.path.expanduser('~/msqto_sitl/logs'))
    args = ap.parse_args()
    if args.gz_log is None:
        args.gz_log = newest_gz_log()
    if args.plan == 'axes' and args.throttle > 1250:
        ap.error('axes plan is a ground test: keep --throttle at or below 1250')

    os.makedirs(args.log_dir, exist_ok=True)
    log_path = os.path.join(args.log_dir, f'test_{args.plan}_{time.strftime("%Y%m%d_%H%M%S")}.csv')
    rc = RcSender(args.host, 9004)
    rc.start()
    msp = None
    try:
        msp = Msp(args.host, 5761)
        sampler = Sampler(msp)
        print(f'[info] logging to {log_path}')
        print(f'[info] Gazebo log: {args.gz_log or "not found (bridge targets will be skipped)"}')
        with open(log_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'wall', 'phase', 'rc_roll', 'rc_pitch', 'rc_thr', 'rc_yaw', 'rc_arm',
                        'rc_angle', 'armed', 'cycle_us', 'm1_RR', 'm2_FR', 'm3_RL', 'm4_FL',
                        'roll_deg', 'pitch_deg', 'yaw_deg', 'alt_m'])
            t0 = time.monotonic()
            if args.plan == 'axes':
                base_bf, results = plan_axes(rc, sampler, w, t0, args)
                print('\n===== AXIS TEST REPORT =====')
                print(f'Baseline motors (BF RR,FR,RL,FL): {[round(v, 1) for v in base_bf]}')
                all_ok = True
                for name, expected_up, rotor_delta, ok_bf, gap, gz in results:
                    exp = ', '.join(f'{r}({ROTOR_NAMES[r]})' for r in sorted(expected_up))
                    deltas = '  '.join(f'r{r}({ROTOR_NAMES[r]}) {rotor_delta[r]:+6.1f}' for r in range(4))
                    print(f'\n{name.upper():14s} expect faster: rotors {exp}')
                    print(f'  BF motor change by model rotor: {deltas}')
                    print(f'  Betaflight mixer -> rotor mapping: {"PASS" if ok_bf else "FAIL"} (gap {gap:+.1f})')
                    if gz:
                        gz_ok, gz_mean = gz
                        print(f'  Gazebo bridge targets (rad/s): {[round(v) for v in gz_mean]} -> '
                              f'{"PASS" if gz_ok else "FAIL"}')
                    else:
                        print('  Gazebo bridge targets: no 1 Hz [MSQTO] sample fell inside this 1 s pulse (rerun to catch one)')
                    all_ok = all_ok and ok_bf and (gz is None or gz[0])
                print(f'\nOVERALL: {"PASS - mixer, motor order and spin directions consistent" if all_ok else "FAIL - do not fly; send this report"}')
            else:
                alt0, liftoff, last_thr = plan_hover(rc, sampler, w, t0, args)
                print('\n===== HOVER SWEEP REPORT =====')
                if liftoff:
                    thr, s = liftoff
                    print(f'Lift-off at throttle {thr} (alt +{s["alt_m"] - alt0:.2f} m), '
                          f'motors {s["motors"]}, roll {s["roll"]:.1f}, pitch {s["pitch"]:.1f}')
                else:
                    print(f'No lift-off up to throttle {last_thr}')
    except KeyboardInterrupt:
        print('\n[info] Ctrl+C')
    except Exception as e:
        print(f'\n[error] {e}')
    finally:
        rc.safe_disarm()
        rc.stop_evt.set()
        if msp:
            msp.close()
        print(f'[info] disarmed. CSV: {log_path}')


if __name__ == '__main__':
    main()
