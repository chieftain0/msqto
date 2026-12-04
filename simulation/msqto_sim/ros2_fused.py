"""Step B: fly on robot_localization's map EKF, which fuses the ORIGINAL sparse-gslam's pose:
fly.py waypoints ... --estimator graphslam-original --attitude ros2 --position ros2

  ToF estimate (guide 4)  -- body velocity vx, vy, every control step --------+
  original sparse-gslam   -- corrected pose x, y, yaw per SLAM frame (7.5 Hz) -+-> ZeroMQ tcp 5612
                                                                                 -> ros2_localization:
       map EKF (robot_localization, ekf.yaml: ekf_map_node) = IMU yaw rate + velocity + SLAM pose
  <- ZeroMQ tcp 5611: the map EKF's x, y, yaw, vx, vy  ->  what the controller flies on

Unchanged underneath: OriginalGraphSlamSource still feeds the original its frames with the
guide-4 odometry (feeding it the odom EKF's odometry instead is step C), and Ros2Attitude
still gives roll / pitch / yaw from the odom EKF (no SLAM in it, so it never jumps).
Before the original's first answer (its first multiscan, ~2 s) the odometry pose is sent
as the SLAM pose, so the map EKF starts where the drone is.
If the map EKF's output stops coming (> stale_s old), we fly on the original's corrected
pose, as without --position ros2 (counted in ekf_fallback).
"""
import math


class Ros2FusedSource:
    def __init__(self, slam, ros2, stale_s=0.5):
        self.slam, self.ros2, self.stale_s = slam, ros2, stale_s
        self.n_sent = 0                 # SLAM answers forwarded
        self.frames_seen = 0
        self.fallbacks = 0
        self.last = None                # (state flown on, SLAM-corrected state, EKF tuple or None)
        self.LOG_COLUMNS = list(slam.LOG_COLUMNS) + ['slam_x', 'slam_y', 'slam_yaw',
                                                     'ekf_x', 'ekf_y', 'ekf_yaw', 'ekf_age', 'ekf_fallback']

    def start(self):
        self.slam.start()

    def true_state(self):
        return self.slam.true_state()

    def save(self, log_path):
        return self.slam.save(log_path)

    def get(self):
        st, age = self.slam.get()
        if st is None:
            return None, age
        t = st['t']
        yaw = math.radians(st['yaw'])
        c, s = math.cos(yaw), math.sin(yaw)
        vx, vy = st['vel'][0], st['vel'][1]
        self.ros2.send_b(0, t, c * vx + s * vy, -s * vx + c * vy)        # world -> body
        answers = self.slam.answers
        while self.n_sent < len(answers):
            ta, xa, ya, yawa = answers[self.n_sent][:4]
            self.ros2.send_b(1, ta, xa, ya, yawa)
            self.n_sent += 1
        if not answers and self.slam.frames_tried != self.frames_seen:  # start-up anchor
            self.frames_seen = self.slam.frames_tried
            self.ros2.send_b(1, t, st['pos'][0], st['pos'][1], yaw)
        with self.ros2.lock:
            f = self.ros2.fused
        if f is None or t - f[0] > self.stale_s:
            self.fallbacks += 1
            self.last = (st, st, None)
            return st, age
        _, x, y, fyaw, bvx, bvy = f
        c, s = math.cos(fyaw), math.sin(fyaw)
        out = dict(st)
        out['pos'] = (x, y, st['pos'][2])
        out['vel'] = (c * bvx - s * bvy, s * bvx + c * bvy, st['vel'][2])
        out['yaw'] = math.degrees(fyaw)
        self.last = (out, st, f)
        return out, age

    def log_values(self):
        vals = list(self.slam.log_values())
        if self.last is None:
            return vals + ['nan'] * 7 + [str(self.fallbacks)]
        _, sl, f = self.last
        vals += [f'{sl["pos"][0]:.4f}', f'{sl["pos"][1]:.4f}', f'{sl["yaw"]:.2f}']
        if f is None:
            return vals + ['nan'] * 4 + [str(self.fallbacks)]
        return vals + [f'{f[1]:.4f}', f'{f[2]:.4f}', f'{math.degrees(f[3]):.2f}',
                       f'{max(0.0, sl["t"] - f[0]):.3f}', str(self.fallbacks)]
