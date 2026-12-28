"""One stationary, planar reference for the live forward5 run (no ROS imports)."""
from collections import deque
from math import atan2, cos, sin

import numpy as np
from scipy.spatial.distance import pdist
from scipy.spatial.transform import Rotation


class StartupOrigin:
    WINDOW = 2.0
    MIN_FRAMES = 16
    MAX_GAP = .30
    MAX_SPAN = .02
    MAX_TURN = np.deg2rad(1.)

    def __init__(self):
        self.samples = deque(maxlen=512)
        self.xy = None
        self.message = '等待连续里程计'

    @property
    def locked(self):
        return self.xy is not None

    @property
    def remaining(self):
        if self.locked: return 0.
        if not self.samples: return self.WINDOW
        first,last=self.samples[0],self.samples[-1]
        return max(0.,self.WINDOW-min(last[0]-first[0],last[1]-first[1]))

    def interrupt(self, reason):
        # A dropout must never change an established origin.
        self.samples.clear()
        self.message = reason

    def observe(self, stamp, now, xy, yaw):
        """Require both measurement and elapsed time. A queued burst cannot qualify."""
        if self.locked:
            return
        if not np.isfinite([stamp, now, *xy, yaw]).all():
            self.interrupt('里程计数据无效')
            return
        samples = self.samples
        if samples:
            dt = stamp - samples[-1][0]
            if not 0 < dt <= self.MAX_GAP or not 0 <= now-samples[-1][1] <= self.MAX_GAP:
                self.interrupt('里程计不连续')
        samples.append((stamp, now, *xy, yaw))
        def span(i):
            return min(stamp-samples[i][0], now-samples[i][1])
        while len(samples) > 1 and span(1) >= self.WINDOW:
            samples.popleft()
        if span(0) < self.WINDOW or len(samples) < self.MIN_FRAMES:
            self.message = (f'静止采样还需 {np.ceil(self.remaining*10)/10:.1f} 秒，'
                            f'已采 {len(samples)} 帧，至少 {self.MIN_FRAMES} 帧')
            return
        data = np.asarray(samples)
        positions = data[:, 2:4]
        headings = np.unwrap(data[:, 4])
        spread = pdist(positions).max()
        turn = np.ptp(headings)
        self.message = (f'位置跨度 {100*spread:.2f}/{100*self.MAX_SPAN:g} cm，'
                        f'航向跨度 {np.degrees(turn):.2f}/{np.degrees(self.MAX_TURN):g} 度')
        if spread > self.MAX_SPAN or turn > self.MAX_TURN:
            return
        self.xy = positions.mean(axis=0)
        self.yaw = atan2(np.sin(headings).mean(), np.cos(headings).mean())
        c, s = cos(self.yaw), sin(self.yaw)
        self.rotation = np.array([[c, s], [-s, c]])
        self.inverse_heading = Rotation.from_rotvec([0., 0., -self.yaw])
        self.stamp = stamp
        samples.clear()

    def local_xy(self, xy):
        return (np.asarray(xy) - self.xy) @ self.rotation.T

    def transform(self, pose, twist):
        """Change a private copy of Point-LIO odometry to the locked frame."""
        p, q = pose.position, pose.orientation
        p.x, p.y = self.local_xy([p.x, p.y]).tolist()
        result = self.inverse_heading * Rotation.from_quat([q.x, q.y, q.z, q.w])
        q.x, q.y, q.z, q.w = result.as_quat().tolist()
        # This Point-LIO publishes estimator.kf.x.velocity in its world axes.
        # Body angular rates and the calibrated height remain unchanged.
        v = twist.linear
        v.x, v.y = (self.rotation @ [v.x, v.y]).tolist()
