"""Startup-frame regression with no ROS, hardware or motion commands."""
import math
from types import SimpleNamespace as NS
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from forward_origin import StartupOrigin
from forward_grid import filter_dense


OFFSET = np.array([.019, .094])


def feed(origin, i, xy=OFFSET, yaw=0., arrival=None):
    t = 10 + i/10
    origin.observe(t, t if arrival is None else arrival, xy, yaw)


class OriginTest(unittest.TestCase):
    def test_stationary_countdown_tracks_slower_clock(self):
        frame=StartupOrigin()
        for i in range(16):
            feed(frame,i,arrival=10+.08*i)
        self.assertAlmostEqual(frame.remaining,.8)
        frame.interrupt('断流')
        self.assertEqual(frame.remaining,frame.WINDOW)
        for i in range(21): feed(frame,i)
        self.assertTrue(frame.locked)
        self.assertEqual(frame.remaining,0.)

    def test_fixed_offset_and_no_relock(self):
        frame = StartupOrigin()
        for i in range(20):
            feed(frame, i)
        self.assertFalse(frame.locked)
        feed(frame, 20)
        self.assertTrue(frame.locked)
        self.assertGreater(np.linalg.norm(OFFSET), .07)
        np.testing.assert_allclose(frame.local_xy(OFFSET), 0, atol=1e-12)
        frame.interrupt('test dropout')
        for i in range(40, 72):
            feed(frame, i, OFFSET+[.08, 0], .1)
        self.assertGreater(np.linalg.norm(frame.local_xy(OFFSET+[.08, 0])), .07)
        self.assertEqual(frame.yaw, 0.)

    def test_drift_rotation_and_recovery(self):
        for dx, dyaw in ((.002, 0.), (0., .002)):
            frame = StartupOrigin()
            for i in range(60):
                feed(frame, i, OFFSET+[dx*i, 0], dyaw*i)
            self.assertFalse(frame.locked)
            for i in range(60, 85):
                feed(frame, i, OFFSET+[dx*60, 0], dyaw*60)
            self.assertTrue(frame.locked)

    def test_gap_invalid_repeated_and_burst(self):
        for bad in ('gap', 'invalid', 'duplicate', 'burst', 'sparse'):
            frame = StartupOrigin()
            for i in range(25):
                if bad == 'gap' and 10 <= i <= 15: continue
                if bad == 'sparse' and i%2: continue
                if bad == 'invalid' and i == 12:
                    feed(frame, i, yaw=math.nan)
                elif bad == 'duplicate' and i == 12:
                    feed(frame, i-1)
                else:
                    feed(frame, i, arrival=10+i*.01 if bad == 'burst' else None)
            self.assertFalse(frame.locked, bad)

    def test_wraparound(self):
        frame = StartupOrigin()
        for i in range(22):
            feed(frame, i, yaw=math.radians(179.8)*(-1)**i)
        self.assertTrue(frame.locked)
        self.assertAlmostEqual(abs(frame.yaw), math.pi, delta=.001)

    def test_cloud_pose_twist_and_guard_agree(self):
        frame = StartupOrigin()
        for i in range(21):
            feed(frame, i, yaw=math.pi/2)
        q = Rotation.from_euler('ZYX', [math.pi/2+.1, .02, -.03]).as_quat()
        p = NS(x=OFFSET[0], y=OFFSET[1]+.08, z=.01)
        pose = NS(position=p, orientation=NS(**dict(zip('xyzw', q))))
        twist = NS(linear=NS(x=0., y=.12, z=.01), angular=NS(z=.2))
        points = np.array([[p.x, p.y+.25, .31], [p.x, p.y+1., .31]])
        ext = [.01, .02, .03]
        raw = filter_dense(points, [p.x,p.y,p.z], q, ext, .5)
        frame.transform(pose, twist)
        quaternion = [getattr(pose.orientation, a) for a in 'xyzw']
        np.testing.assert_allclose([p.x,p.y,p.z], [.08,0,.01], atol=1e-12)
        np.testing.assert_allclose([twist.linear.x,twist.linear.y,twist.angular.z],
                                   [.12,0.,.2], atol=1e-12)
        np.testing.assert_allclose(Rotation.from_quat(quaternion).as_euler('ZYX'),
                                   [.1,.02,-.03], atol=1e-12)
        points[:,:2] = frame.local_xy(points[:,:2])
        clean = filter_dense(points, [p.x,p.y,p.z], quaternion, ext, .5)
        self.assertEqual((len(points),len(clean)), (2,1))
        np.testing.assert_allclose(clean[:,:2],frame.local_xy(raw[:,:2]),atol=1e-12)
        np.testing.assert_allclose(clean[0], [1.08,0.,.31],atol=1e-12)


if __name__ == '__main__':
    unittest.main(verbosity=2)
