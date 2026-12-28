"""Deterministic tests of forward5 readiness without ROS or hardware."""
import io
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace as NS

import numpy as np
from forward_start import StartGate, HOLD, MAX_OFFSET, MAX_YAW


class StartTests(unittest.TestCase):
    def setUp(self):
        self.n=NS(pos=np.zeros(2),yaw=0.,status='TRACK',sim=False,
                  cmd=np.array([.1,0.]),chassis=object())
        self.gate=StartGate()
        self.t=10.

    def tick(self,status='TRACK',dt=.05,vel=None):
        self.n.last_update=self.t
        self.t+=dt
        self.n.status=status
        with redirect_stdout(io.StringIO()):
            self.gate.update(self.n,self.t,self.n.cmd if vel is None else vel,np.zeros(2))
        return self.gate.code

    def test_countdown_and_loss(self):
        self.assertEqual(self.tick(dt=.125),'COUNTDOWN')
        self.assertEqual(self.gate.remaining,HOLD)
        for _ in range(15):
            self.assertEqual(self.tick(dt=.125),'COUNTDOWN')
        self.assertEqual(self.gate.remaining,.2)
        self.assertEqual(self.tick(dt=.125),'READY')
        self.assertEqual(self.gate.remaining,0.)
        for code in ('STOP / WAIT PATH','WAIT NEW PATH','OBSTACLE','WALL','BOUNDS','OFF PATH'):
            self.assertEqual(self.tick(code),code)
            self.assertFalse(self.gate.ready)
            self.assertIsNone(self.gate.since)
            self.assertEqual(self.tick(),'COUNTDOWN')
            self.assertEqual(self.gate.remaining,HOLD)

    def test_stall_and_zero(self):
        self.tick()
        self.assertEqual(self.tick(dt=2.4),'CONTROL GAP')
        self.assertIn('2400',self.gate.reason)
        self.assertEqual(self.tick(vel=np.array([.0009,0.])),'ZERO CMD')
        self.n.cmd[:]=0.
        for _ in range(50):
            self.assertEqual(self.tick(vel=np.array([.03,0.])),'ZERO CMD')
        self.assertFalse(self.gate.ready)

    def test_pose_and_observe(self):
        for output in (None,object()):
            self.gate=StartGate()
            self.n.chassis=output
            self.n.pos[0],self.n.yaw=MAX_OFFSET,MAX_YAW
            self.assertEqual(self.tick(),'COUNTDOWN')
            self.n.pos[0]+=.001
            self.assertEqual(self.tick(),'CHECK START')
            self.n.pos[0]=0.
            self.n.yaw+=.001
            self.assertEqual(self.tick(),'CHECK START')
            self.n.yaw=0.
            for _ in range(43): self.tick()
            self.assertTrue(self.gate.ready)
            self.assertIn('ARM' if output else '观察模式',self.gate.reason)

    def test_sensor_times(self):
        n=self.n
        n.odom_t=n.clean_t=self.t
        n.scan_t=self.t-.4
        n.map_t=0.
        self.tick('WAIT SENSOR')
        self.assertIn('点云 450/350',self.gate.reason)
        self.assertIn('地图 --/650',self.gate.reason)
        self.assertNotIn('定位',self.gate.reason)
        n.cmd_t=self.t-.2
        self.tick('WAIT MPC')
        self.assertIn('250/180',self.gate.reason)
        n.last_raw_odom=0.
        self.tick('WAIT ORIGIN')
        self.assertIn('里程计',self.gate.reason)

    def test_clearance_and_sim(self):
        self.n.guard_result=NS(reason='UNKNOWN',cells=[(1,1),(2,1)])
        self.tick('WAIT CLEARANCE')
        self.assertIn('未知格',self.gate.reason)
        self.assertIn('阻挡格 2',self.gate.reason)
        self.n.sim=True
        self.n.cmd[0]=.48
        for _ in range(43): self.tick()
        self.assertTrue(self.gate.ready)
        self.assertIn('仅仿真',self.gate.reason)


if __name__=='__main__':
    unittest.main()
