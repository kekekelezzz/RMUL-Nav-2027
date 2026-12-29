"""Offline checks for goal promotion, route handover and live-frame startup.

No driver or relay. All ROS messages are synthetic, on a localhost test domain.
"""
import io
import math
import os
from contextlib import redirect_stdout
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header

import forward5 as f
from trial import Trial, HOME, GOAL
from forward_grid import unit
from link_check import evaluate, TYPE


class DynamicTests(unittest.TestCase):
    def test_link_diagnostics(self):
        sub=NS(node_name='nav_subscriber',topic_type=TYPE)
        pub=NS(node_name='fixed_goal_velocity_relay',topic_type=TYPE)
        self.assertTrue(evaluate([],[sub],[],1.)[0])
        self.assertFalse(evaluate([],[],[],1.)[0])
        self.assertFalse(evaluate([pub],[sub,sub],[],1.)[0])
        self.assertFalse(evaluate([pub,pub],[sub],[],1.)[0])
        self.assertFalse(evaluate([pub],[sub],[(.8,(0,0))],1.)[0])
        self.assertFalse(evaluate([pub],[sub],[(1.,(121,0))],1.)[0])
        self.assertFalse(evaluate([pub],[sub],[(1.,(70,))],1.)[0])
        self.assertIn('零速',evaluate([pub],[sub],[(1.,(0,0))],1.)[1])
        self.assertIn('有速度',evaluate([pub],[sub],[(1.,(90,-60))],1.)[1])
    def test_goal_requires_distinct_scans(self):
        n=NS(waypoint=HOME+[3.,0.],target=HOME+[3.,0.],retry_target=None,scan_t=1.)
        self.assertFalse(f.Forward.should_switch(n,GOAL,1.,False,False))
        self.assertFalse(f.Forward.should_switch(n,GOAL,1.4,False,False))
        n.scan_t=1.5
        self.assertTrue(f.Forward.should_switch(n,GOAL,1.5,False,False))
        self.assertFalse(f.Forward.should_switch(n,None,1.7,False,False))
        self.assertFalse(f.Forward.should_switch(n,GOAL,1.9,False,False))

    def test_late_rejection_does_not_clear_new_route(self):
        n=NS(waypoint=GOAL.copy(),sent=1.,goal_stamp=200,
             route_time=1.1,route_id='215',last_stamp={'route':215})
        n.fresh=lambda key,msg: Trial.fresh(n,key,msg)
        for stamp in (190,210,215):
            msg=NS(header=NS(stamp=NS(sec=0,nanosec=stamp)),points=[])
            f.Forward.route(n,msg)
        self.assertEqual(n.route_id,'215')
        self.assertEqual(n.route_time,1.1)

    def test_no_old_mpc(self):
        n=NS(route_id='150',cmd=np.zeros(2),cmd_t=0.,yaw=0.)
        def command(rid):
            Trial.command(n,NS(layout=NS(dim=[NS(label=rid)]),data=[70,-60]))
        command('149')
        self.assertEqual(n.cmd_t,0.)
        command('150')
        np.testing.assert_allclose(n.cmd,[.07,.06])
        self.assertGreater(n.cmd_t,0.)
        n.halts=0
        n.last_status='TRACK'
        Trial.route(n,NS(points=[]))
        command('150')
        self.assertEqual(n.cmd_t,0.)
        self.assertFalse(n.cmd.any())
        self.assertIsNone(n.route_id)

    def test_early_mpc_only_after_matching_valid_plan(self):
        def point(x,t):
            return NS(transforms=[NS(translation=NS(x=x,y=0.))],
                      velocities=[NS(linear=NS(x=0.,y=0.))],
                      time_from_start=NS(sec=t,nanosec=0))
        msg=NS(header=NS(stamp=NS(sec=0,nanosec=151)),
               points=[point(0.,0),point(1.,1)])
        for label,delay,valid in [('151',.01,True),('151',.09,False),('152',.01,False)]:
            n=NS(route_id='150',cmd=np.zeros(2),cmd_t=0.,yaw=0.,speed_limit=.12,
                 target=np.array([1.,0.]),plans=0)
            with patch('trial.clock',return_value=2.):
                Trial.command(n,NS(layout=NS(dim=[NS(label=label)]),data=[80,-50]))
            self.assertEqual(n.cmd_t,0.)
            with patch('trial.clock',return_value=2.+delay),redirect_stdout(io.StringIO()):
                Trial.route(n,msg)
            self.assertEqual(n.cmd_t,2. if valid else 0.)
            self.assertEqual(bool(n.cmd.any()),valid)
            self.assertIsNone(n.pending_cmd)

    def test_drive_stops_at_first_prompt(self):
        # Exercise parsing only. An accidental attempt to start ROS fails.
        with patch.object(f.sys,'argv',['forward5.py','--drive','--goal','0','2']), \
                patch.object(f.sys.stdin,'isatty',return_value=True), \
                patch('builtins.input',return_value='NO') as prompt, \
                patch.object(f.rclpy,'init',side_effect=AssertionError), \
                patch.object(f,'AimRelay',side_effect=AssertionError), \
                redirect_stdout(io.StringIO()) as out:
            f.main()
        self.assertIn('0.34',out.getvalue())
        self.assertEqual(prompt.call_count,1)
        self.assertIn('CHECK',prompt.call_args.args[0])

    def test_live_offset_and_near_obstacle(self):
        # Reproduce the offset observed on the mini PC. Do not spin or launch
        # hardware. Exercise actual ROS message conversion in observation mode.
        os.environ.update(ROS_DOMAIN_ID='95',ROS_LOCALHOST_ONLY='1')
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        args=NS(sim=False,slow=False,drive=False,headless=True,height=.34,goal=[0.,2.])
        old=GOAL.copy()
        self.addCleanup(np.copyto,GOAL,old)
        n=f.Forward(args)
        self.addCleanup(n.destroy_node)
        self.assertIsNone(n.chassis)
        initial=np.array([.019,.094])
        yaw=.22
        rotation=np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
        floor=np.column_stack((initial+(unit*3.)@rotation.T,np.full(len(unit),-.04)))
        def tick(i,hit=False):
            now=100+i/10
            h=Header(frame_id='odom')
            h.stamp.sec=100+i//10
            h.stamp.nanosec=(i%10)*100000000
            m=Odometry(header=h)
            p=m.pose.pose
            p.position.x,p.position.y=initial
            p.orientation.z=math.sin(yaw/2)
            p.orientation.w=math.cos(yaw/2)
            cloud=floor
            if hit:
                near=initial+rotation@[.25,0.]
                cloud=np.vstack((floor,[*near,.30]))
            with patch('trial.clock',return_value=now),patch('forward5.clock',return_value=now):
                n.clean_t=n.map_t=now
                n.localize(m)
                n.registered(create_cloud_xyz32(h,cloud))
                n.free=~n.local.planning_blocked
                if i>=26:
                    n.period=.05
                    n.sent=now
                    n.cmd_t=now
                    n.cmd=np.array([0.,.12])
                    n.path=np.linspace(HOME,GOAL,101)
                    n.waypoint=GOAL.copy()
                return n.velocity(now)
        for i in range(32): vel,status=tick(i)
        self.assertTrue(n.origin.locked)
        np.testing.assert_allclose(n.pos,HOME,atol=1e-7)
        self.assertAlmostEqual(n.yaw,0.)
        self.assertEqual(status,'TRACK')
        self.assertGreater(vel[1],0.)
        vel,status=tick(32,True)
        self.assertEqual(status,'OBSTACLE')
        self.assertFalse(vel.any())
        self.assertFalse(len(n.visible_hits))
        self.assertEqual(n.guard_result.reason,'HIT')
        for i in range(33,40): vel,status=tick(i)
        self.assertEqual(status,'TRACK')
        self.assertGreater(vel[1],0.)


if __name__=='__main__':
    unittest.main()
