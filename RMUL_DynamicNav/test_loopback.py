"""Software-only closed loop at 10 Hz with a private mock chassis.

Run with bash run.sh bench. No USB, Livox driver, real command topic or RViz.
The only feedback into the virtual robot is the mock subscriber's ROS input.
"""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, Int16MultiArray

from forward5 import Forward, LIDAR_HEIGHT, start_navigation
from forward_grid import theta, unit, LIO_Z_OFFSET
from test_relay import mock_relay
from trial import HOME, GOAL, clock, norm


class Fixture:
    def __init__(self,nav,peer,topic,edge):
        self.edge=edge
        self.worst_side=0.
        self.saw_wall=False
        self.nav=nav
        self.peer=peer
        self.odom=peer.create_publisher(Odometry,'/Odometry',2)
        self.points=peer.create_publisher(PointCloud2,'/cloud_registered',2)
        self.filtered=peer.create_publisher(PointCloud2,'/livox/filtered_points',2)
        peer.create_subscription(Int16MultiArray,topic,self.receive,10)
        self.initial=np.array([.019,.094])
        self.yaw=.22
        c,s=math.cos(self.yaw),math.sin(self.yaw)
        self.R=np.array([[c,-s],[s,c]])
        self.xy=np.zeros(2)
        self.v=np.zeros(2)
        self.last=clock()
        self.rx=[]
        self.wall_at=None
        self.stopped=None
        self.resumed=None
        self.early=False
        self.ready_at=None
        self.keyboard=None
        self.injected=False
        peer.create_timer(.1,self.sensors)

    def integrate(self,now):
        self.xy+=self.v*(now-self.last)
        self.last=now

    def receive(self,m):
        now=clock()
        self.integrate(now)
        x,y=m.data
        self.v=np.array([x,-y])/1000
        moving=bool(x or y)
        self.rx.append((now,x,y))
        if moving and not self.nav.armed:
            raise AssertionError('mock chassis moved before readiness')
        if math.hypot(x,y)>120.001:
            raise AssertionError('relay exceeded 120 mm/s')
        if self.wall_at is None: return
        if self.stopped is None and not moving and self.nav.status in ('STOP / WAIT PATH','OBSTACLE','WALL'):
            self.stopped=now
            self.plan_at_stop=self.nav.plans
        if self.stopped and moving and self.resumed is None:
            if now<self.wall_at+1.2 or self.nav.plans<=self.plan_at_stop:
                raise AssertionError('motion while blocked or on old plan')
            self.resumed=now

    def sensors(self):
        now=clock()
        self.integrate(now)
        stamp=self.peer.get_clock().now().to_msg()
        header=Header(frame_id='odom',stamp=stamp)
        m=Odometry(header=header,child_frame_id='base_link')
        p=m.pose.pose
        p.position.x,p.position.y=(self.initial+self.R@self.xy).tolist()
        p.orientation.z=math.sin(self.yaw/2)
        p.orientation.w=math.cos(self.yaw/2)
        m.twist.twist.linear.x,m.twist.twist.linear.y=(self.R@self.v).tolist()
        self.odom.publish(m)
        beams=unit
        if self.edge:
            # A small unobserved sector clips the left front corner on a
            # straight departure. Changing viewpoint 8 cm right reveals it.
            self.saw_wall |= self.nav.status=='WALL'
            self.worst_side=min(self.worst_side,self.xy[1])
            if self.worst_side>-.08:
                beams=unit[(np.degrees(theta)<28)|(np.degrees(theta)>46)]
                if self.xy[0]>.02: raise AssertionError('advanced into blind corner')
        floor=np.column_stack((self.xy+beams*3.,np.zeros(len(beams))))
        if not self.edge and self.wall_at is None and self.xy[0]>.22:
            self.wall_at=now
            self.wall_x=self.xy[0]+.37
        if self.wall_at and now-self.wall_at<1.2:
            y=np.arange(-2.,2.,.05)
            floor=np.vstack((floor,np.column_stack((np.full_like(y,self.wall_x),y,
                                                     np.full_like(y,.4)))))
        floor[:,:2]=self.initial+floor[:,:2]@self.R.T
        floor[:,2]+=LIO_Z_OFFSET-LIDAR_HEIGHT
        cloud=create_cloud_xyz32(header,floor)
        self.filtered.publish(cloud)
        self.points.publish(cloud)

    def select(self,*args):
        # Exercise the real gate with simulated console input in this process
        # only. This file never starts the live entry point or the real relay.
        if not self.early:
            self.early=True
            self.keyboard='ARM\n'
        elif self.nav.start_gate.ready and not self.injected:
            self.ready_at=clock()
            self.injected=True
            self.keyboard='ARM\n'
        return ([self] if self.keyboard else [],[],[])

    def readline(self):
        line,self.keyboard=self.keyboard,None
        return line

    def report(self):
        self.integrate(clock())
        error=norm(self.xy-(GOAL-HOME))
        assert self.nav.done and self.nav.origin.locked
        assert self.early and self.injected
        if self.edge:
            assert self.saw_wall and -.63<self.worst_side<-.08
            event=f'side={self.worst_side:.3f}m'
        else:
            assert self.stopped and self.resumed and self.resumed-self.stopped>1.
            event=f'stop={self.resumed-self.stopped:.3f}s'
        assert error<.05,error
        assert not np.any(self.v) and len(self.rx)>8
        assert all((x,y)==(0,0) for _,x,y in self.rx[-3:])
        assert any(x>0 and y<0 for _,x,y in self.rx)
        peak=max(math.hypot(x,y) for _,x,y in self.rx)
        print(f'PASS BENCH frames={len(self.rx)} peak={peak:.2f}mm/s '
              f'{event} error={error*100:.2f}cm '
              f'goal={GOAL-HOME} measured={self.xy.round(4)} final=(0,0)')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--edge',action='store_true',help='模拟起步时车身边缘被未知格拦住')
    edge=parser.parse_args().edge
    print('BENCH 模拟接收端、模拟按键和里程计。不会连接实车。')
    os.environ.update(ROS_DOMAIN_ID='95',ROS_LOCALHOST_ONLY='1')
    rclpy.init(args=[])
    args=SimpleNamespace(sim=False,drive=False,slow=False,headless=True,
                         goal=[1.,0. if edge else .35],height=LIDAR_HEIGHT)
    nav=Forward(args)
    peer=rclpy.create_node('nav_subscriber')
    topic='/trial/mock_velocity_'+str(os.getpid())
    fixture=Fixture(nav,peer,topic,edge)
    executor=SingleThreadedExecutor()
    executor.add_node(nav)
    executor.add_node(peer)
    jobs=[]
    log=open(Path.home()/'rmul-dynamic-bench.log','w')
    def start(*cmd):
        jobs.append(subprocess.Popen(cmd,start_new_session=True,stdout=log,stderr=subprocess.STDOUT))
    try:
        nav.chassis=mock_relay(topic)
        start_navigation(start,nav)
        deadline=clock()+40
        with patch('trial.select',fixture),patch('trial.sys',SimpleNamespace(stdin=fixture)):
            try:
                while clock()<deadline:
                    if any(j.poll() is not None for j in jobs):
                        raise RuntimeError('规划或控制节点退出，见 '+log.name)
                    executor.spin_once(timeout_sec=.02)
                    if clock()>deadline-27 and not fixture.injected:
                        raise RuntimeError(('启动联测超时',nav.status,nav.start_gate.reason))
                raise RuntimeError(('联测超时',nav.status,nav.pos))
            except KeyboardInterrupt:
                if not nav.done: raise
        nav.chassis.close()
        nav.chassis=None
        executor.remove_node(nav)
        until=clock()+.25
        while clock()<until:
            executor.spin_once(timeout_sec=.01)
        fixture.report()
    finally:
        if nav.chassis: nav.chassis.close()
        for j in jobs:
            if j.poll() is None: os.killpg(j.pid,signal.SIGINT)
        for j in jobs:
            try: j.wait(4)
            except subprocess.TimeoutExpired:
                os.killpg(j.pid,signal.SIGKILL)
                j.wait()
        log.close()
        executor.shutdown()
        peer.destroy_node()
        nav.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__':
    main()
