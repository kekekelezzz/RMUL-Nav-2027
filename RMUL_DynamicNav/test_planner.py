"""Exercise the compiled planner with an exact 10 cm synthetic grid."""
import os
from pathlib import Path
import signal
import subprocess
from types import SimpleNamespace

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from trajectory_msgs.msg import MultiDOFJointTrajectory

from forward5 import start_navigation
from forward_grid import H, W, planning_mask
from trial import HOME, GOAL, clock


def run():
    os.environ.update(ROS_DOMAIN_ID='96',ROS_LOCALHOST_ONLY='1')
    rclpy.init(args=[])
    n=rclpy.create_node('dynamic_grid_test')
    goal=n.create_publisher(PoseStamped,'/trial/goal_pose',1)
    odom=n.create_publisher(Odometry,'/Odometry',1)
    blocks=n.create_publisher(PointCloud2,'/forward5/obstacles',1)
    paths=[]
    grids=[]
    n.create_subscription(MultiDOFJointTrajectory,'/trial/planned_trajectory',paths.append,10)
    n.create_subscription(OccupancyGrid,'/trial/obstacle_grid_map',grids.append,1)
    jobs=[]
    log=open(Path.home()/'rmul-dynamic-grid.log','w')
    def start(*cmd):
        if cmd[2]=='path_planning':
            jobs.append(subprocess.Popen(cmd,start_new_session=True,stdout=log,stderr=subprocess.STDOUT))

    def wait(condition,publish=lambda:None):
        end=clock()+7
        while clock()<end and jobs[0].poll() is None:
            if condition(): return
            publish()
            rclpy.spin_once(n,timeout_sec=.04)
        raise RuntimeError('规划器没有返回预期地图或轨迹，见 '+log.name)

    solid=np.zeros((H,W),bool)
    solid[[30,50],:]=True
    solid[40,48]=True
    closed=np.zeros_like(solid)
    def message():
        mask=planning_mask(solid) | closed
        y,x=np.nonzero(mask)
        points=np.column_stack(((x+.5)/10-HOME[0],(y+.5)/10-HOME[1],
                                np.where(solid[y,x],.55,.35)))
        m=create_cloud_xyz32(Header(frame_id='odom',stamp=n.get_clock().now().to_msg()),points)
        return mask,m

    def update():
        mask,m=message()
        def matched():
            return grids and np.array_equal(np.asarray(grids[-1].data).reshape(H,W)!=0,mask)
        wait(matched,lambda:blocks.publish(m))
        return mask

    def pulse(m):
        blocks.publish(m)
        until=clock()+.13
        while clock()<until:
            rclpy.spin_once(n,timeout_sec=.02)

    def length(msg):
        xy=np.array([(p.transforms[0].translation.x,p.transforms[0].translation.y)
                     for p in msg.points])
        assert len(xy)>1
        return np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()

    def verify_leg(mask):
        wait(lambda:paths and paths[-1].points)
        pts=np.array([(p.transforms[0].translation.x,p.transforms[0].translation.y)
                      for p in paths[-1].points])
        np.testing.assert_allclose(pts[[0,-1]],np.array([HOME,GOAL]),atol=.001)
        x,y=np.floor(10*pts).astype(int).T
        assert not np.any(mask[y,x])
        assert set(y[x==48]) in ({35},{45})

    try:
        start_navigation(start,SimpleNamespace(sim=True,speed_limit=.12))
        wait(lambda:goal.get_subscription_count() and blocks.get_subscription_count()
             and n.count_publishers('/trial/planned_trajectory'))
        mask=update()
        m=PoseStamped(header=Header(frame_id='map',stamp=n.get_clock().now().to_msg()))
        m.pose.position.x,m.pose.position.y=GOAL
        m.pose.orientation.w=1.
        goal.publish(m)
        verify_leg(mask)
        print('PASS narrow detour through a single row of safe centres')
        # These two half-walls touch at a corner. A diagonal shortcut would
        # be invalid, although both opposite cell centres are free.
        paths.clear()
        closed[:41,59]=True
        closed[41:,60]=True
        update()
        wait(lambda:paths and not paths[-1].points)
        print('PASS touching closed corners block diagonal passage')
        paths.clear()
        closed[:]=False
        verify_leg(update())
        print('PASS new route after reopening the narrow passage')
        # Keep the robot motionless. First force a detour over 50 cm longer
        # than the straight line. One clear scan repeated three times, or
        # a new obstacle interrupting the streak, cannot cut the corner.
        paths.clear()
        solid[:]=False
        solid[29:52,48]=True
        update()
        wait(lambda:paths and paths[-1].points)
        direct=np.linalg.norm(GOAL-HOME)
        assert length(paths[-1])>direct+.5
        paths.clear()
        solid[:]=False
        _,single=message()
        for i in range(3):
            pulse(single)
        assert not paths
        solid[29:52,48]=True
        pulse(message()[1])
        solid[:]=False
        for i in range(2):
            pulse(message()[1])
            assert not paths
        pulse(message()[1])
        wait(lambda:paths)
        assert len(paths)==1 and length(paths[-1])<direct+.05
        print('PASS shortcut only on three distinct consecutive clear scans')
        # Braking to rest must not leave a lateral acceleration at the
        # beginning of the next straight trajectory.
        wait(lambda:odom.get_subscription_count()>0)
        paths.clear()
        for i,speed in enumerate((.35,0.)):
            pose=Odometry()
            pose.header.stamp.sec=100
            pose.header.stamp.nanosec=i*100000000
            pose.pose.pose.orientation.w=1.
            pose.twist.twist.linear.y=speed
            odom.publish(pose)
            rclpy.spin_once(n,timeout_sec=.04)
        m.header.stamp=n.get_clock().now().to_msg()
        goal.publish(m)
        wait(lambda:paths)
        assert paths[-1].points
        assert max(abs(p.transforms[0].translation.y-HOME[1]) for p in paths[-1].points)<.001
        print('PASS no backwards acceleration in the trajectory after braking')
        # A newly visible corner is 50 cm off the current line, just
        # outside the hard mask. A wider arc is available on the other side.
        paths.clear()
        solid[45,48]=True
        mask=update()
        assert not mask[40,48]
        wait(lambda:paths,lambda:blocks.publish(message()[1]))
        assert all(path.points for path in paths)
        xy=np.array([(p.transforms[0].translation.x,p.transforms[0].translation.y)
                     for p in paths[-1].points])
        assert np.abs(xy-[4.85,4.55]).max(axis=1).min()>.53
        print('PASS wider arc on new returns while the old path is still valid')
    finally:
        for p in jobs:
            if p.poll() is None: os.killpg(p.pid,signal.SIGINT)
            try: p.wait(4)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGKILL)
                p.wait()
        log.close()
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__':
    run()
