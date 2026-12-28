"""Exercise the compiled planner with an exact 10 cm synthetic grid."""
import os
from pathlib import Path
import signal
import subprocess
from types import SimpleNamespace

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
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
    unknown=np.zeros_like(solid)
    def update():
        mask=planning_mask(solid,unknown)
        y,x=np.nonzero(mask)
        points=np.column_stack(((x+.5)/10-HOME[0],(y+.5)/10-HOME[1],
                                np.where(solid[y,x],.55,.35)))
        m=create_cloud_xyz32(Header(frame_id='odom',stamp=n.get_clock().now().to_msg()),points)
        def matched():
            return grids and np.array_equal(np.asarray(grids[-1].data).reshape(H,W)!=0,mask)
        wait(matched,lambda:blocks.publish(m))
        return mask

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
        unknown[:41,59]=True
        unknown[41:,60]=True
        update()
        wait(lambda:paths and not paths[-1].points)
        print('PASS touching blind corners block diagonal passage')
        paths.clear()
        unknown[:]=False
        verify_leg(update())
        print('PASS new route after reopening the narrow passage')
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
