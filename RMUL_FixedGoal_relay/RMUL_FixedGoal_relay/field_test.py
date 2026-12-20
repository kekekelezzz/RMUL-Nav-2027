"""Synthetic registered scans + ideal odometry only. Never opens a device."""
import os,signal,subprocess,time,sys
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped,Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from trajectory_msgs.msg import MultiDOFJointTrajectory
import field

assert os.environ['FIELD_FIXTURE']=='1' and os.environ['ROS_DOMAIN_ID']=='96'
rclpy.init()
node=rclpy.create_node('survey_replay')
odom=node.create_publisher(Odometry,'/Odometry',2)
scan=node.create_publisher(PointCloud2,'/cloud_registered',2)
clean=node.create_publisher(PointCloud2,'/livox/filtered_points',2)
goal=node.create_publisher(PoseStamped,'/field/target',2)
vel=np.zeros(2)
pos=np.zeros(2)
paths=[]
def command(m):
    vel[:]=[m.linear.x,m.linear.y]
node.create_subscription(Twist,'/field/mock_velocity',command,1)
node.create_subscription(MultiDOFJointTrajectory,'/trial/planned_trajectory',lambda m:paths.append(len(m.points)),2)
angles=np.arange(1440)*np.pi/720
u=np.column_stack([np.cos(angles),np.sin(angles)])
wall=u*3.6/np.max(np.abs(u),axis=1)[:,None]
scene=np.column_stack([wall,np.full(len(u),.4)])
def stamp():
    return Header(frame_id='odom',stamp=node.get_clock().now().to_msg())
def tick(seconds,mismatch=False):
    end=time.monotonic()+seconds
    prev=time.monotonic()
    next_scan=0
    while time.monotonic()<end:
        now=time.monotonic()
        pos[:]+=vel*min(.08,now-prev)
        prev=now
        if now>=next_scan:
            next_scan=now+.055
            m=Odometry(header=stamp(),child_frame_id='base_link')
            m.pose.pose.position.x,m.pose.pose.position.y=pos
            m.pose.pose.orientation.w=1.
            m.twist.twist.linear.x,m.twist.twist.linear.y=vel
            odom.publish(m)
            points=scene*.65 if mismatch else scene
            cloud=create_cloud_xyz32(stamp(),points.tolist())
            scan.publish(cloud)
            clean.publish(cloud)
        rclpy.spin_once(node,timeout_sec=.01)
def pick(dx):
    m=PoseStamped(header=stamp())
    m.header.frame_id='map'
    m.pose.orientation.w=1.
    m.pose.position.x=10.05+dx
    m.pose.position.y=10.05
    goal.publish(m)
def start(mode):
    return subprocess.Popen(['bash','run.sh',mode],start_new_session=True)
def stop(p):
    if p.poll() is None:
        p.send_signal(signal.SIGINT)
        p.wait(timeout=10)
    else: raise RuntimeError('Node exited '+str(p.returncode))
viewer=None
if '--rviz' in sys.argv:
    viewer=subprocess.Popen(['rviz2','-d',str(Path('field.rviz').resolve())],start_new_session=True)
try:
    p=start('mapping')
    try:
        tick(8 if viewer else 5)
        s=start('save')
        for _ in range(50):
            tick(.2)
            if s.poll() is not None: break
        assert s.poll()==0
    finally: stop(p)
    d,meta,grid=field.load()
    assert grid[0,0]==50 and grid[100,136]==100
    for mode in ('field_observe','field_drive'):
        paths.clear()
        p=start(mode)
        try:
            time.sleep(2.8)
            tick(2,True)
            pick(3.6)
            tick(.5,True)
            assert not paths
            pick(1.2)
            tick(1,True)
            assert not paths and not np.any(vel)
            tick(3)
            assert any(paths),paths
            if mode=='field_observe':
                assert np.all(pos==0)
            else:
                for _ in range(90):
                    tick(.25)
                    if np.linalg.norm(pos-[1.2,0])<.045 and not np.any(vel): break
                assert np.linalg.norm(pos-[1.2,0])<.045 and not np.any(vel),pos
            print('PASS',mode,'position',pos)
            if viewer and mode=='field_drive': tick(8)
        finally: stop(p)
finally:
    if viewer and viewer.poll() is None:
        viewer.send_signal(signal.SIGINT)
        viewer.wait(timeout=6)
    node.destroy_node()
    rclpy.shutdown()
