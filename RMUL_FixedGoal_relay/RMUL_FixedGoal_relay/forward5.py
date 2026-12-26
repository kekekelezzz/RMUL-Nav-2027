"""Fixed offset in the startup frame, five metres forward by default."""
import argparse
from copy import deepcopy
import math
import os
import signal
import socket
import subprocess
import sys
from pathlib import Path
import numpy as np
import yaml
from forward_grid import (BINS, H, W, LIO_Z_OFFSET, LocalGrid, filter_dense,
                          next_target, stop_window_blocked, unit)
from visualization_msgs.msg import Marker
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from livox_ros_driver2.msg import CustomMsg, CustomPoint

from trial import Trial, HOME, GOAL, PARAM, clock, norm
from field import xyz
from aim_relay import AimRelay
from forward_origin import StartupOrigin

LIDAR_HEIGHT=.34
LOCAL_ODOM='/forward5/odometry'

class Forward(Trial):
    obstacle_diameter=.03

    def __init__(self,args):
        HOME[:]=[2.55,4.05]
        GOAL[:]=HOME+args.goal
        super().__init__('sim' if args.sim else 'forward5',height=args.height,
                         odom_frame='odom' if args.sim else 'forward5_odom')
        mode='SIM' if args.sim else 'DRIVE' if args.drive else 'OBSERVE'
        self.mode='test' if args.headless else f'{mode} ({args.goal[0]:g},{args.goal[1]:g})m'
        self.waypoint=None
        self.last_pick=0.
        self.last_clearance_log=-float('inf')
        self.stages=0
        self.args=args
        self.local=LocalGrid()
        if not self.sim:
            self.origin=StartupOrigin()
            self.local_odom=self.create_publisher(Odometry,LOCAL_ODOM,5)
            self.last_origin_log=-float('inf')
            self.last_raw_odom=0.
            lidar=yaml.safe_load(Path('mid360.yaml').read_text())['small_point_lio']['ros__parameters']
            self.dense_min_distance=float(lidar['min_distance'])
            self.extrinsic_t=np.asarray(lidar['extrinsic_T'],dtype=float)
            self.guard_grid=LocalGrid()
            self.odom_pose=None
        self.obstacle_pub=self.create_publisher(PointCloud2,'/forward5/obstacles',1)
        self.lateral=0.
        self.min_clearance=float('inf')
        self.last_pub=0.
        self.block_stop=False
        self.start_scan=0.
        self.route_time=0.
        self.status='INIT'
        self.finished_test=False

    def publish_origin(self):
        # map -> forward5_odom -> odom -> base_link. Point-LIO owns the last edge.
        t=TransformStamped()
        t.header=Header(frame_id=self.odom_frame,stamp=self.stamp())
        t.child_frame_id='odom'
        t.transform.translation.x,t.transform.translation.y=self.origin.local_xy([0.,0.]).tolist()
        t.transform.rotation.z=math.sin(-self.origin.yaw/2)
        t.transform.rotation.w=math.cos(self.origin.yaw/2)
        self.static_transforms.append(t)
        self.tf.sendTransform(self.static_transforms)
        print('ORIGIN LOCKED xy(m)',self.origin.xy.round(4),
              'yaw(deg)',round(math.degrees(self.origin.yaw),2),self.origin.message)

    def localize(self,m):
        if m.header.frame_id!='odom' or not self.fresh('raw_pose',m): return
        now=clock()
        p,q=m.pose.pose.position,m.pose.pose.orientation
        v,w=m.twist.twist.linear,m.twist.twist.angular
        quat=np.array([q.x,q.y,q.z,q.w])
        if (not np.isfinite([p.x,p.y,p.z,*quat,v.x,v.y,v.z,w.x,w.y,w.z]).all()
                or abs(norm(quat)-1)>.01):
            self.origin.interrupt('里程计数据无效')
            return
        self.last_raw_odom=now
        if not self.origin.locked:
            if not self.clean_t or now-self.clean_t>.35:
                self.origin.interrupt('等待雷达数据')
                return
            x,y,z,s=quat/norm(quat)
            yaw=math.atan2(2*(s*z+x*y),1-2*(y*y+z*z))
            self.origin.observe(self.last_stamp['raw_pose']*1e-9,now,(p.x,p.y),yaw)
            if not self.origin.locked: return
            self.publish_origin()
        local=deepcopy(m)
        local.header.frame_id=self.odom_frame
        self.origin.transform(local.pose.pose,local.twist.twist)
        super().localize(local)
        self.local_odom.publish(local)

    def grid(self,m):
        if (m.info.width,m.info.height)!=(W,H): raise RuntimeError('unexpected grid')
        self.map_t=clock()
        self.free=np.array(m.data).reshape(H,W)==0
        if self.static is None: self.static=np.ones((H,W),bool)
        # The C++ dynamic layer receives a binary pre-inflated mask. Restore
        # RViz's grey margin layer without opening any cells for planning.
        m.data=m.data.__class__('b',self.local.display_grid(self.free).ravel().tolist())
        self.draw_map(m)

    def registered(self,m):
        if m.header.frame_id!='odom' or not m.width or not self.fresh('cloud',m): return
        now=clock()
        if now-self.odom_t>.30 or now-self.last_pub<.06: return
        points=xyz(m)
        if not len(points): return
        if not self.sim:
            if self.odom_pose is None or self.last_stamp['cloud']*1e-9<self.origin.stamp: return
            points[:,:2]=self.origin.local_xy(points[:,:2])
            p,q=self.odom_pose.position,self.odom_pose.orientation
            if not np.isfinite(p.z): return
            raw=points
            points=filter_dense(raw,[p.x,p.y,p.z],[q.x,q.y,q.z,q.w],
                                self.extrinsic_t,self.dense_min_distance)
            points[:,2]+=self.height-LIO_Z_OFFSET
        points[:,:2]+=HOME
        if np.count_nonzero((points[:,2]>=-.08)&(points[:,2]<1.25))<30: return
        self.dynamic=self.local.update(points,self.pos,now)
        self.static=self.local.blocked
        if not self.sim:
            # The range cutoff is for planning and rendering only. Keep near
            # returns and their shadows for the independent stopping checks.
            self.visible_hits=self.dynamic
            raw[:,:2]+=HOME
            raw[:,2]+=self.height-LIO_Z_OFFSET
            self.dynamic=self.guard_grid.update(raw,self.pos,now)
            self.static=self.static | self.guard_grid.blocked
        if not self.start_scan: self.start_scan=now
        # Send a single complete mask. The planner must not inflate it again.
        y,x=np.nonzero(self.local.planning_blocked)
        data=np.column_stack([(x+.5)/10-HOME[0],(y+.5)/10-HOME[1],np.full(len(x),.35)])
        header=Header(frame_id=self.odom_frame,stamp=m.header.stamp)
        self.obstacle_pub.publish(create_cloud_xyz32(header,data))
        self.scan_t=self.last_pub=now

    @property
    def target(self):
        return self.waypoint if self.waypoint is not None else GOAL

    def extra_markers(self,objects,mark):
        dot=mark(12,Marker.SPHERE,*self.target,.24,(1.,.1,.8,1.))
        dot.pose.position.z=.48
        if self.waypoint is None or norm(self.target-GOAL)<.01: dot.action=Marker.DELETE
        objects.append(dot)
        txt=mark(13,Marker.TEXT_VIEW_FACING,5.,8.32,.22,(1.,.63,.9,1.))
        txt.text=f'LOCAL {self.stages}    REMAIN {norm(self.pos-GOAL):.2f} m'
        objects.append(txt)

    def route(self,msg):
        if self.waypoint is None: return
        if msg.points:
            end=msg.points[-1].transforms[0].translation
            if norm(self.target-[end.x,end.y])>.025: return
        super().route(msg)
        self.route_time=clock()

    def velocity(self,now):
        zero=np.zeros(2)
        if not self.sim and not self.origin.locked:
            if now-self.last_origin_log>=1.:
                self.last_origin_log=now
                print('WAIT ORIGIN',self.origin.message if now-self.last_raw_odom<.35 else '等待有效里程计')
            return zero,'WAIT ORIGIN'
        if self.start_scan and now-self.scan_t>.35: return zero,'WAIT SENSOR'
        if not self.start_scan or now-self.start_scan<.6: return zero,'WAIT SCAN'
        if not self.sim and not self.armed and (norm(self.pos-HOME)>.07 or abs(self.yaw)>.09):
            if now-self.last_origin_log>=1.:
                self.last_origin_log=now
                print('CHECK START 距锁定起点(cm)',round(100*norm(self.pos-HOME),2),
                      '航向差(deg)',round(math.degrees(self.yaw),2))
            if self.chassis: return zero,'CHECK START'
        if self.done: return zero,'ARRIVED'
        if now-self.map_t>.65 or now-min(self.odom_t,self.clean_t)>.35:
            return zero,'WAIT SENSOR'
        final=norm(self.target-GOAL)<.01
        near=not final and norm(self.pos-self.target)<.55
        pending=not len(self.path) and now-self.sent>.45
        if self.free is None: return zero,'WAIT SCAN'
        if now-self.last_pick>.22 and (self.waypoint is None or near or pending):
            self.last_pick=now
            candidate=next_target(self.free,self.local.planning_blocked,self.pos,GOAL)
            if candidate is not None and (self.waypoint is None or
                    norm(candidate-self.target)>.25 or
                    (not final and norm(candidate-GOAL)<.01)):
                self.waypoint=candidate
                self.stages+=1
                self.sent=0.
                self.path=np.empty((0,2))
                self.cmd_t=0.
                print('LOCAL',self.stages,'relative',(self.target-HOME).round(2),
                      'remaining',round(norm(self.pos-GOAL),2))
        if self.waypoint is None:
            if now-self.last_clearance_log>=2.:
                self.last_clearance_log=now
                state=self.local.start_state(self.free,self.pos)
                print('CLEARANCE start='+state,
                      'unknown',self.local.unknown.sum(),'hits',self.local.occupied.sum(),
                      'margin',(self.local.planning_blocked & ~self.local.blocked).sum(),
                      'allowed',(self.free & ~self.local.planning_blocked).sum())
            return zero,'WAIT CLEARANCE'
        if norm(self.target-GOAL)>.01 and norm(self.pos-self.target)<.06:
            return zero,'WAIT CLEARANCE'
        vel,status=super().velocity(now)
        # After a fresh route, the first MPC result is asynchronous. Hold zero
        # for one short handoff. A real timeout still disarms the vehicle.
        if status=='WAIT MPC' and now-self.route_time<.16:
            return zero,'WAIT NEW PATH'
        if status=='TRACK':
            # Use the planning radius at both ends of the predicted stop.
            ahead=self.pos+vel*(.25+norm(vel)/1.4)
            for xy in (self.pos,ahead):
                if stop_window_blocked(self.static,xy):
                    return zero,'OBSTACLE'
        return vel,status

    def synthetic(self):
        # Synthetic floor rays and dense moving returns pass through Point-LIO's filter.
        elapsed=clock()-self.begin if self.begin else 0
        origin=self.pos-HOME
        floor=np.column_stack([origin+unit*self.args.sight,np.zeros(BINS)])
        parts=[floor]
        if not self.args.clear and 1.<elapsed<5.8:
            y=.12+.14*(elapsed-1)
            parts.append(np.array([[2.55+dx,y+dy,.38] for dx in (-.04,0.,.04)
                                   for dy in np.arange(-.17,.18,.04)]))
        if not self.args.clear and 6.5<elapsed<11.:
            parts.append(np.array([[4.,y,.4] for y in np.arange(-4.,4.1,.05)]))
        pts=np.vstack(parts)
        pts=pts[norm(pts[:,:2]-origin,axis=1)<=self.args.sight+1e-6]
        m=CustomMsg()
        m.header=Header(frame_id='odom',stamp=self.stamp())
        m.timebase=self.get_clock().now().nanoseconds
        m.points=[CustomPoint(x=float(x),y=float(y),z=float(z),offset_time=i*4000)
                  for i,(x,y,z) in enumerate(pts)]
        m.point_num=self.raw=len(pts)
        self.laser.publish(m)

    def step(self):
        super().step()
        if not self.sim: return
        dx,dy=GOAL-HOME
        offset=abs((self.pos-HOME)@np.array([-dy,dx]))/norm(GOAL-HOME)
        self.lateral=max(self.lateral,offset)
        if len(self.dynamic):
            self.min_clearance=min(self.min_clearance,np.max(abs(self.dynamic-self.pos),axis=1).min())
        if self.halts and not len(self.path) and norm(self.applied)==0: self.block_stop=True
        if self.done and not self.finished_test:
            self.finished_test=True
            error=norm(self.pos-GOAL)
            print('RESULT displacement',self.pos-HOME,'error',error,'lateral',self.lateral,
                  'min L-infinity distance',self.min_clearance,'halt',self.block_stop,'recovery',self.recovered)
            if error>=.045 or norm(self.applied)>0 or self.min_clearance<.5: raise RuntimeError('clearance/arrival')
            if self.args.clear and self.lateral>.08: raise RuntimeError('unexpected turn')
            if not self.args.clear and not (self.lateral>.65 and self.block_stop and self.recovered):
                raise RuntimeError('detour or stop/recovery missing')
            print('PASS forward5')

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--sim',action='store_true',help='隔离模拟，不连接雷达和底盘')
    parser.add_argument('--clear',action='store_true',help='空场模拟')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--drive',action='store_true',help='经自瞄 /target_pos 转发给实车')
    parser.add_argument('--goal',nargs=2,type=float,metavar=('X','Y'),default=[5.,0.],help='启动时车前、左方向的相对目标（米）')
    parser.add_argument('--height',type=float,help='雷达扫描中心距地面高度，米')
    parser.add_argument('--observe',action='store_true',help='只观察，不转发速度')
    parser.add_argument('--sight',type=float,default=3.3,help='模拟扫描范围（米）')
    args=parser.parse_args()
    if not 1.3<=args.sight<=8: parser.error('模拟视距范围 1.3 到 8 m')
    if sum((args.drive,args.sim,args.observe))>1: parser.error('实车、仿真、观察互斥')
    if args.drive and (not sys.stdin.isatty() or os.getenv('FIELD_FIXTURE')=='1'):
        parser.error('实车需要交互终端，禁止回放输出')
    if args.sim and not args.clear and args.goal!=[5.,0.]: parser.error('动态仿真场景固定为 5 0，自定义目标仿真请加 --clear')
    x,y=args.goal
    if not (.8<=2.55+x<W/10-.8 and .8<=4.05+y<H/10-.8 and np.hypot(x,y)>=.1):
        parser.error('目标超出局部地图安全范围或过近')
    if args.height is None and args.drive:
        try: args.height=float(input('输入实测雷达离地高度（米）：'))
        except ValueError: parser.error('请填写以米为单位的高度')
    if args.height is None: args.height=LIO_Z_OFFSET if args.sim else LIDAR_HEIGHT
    if not .1<=args.height<=2: parser.error('height 单位为米，范围 0.1 到 2')
    if not args.sim and (args.clear or args.headless): parser.error('仅模拟支持 --clear 和 --headless')
    if args.sim: os.environ['ROS_DOMAIN_ID']='98' if args.headless else '97'
    lock=socket.socket(socket.AF_UNIX)
    try: lock.bind('\0rmul_fixed_'+str(os.getuid())+'_'+os.environ['ROS_DOMAIN_ID'])
    except OSError: raise SystemExit('独立工程正在运行，请先退出旧窗口。')
    if args.drive:
        print('实车相对目标（前、左）',args.goal,'m，雷达高度',args.height,'m')
        if input('确认空场、朝向、断开发射机构、自瞄独占 USB、硬件急停和导航断流停车已核实，输入 CHECK 开始零速通信：')!='CHECK': return
    rclpy.init()
    for sig in (signal.SIGHUP,signal.SIGTERM): signal.signal(sig,lambda *_:sys.exit(1))
    node=Forward(args)
    jobs=[]
    log=open(Path.home()/('forward5-'+os.environ['ROS_DOMAIN_ID']+'.log'),'w')
    def start(*cmd):
        jobs.append(subprocess.Popen(cmd,start_new_session=True,stdout=log,stderr=subprocess.STDOUT))
        return jobs[-1]
    try:
        if not args.sim: print('雷达高度',args.height,'m，导航稠密点云最小距离',node.dense_min_distance,'m，保持静止初始化。')
        print(node.mode,'起点 [0,0]，目标',args.goal,'不加载 PCD，不需选点。')
        if args.drive:
            node.chassis=AimRelay()
            print('TRACK 稳定两秒后输入 ARM 才允许运动，之后按回车退出。')
        common=['-p','use_odom_tf:=false','-p','odom_to_map_x:=2.55','-p','odom_to_map_y:=4.05']
        if not args.sim: common.extend(['-r','/Odometry:='+LOCAL_ODOM])
        topics=['goal_pose','planned_path','planned_trajectory','obstacle_grid_map','safe_corridors','grid_cells','trajectory_vel','replan_debug']
        start('ros2','run','path_planning','path_planning_node','--ros-args','--params-file',PARAM,*common,
              '-p','map_size_x:=100','-p','map_size_y:=80','-p','grid_radius:=0','-p','field_mode:=true',
              '-p','enable_load_global_map_from_pcd:=false','-r','/cloud_registered:=/forward5/obstacles',
              *[v for t in topics for v in ['-r','/'+t+':=/trial/'+t]])
        start('ros2','run','go_go_go','go_go_go_node','--ros-args','--params-file','go_go_go/config/go_go_go.params.yaml',
              *common,'-p','max_lin_speed:='+('.48' if args.sim else '.12'),
              '-r','/planned_trajectory:=/trial/planned_trajectory','-r','/planned_path:=/trial/planned_path','-r','/target_pos:=/trial/mpc')
        start('ros2','run','small_point_lio','small_point_lio_node','--ros-args','--params-file','mid360.yaml',
              '-p','save_pcd:=false','-p','preview_only:='+str(args.sim).lower())
        if not args.sim: start('ros2','launch','livox_ros_driver2','msg_MID360_launch.py')
        viewer=None if args.headless else start('rviz2','-d',str(Path('forward5.rviz').resolve()))
        deadline=clock()+60
        while rclpy.ok():
            if viewer and viewer.poll() is not None: break
            if any(j.poll() is not None for j in jobs): raise RuntimeError('子进程退出 '+log.name)
            rclpy.spin_once(node,timeout_sec=.05)
            if args.headless and node.done: break
            if args.sim and not node.done and clock()>deadline: raise RuntimeError((node.status,node.pos))
    finally:
        if node.chassis: node.chassis.close()
        for j in jobs:
            if j.poll() is None: os.killpg(j.pid,signal.SIGINT)
        for j in jobs:
            try: j.wait(4)
            except subprocess.TimeoutExpired: os.killpg(j.pid,signal.SIGKILL)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':
    try: main()
    except KeyboardInterrupt: pass
