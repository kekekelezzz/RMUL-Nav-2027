"""Forward five metres in the startup frame. No saved map or external goal."""
import argparse
import os
import signal
import socket
import subprocess
import sys
from pathlib import Path
import numpy as np
from scipy.ndimage import label,maximum_filter
from visualization_msgs.msg import Marker
import rclpy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from livox_ros_driver2.msg import CustomMsg, CustomPoint

from trial import Trial, HOME, GOAL, PARAM, clock, norm
from field import xyz
from chassis import Chassis

W,H=100,80
BINS=720
# Coordinates in the initial odometry frame. No absolute heading is required.
theta=(np.arange(BINS)+.5)*2*np.pi/BINS-np.pi
unit=np.column_stack([np.cos(theta),np.sin(theta)])
ranges=np.arange(1,142)*.065

class LocalGrid:
    def __init__(self):
        self.seen=np.full((H,W),-np.inf)
        self.hit=self.seen.copy()
        self.count=np.zeros((H,W),np.uint8)
        self.blocked=np.ones((H,W),bool)

    def update(self,points,pos,now):
        delta=points[:,:2]-pos
        radius=norm(delta,axis=1)
        bins=(np.floor((np.arctan2(delta[:,1],delta[:,0])+np.pi)*BINS/(2*np.pi)).astype(int)%BINS)
        hit=(points[:,2]>.08)&(points[:,2]<1.25)
        floor=abs(points[:,2])<=.08
        end=np.zeros(BINS)
        nearest=np.full(BINS,np.inf)
        np.maximum.at(end,bins[hit|floor],radius[hit|floor])
        np.minimum.at(nearest,bins[hit],radius[hit])
        # A beam may clear cells only up to the closest obstacle in its sector.
        ray,j=np.nonzero(ranges[None,:]<np.minimum(end,nearest)[:,None]-.035)
        x,y=np.floor((pos+unit[ray]*ranges[j,None])*10).astype(int).T
        valid=(x>0)&(x<W-1)&(y>0)&(y<H-1)
        xx,yy=x[valid],y[valid]
        self.count[now-self.seen>2.]=0
        self.seen[yy,xx]=now
        self.count[yy,xx]=np.minimum(self.count[yy,xx]+1,10)
        px,py=np.floor(points[hit,:2]*10).astype(int).T
        valid=(px>=0)&(px<W)&(py>=0)&(py<H)
        self.hit[py[valid],px[valid]]=now
        self.count[py[valid],px[valid]]=0
        self.blocked=(self.count<2)|(now-self.hit<.48)|(now-self.seen>2.)
        return points[hit,:2]

def next_target(free,blocked,pos,goal):
    # Four-connected reachability only. Apply the same square margin to
    # the latest scan as the planner applies to its own asynchronous grid.
    allowed=free & ~maximum_filter(blocked,size=17,mode='constant',cval=1)
    x,y=np.floor(pos*10).astype(int)
    if not (0<=x<W and 0<=y<H and allowed[y,x]): return None
    regions,_=label(allowed)
    reached=regions==regions[y,x]
    gx,gy=np.floor(goal*10).astype(int)
    if reached[gy,gx]: return goal.copy()
    row,col=np.nonzero(reached)
    pts=(np.column_stack([col,row])+.5)/10
    dist=norm(pts-goal,axis=1)
    best=dist.argmin()
    if norm(pos-goal)-dist[best]<.30: return None
    return pts[best]

class Forward(Trial):
    def __init__(self,args):
        HOME[:]=[2.55,4.05]
        GOAL[:]=HOME+[5.,0.]
        super().__init__('sim' if args.sim else 'forward5')
        self.mode='test' if args.headless else 'SIM 5m' if args.sim else ('DRIVE 5m' if args.device else 'OBSERVE 5m')
        self.waypoint=None
        self.last_pick=0.
        self.stages=0
        self.args=args
        self.local=LocalGrid()
        self.obstacle_pub=self.create_publisher(PointCloud2,'/forward5/obstacles',1)
        self.lateral=0.
        self.min_clearance=float('inf')
        self.last_pub=0.
        self.block_stop=False
        self.start_scan=0.
        self.route_time=0.
        self.status='INIT'
        self.finished_test=False

    def grid(self,m):
        if (m.info.width,m.info.height)!=(W,H): raise RuntimeError('unexpected grid')
        self.map_t=clock()
        self.free=np.array(m.data).reshape(H,W)==0
        if self.static is None: self.static=np.ones((H,W),bool)
        if not self.start_scan: m.data[:]=m.data.__class__('b',[100]*(W*H))
        self.draw_map(m)

    def registered(self,m):
        if m.header.frame_id!='odom' or not m.width or not self.fresh('cloud',m): return
        now=clock()
        if now-self.odom_t>.30 or now-self.last_pub<.06: return
        points=xyz(m)
        if not len(points): return
        points[:,:2]+=HOME
        if not self.sim: points[:,2]+=self.args.height-.30
        if np.count_nonzero((points[:,2]>=-.08)&(points[:,2]<1.25))<30: return
        self.dynamic=self.local.update(points,self.pos,now)
        self.static=self.local.blocked
        if not self.start_scan: self.start_scan=now
        # Publish the occupied and unknown cells in odom, in metres.
        y,x=np.nonzero(self.static)
        data=np.column_stack([(x+.5)/10-HOME[0],(y+.5)/10-HOME[1],np.full(len(x),.35)])
        self.obstacle_pub.publish(create_cloud_xyz32(m.header,data))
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
        if self.start_scan and now-self.scan_t>.35: return zero,'WAIT SENSOR'
        if not self.start_scan or now-self.start_scan<.6: return zero,'WAIT SCAN'
        if self.chassis and not self.armed and (norm(self.pos-HOME)>.07 or abs(self.yaw)>.09):
            return zero,'CHECK START'
        if self.done: return zero,'ARRIVED'
        if now-self.map_t>.65 or now-min(self.odom_t,self.clean_t)>.35:
            return zero,'WAIT SENSOR'
        final=norm(self.target-GOAL)<.01
        near=not final and norm(self.pos-self.target)<.55
        pending=not len(self.path) and now-self.sent>.45
        if self.free is None: return zero,'WAIT SCAN'
        if now-self.last_pick>.22 and (self.waypoint is None or near or pending):
            self.last_pick=now
            candidate=next_target(self.free,self.local.blocked,self.pos,GOAL)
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
        if self.waypoint is None: return zero,'WAIT CLEARANCE'
        if norm(self.target-GOAL)>.01 and norm(self.pos-self.target)<.06:
            return zero,'WAIT CLEARANCE'
        vel,status=super().velocity(now)
        # After a fresh route, the first MPC result is asynchronous. Hold zero
        # for one short handoff. A real timeout still disarms the vehicle.
        if status=='WAIT MPC' and now-self.route_time<.16:
            return zero,'WAIT NEW PATH'
        if status=='TRACK':
            # Independently check the swept square over the next stopping distance.
            ahead=self.pos+vel*(.25+norm(vel)/1.4)
            for xy in (self.pos,ahead):
                x,y=np.floor(xy*10).astype(int)
                if not (8<=x<W-8 and 8<=y<H-8) or self.static[y-8:y+9,x-8:x+9].any():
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
        self.lateral=max(self.lateral,abs(self.pos[1]-HOME[1]))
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
    parser.add_argument('--device',help='已核对的云台 USB CDC by-id 路径')
    parser.add_argument('--height',type=float,help='雷达扫描中心距地面高度，米')
    parser.add_argument('--observe',action='store_true',help='只观察，禁止串口输出')
    parser.add_argument('--sight',type=float,default=3.3,help='模拟扫描范围（米）')
    args=parser.parse_args()
    if not 1.3<=args.sight<=8: parser.error('模拟视距范围 1.3 到 8 m')
    if args.device and args.observe: parser.error('观察模式禁止串口')
    if args.sim and args.observe: parser.error('仿真与观察只能选一种')
    if not args.sim and not args.observe and not args.device and sys.stdin.isatty():
        choices=[p for p in sorted(Path('/dev/serial/by-id').glob('*')) if p.resolve().name.startswith('ttyACM')]
        if choices:
            for i,path in enumerate(choices,1): print(i,path)
            entry=input('选择电控已核对的 USB 设备编号，直接回车仅观察：').strip()
            if entry:
                if not entry.isdigit() or not 1<=int(entry)<=len(choices): parser.error('设备编号无效')
                args.device=str(choices[int(entry)-1])
        else: print('未检测到电控 USB，进入只观察模式。')
    if args.height is None and args.device and sys.stdin.isatty():
        try: args.height=float(input('输入实测雷达离地高度（米）：'))
        except ValueError: parser.error('请填写以米为单位的高度')
    if args.height is None: args.height=.30
    if not .1<=args.height<=2: parser.error('height 单位为米，范围 0.1 到 2')
    if args.sim and args.device: parser.error('仿真禁止使用串口')
    if not args.sim and (args.clear or args.headless): parser.error('仅模拟支持 --clear 和 --headless')
    if args.sim: os.environ['ROS_DOMAIN_ID']='98' if args.headless else '97'
    lock=socket.socket(socket.AF_UNIX)
    try: lock.bind('\0rmul_fixed_'+str(os.getuid())+'_'+os.environ['ROS_DOMAIN_ID'])
    except OSError: raise SystemExit('独立工程正在运行，请先退出旧窗口。')
    if args.device:
        if not sys.stdin.isatty() or not args.device.startswith('/dev/serial/by-id/') or not os.path.realpath(args.device).startswith('/dev/ttyACM'):
            parser.error('必须在终端指定已确认的 /dev/serial/by-id/ 设备')
        if input('确认方向、安装高度、空场、独占 USB、已断开发射机构及硬件急停有效，输入 CHECK 开始零速通信：')!='CHECK': return
    rclpy.init()
    for sig in (signal.SIGHUP,signal.SIGTERM): signal.signal(sig,lambda *_:sys.exit(1))
    node=Forward(args)
    jobs=[]
    log=open(Path.home()/('forward5-'+os.environ['ROS_DOMAIN_ID']+'.log'),'w')
    def start(*cmd):
        jobs.append(subprocess.Popen(cmd,start_new_session=True,stdout=log,stderr=subprocess.STDOUT))
        return jobs[-1]
    try:
        if not args.sim: print('雷达高度',args.height,'m，保持静止初始化。')
        print(node.mode,'起点 [0,0]，目标 [5,0]，不加载 PCD，不需选点。')
        if args.device:
            node.chassis=Chassis(args.device)
            print('TRACK 稳定两秒后输入 ARM 才允许运动，之后按回车退出。')
        common=['-p','use_odom_tf:=false','-p','odom_to_map_x:=2.55','-p','odom_to_map_y:=4.05']
        topics=['goal_pose','planned_path','planned_trajectory','obstacle_grid_map','safe_corridors','grid_cells','trajectory_vel','replan_debug']
        start('ros2','run','path_planning','path_planning_node','--ros-args','--params-file',PARAM,*common,
              '-p','map_size_x:=100','-p','map_size_y:=80','-p','grid_radius:=8','-p','field_mode:=true',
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
