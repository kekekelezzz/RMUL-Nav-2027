"""Fixed-goal test, isolated ROS domain. No match decision subscriber."""
import select, sys
from aim_relay import AimRelay
import argparse, math, os, signal, socket, subprocess, time
from pathlib import Path
import numpy as np
import rclpy, yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import PoseStamped, Point, TransformStamped
from trajectory_msgs.msg import MultiDOFJointTrajectory
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points, create_cloud_xyz32
from std_msgs.msg import Header, Int16MultiArray
from visualization_msgs.msg import Marker, MarkerArray
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from tf2_ros import StaticTransformBroadcaster
from display import Display

PARAM='path_planning/config/path_planning.params.yaml'
config=yaml.safe_load(Path(PARAM).read_text())['path_planning_node']['ros__parameters']
HOME=np.array([config['odom_to_map_x'],config['odom_to_map_y']])
GOAL=np.array([6.10,4.35])
BODY_SIDE_M=0.598  # Square footprint centred on the odometry reference point.
clock=time.monotonic
norm=np.linalg.norm

class Trial(Node,Display):
    obstacle_diameter=.15

    def __init__(self,mode,site=None,*,height=.30,odom_frame='odom'):
        super().__init__('fixed_goal_trial')
        self.odom_frame=odom_frame
        self.sim=mode in ('sim','test')
        self.mode=mode
        self.site=site
        self.selected=not site
        self.align=0.
        self.align_frames=0
        self.height=height
        self.free=None
        if site:
            import field
            self.height=site[1]['height']
            self.wall_band=field.maximum_filter(site[2]==100,size=5)
            self.create_subscription(PoseStamped,'/field/target',self.pick,1)
        self.chassis=None
        self.armed=False
        self.ready_since=0.
        self.last_stamp={}
        self.filter_ok=self.moving_ok=False
        self.pos=HOME.copy()
        self.yaw=0.
        self.path=np.empty((0,2))
        self.dynamic=np.empty((0,2))
        self.last_grid=self.static=None
        self.map_t=0.
        self.odom_t=self.scan_t=self.clean_t=self.sent=self.begin=0.
        self.plans=self.halts=self.raw=self.kept=0
        self.recovered=self.done=False
        self.last_status=''
        self.trace=[]
        self.cmd=np.zeros(2)
        self.cmd_t=0.
        self.applied=np.zeros(2)
        self.peak_acc=0.
        self.cross_track=[]
        self.minco_count=0
        self.create_subscription(Int16MultiArray,'/trial/mpc',self.command,1)
        self.create_subscription(MarkerArray,'/trial/replan_debug',self.debug,10)
        self.lines=[self.create_publisher(Marker,'/trial/'+key,2) for key in ['astar','minco','actual']]
        self.layers=[[],[]]
        self.finished=[[],[]]
        self.goal=self.create_publisher(PoseStamped,'/trial/goal_pose',1)
        self.view=self.create_publisher(MarkerArray,'/trial/objects',2)
        self.map_view=self.create_publisher(MarkerArray,'/trial/map_view',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid,'/trial/obstacle_grid_map',self.grid,1)
        self.create_subscription(MultiDOFJointTrajectory,'/trial/planned_trajectory',self.route,2)
        self.create_subscription(PointCloud2,'/livox/filtered_points',self.filtered,qos_profile_sensor_data)
        self.tf=StaticTransformBroadcaster(self)
        self.static_transforms=[]
        for parent,child,x,y,z in [('map',odom_frame,*HOME,0.),('base_link','livox_frame',0.,0.,self.height)]:
            t=TransformStamped()
            t.header=Header(frame_id=parent,stamp=self.stamp())
            t.child_frame_id=child
            t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=x,y,z
            t.transform.rotation.w=1.
            self.static_transforms.append(t)
        self.tf.sendTransform(self.static_transforms)
        if self.sim:
            self.odom=self.create_publisher(Odometry,'/Odometry',2)
            self.cloud=self.create_publisher(PointCloud2,'/cloud_registered',2)
            self.laser=self.create_publisher(CustomMsg,'/livox/lidar',10)
            self.create_timer(.08,self.synthetic)
        else:
            self.create_subscription(Odometry,'/Odometry',self.localize,1)
            self.create_subscription(PointCloud2,'/cloud_registered',self.registered,1)
            self.create_subscription(CustomMsg,'/livox/lidar',self.count_raw,qos_profile_sensor_data)
        self.prev=clock()
        self.create_timer(.05,self.step)
        self.create_timer(.2,self.draw)

    def stamp(self):
        return self.get_clock().now().to_msg()

    def count_raw(self,m):
        self.raw=m.point_num

    def pick(self,m):
        if self.armed or m.header.frame_id!='map' or self.free is None: return
        target=np.array([m.pose.position.x,m.pose.position.y])
        if self.selected and self.mode=='field_drive':
            print('行驶模式只接受一次有效选点，改点请重启')
            return
        if not np.isfinite(target).all() or min(target)<0 or max(target)>=20.1:
            print('目标越界')
            return
        x,y=np.floor(target*10).astype(int)
        if not self.free[y,x] or norm(self.pos-target)<.3:
            print('目标太近或不在空闲区，请重新选择浅色区域')
            return
        GOAL[:]=target
        self.selected=True
        self.sent=0.
        self.done=False
        self.path=np.empty((0,2))
        self.cmd_t=0.
        self.layers=[[],[]]
        self.finished=[[],[]]
        print('现场目标',GOAL.round(2))

    def grid(self,m):
        self.map_t=clock()
        shape=(config['map_size_y'],config['map_size_x'])
        if (m.info.height,m.info.width)!=shape: raise RuntimeError('地图尺寸错误')
        grid=np.array(m.data).reshape(shape)
        self.free=grid==0
        if self.static is None:
            self.static=grid==100
            if self.site:
                if not np.array_equal(self.static,self.site[2]!=0): raise RuntimeError('加载的地图与建图结果不符')
            elif self.static.sum()<3800: raise RuntimeError('静态场地缺失')
        self.draw_map(m)

    def command(self,m):
        if len(m.data)!=2: return
        x,y=m.data
        c,s=math.cos(self.yaw),math.sin(self.yaw)
        self.cmd=np.array([c*x+s*y,s*x-c*y])/1000
        self.cmd_t=clock()

    def debug(self,m):
        for marker in m.markers:
            i=marker.id
            if i not in (0,1): continue
            if self.layers[i]:
                k=min(range(len(self.layers[i])),key=lambda j:norm(self.pos-self.layers[i][j]))
                self.finished[i].extend(self.layers[i][:k])
            self.layers[i]=[np.array([p.x,p.y]) for p in marker.points]
            if i==1 and marker.points: self.minco_count+=1

    @property
    def target(self):
        return GOAL

    def route(self,m):
        # A valid splice keeps the previous command until the next MPC cycle.
        if not len(self.path) or not m.points: self.cmd_t=0.
        pts=[p.transforms[0].translation for p in m.points if p.transforms]
        self.path=np.array([(p.x,p.y) for p in pts]).reshape(-1,2)
        if not len(pts):
            self.halts+=1
            print('无可行轨迹，停车等待')
            return
        if self.mode=='field_observe' and norm(self.path[-1]-self.target)>.025:
            self.path=np.empty((0,2))
            return
        if not self.selected or not np.isfinite(self.path).all() or norm(self.path[-1]-self.target)>.025:
            raise RuntimeError('轨迹终点错误')
        self.plans+=1
        vs=np.array([[p.velocities[0].linear.x,p.velocities[0].linear.y] for p in m.points])
        ts=np.array([p.time_from_start.sec+p.time_from_start.nanosec*1e-9 for p in m.points])
        peak=norm(np.diff(vs,axis=0),axis=1)/np.diff(ts)
        print('Reference peaks m/s, m/s²',round(norm(vs,axis=1).max(),3),round(peak.max(),3))
        if not (norm(vs,axis=1).max()<=.501 and peak.max()<=.701):
            raise RuntimeError('参考速度或加速度越界')
        self.recovered |= bool(self.halts)
        print('轨迹',self.plans,'起点',self.path[0].round(2),'终点',self.path[-1],len(pts),'点')
        if not self.begin: self.begin=clock()

    def fresh(self,key,m):
        stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if stamp<=self.last_stamp.get(key,0): return False
        self.last_stamp[key]=stamp
        return True

    def localize(self,m):
        if m.header.frame_id!=self.odom_frame or not self.fresh('pose',m): return
        p,q=m.pose.pose.position,m.pose.pose.orientation
        v=np.array([p.x,p.y,q.x,q.y,q.z,q.w])
        if not np.isfinite(v).all() or abs(norm(v[2:])-1)>.01: return
        if self.chassis and norm(HOME+v[:2]-self.pos)>.12:
            raise RuntimeError('定位跳变，停止测试')
        self.pos=HOME+v[:2]
        self.odom_pose=m.pose.pose
        self.yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.odom_t=clock()

    def synthetic(self):
        # A compact cluster crosses the route, then a wider object closes the lane.
        t=clock()-self.begin if self.begin else 0
        centers=[]
        if 1<t<4:
            centers=[(1.83+.32*(t-1),5.05)]
        if 5<t<8:
            centers=[(x,3.15) for x in np.arange(.85,2.75,.1)]
        pts=[(x+dx-HOME[0],y-HOME[1],.25+dz) for x,y in centers
             for dx in (-.055,0.,.055) for dz in (0.,.04)]
        pts.extend([(3.,0.,2.),(3.02,0.,2.)])
        pts.extend([(i*.53,-1.43,.3) for i in range(1,9)])
        m=CustomMsg()
        m.header=Header(stamp=self.stamp(),frame_id='odom')
        m.timebase=self.get_clock().now().nanoseconds
        m.points=[CustomPoint(x=float(x),y=float(y),z=float(z),offset_time=i*4000)
                  for i,(x,y,z) in enumerate(pts)]
        m.point_num=self.raw=len(pts)
        self.laser.publish(m)

    def filtered(self,m):
        if not self.fresh('clean',m): return
        self.kept=m.width*m.height
        if not self.kept: return
        self.clean_t=clock()
        if self.sim:
            self.cloud.publish(m)
            self.registered(m)

    def registered(self,m):
        if self.site and self.static is None: return
        if m.header.frame_id!='odom' or not m.width: return
        a=read_points(m,field_names=['x','y','z'],skip_nans=True)
        a=a[(a['z']>config['local_z_min']) & (a['z']<config['local_z_max'])]
        if not self.fresh('cloud',m): return
        self.dynamic=np.column_stack([a['x'],a['y']])+HOME
        if self.site:
            cells=np.floor(self.dynamic*10).astype(int)
            cells=cells[((cells>=0)&(cells<self.static.shape[0])).all(axis=1)]
            if len(cells):
                ids=np.unique(cells[:,1]*self.static.shape[0]+cells[:,0])
                self.align=float(self.wall_band.ravel()[ids].mean()) if len(ids)>=15 else 0.
            else: self.align=0.
            self.align_frames=min(100,self.align_frames+1) if self.align>=.65 else 0
        if self.sim:
            self.filter_ok |= self.kept==2 and not len(self.dynamic)
            self.moving_ok |= self.kept==8 and len(self.dynamic)==6
        self.scan_t=clock()

    def velocity(self,now):
        zero=np.zeros(2)
        if self.done: return zero,'ARRIVED'
        if self.static is None or now-self.map_t>.65 or now-min(self.scan_t,self.odom_t,self.clean_t)>.35:
            return zero,'WAIT SENSOR'
        if getattr(self,'site',None):
            if self.align_frames<5: return zero,'CHECK ALIGN'
            if not self.selected: return zero,'PICK GOAL'
            if not self.sent:
                x,y=np.floor(self.pos*10).astype(int)
                if not (0<=x<self.free.shape[1] and 0<=y<self.free.shape[0] and self.free[y,x]):
                    return zero,'CHECK START'
        if getattr(self,'site',None) and self.chassis and not self.armed and (norm(self.pos-HOME)>.07 or abs(self.yaw)>.09):
            return zero,'CHECK START'
        if not self.sent and self.goal.get_subscription_count():
            if self.mode!='test' and not fixture() and not self.count_subscribers('/trial/planned_path'):
                return zero,'WAIT RVIZ'
            m=PoseStamped(header=Header(frame_id='map',stamp=self.stamp()))
            m.pose.position.x,m.pose.position.y=self.target
            m.pose.orientation.w=1.
            self.goal.publish(m)
            self.sent=now
        if not len(self.path): return zero,'STOP / WAIT PATH'
        if norm(self.pos-self.target)<.045 and norm(self.applied)<=.7*self.period:
            self.done=True
            return zero,'ARRIVED'
        dist=norm(self.path-self.pos,axis=1)
        idx=dist.argmin()
        if dist[idx]>.32: return zero,'OFF PATH'
        if now-self.cmd_t>.18: return zero,'WAIT MPC'
        speed=norm(self.cmd)
        # Reserve distance for braking before the MPC close-range stop.
        # Use a lower nominal deceleration than the output slew limit.
        brake=math.sqrt(2*.46*max(0.,norm(self.pos-self.target)-.022))
        cap=min(.48 if self.sim else .12,brake)
        target=self.cmd*min(1.,cap/max(speed,1e-9))
        if norm(self.pos-self.target)<.043: target=np.zeros(2)
        change=target-self.applied
        vel=self.applied+change*min(1.,.7*self.period/max(norm(change),1e-9))
        direction=vel/max(norm(vel),1e-9)
        # Independent clearance check against obstacle cells and most recent returns.
        projection=abs(math.sin(self.yaw))+abs(math.cos(self.yaw))
        r=0.5*BODY_SIDE_M*projection
        # Keep the original start-wall exception limited to near-axis orientations.
        leaving=(not getattr(self,'site',None) and norm(self.pos-HOME)<.28 and direction[1]<-.7 and projection<1.04)
        for d in (0.,.06,.12):
            x,y=self.pos+d*direction
            top=min(y+r,8.2999) if leaving else y+r-.00001
            if x-r<0 or y-r<0 or x+r>=self.static.shape[1]/10 or y+r>=self.static.shape[0]/10: return zero,'BOUNDS'
            if self.static[int((y-r)*10):int(top*10)+1,int((x-r)*10):int((x+r)*10)+1].any():
                return zero,'WALL'
            pts=self.dynamic
            if leaving:
                pts=pts[pts[:,1]<8.30]
            if len(pts) and (np.max(np.abs(pts-[x,y]),axis=1)<r+.07).any():
                return zero,'OBSTACLE'
        return vel,'TRACK'

    def step(self):
        now=clock()
        self.last_update=self.prev
        dt=min(.08,now-self.prev)
        self.prev=now
        self.period=dt
        if self.sim:
            m=Odometry(header=Header(frame_id='odom',stamp=self.stamp()),child_frame_id='base_link')
            m.pose.pose.position.x,m.pose.pose.position.y=self.pos-HOME
            m.pose.pose.orientation.w=1.
            m.twist.twist.linear.x,m.twist.twist.linear.y=self.applied
            self.odom.publish(m)
            self.odom_t=now
        vel,self.status=self.velocity(now)
        if self.chassis:
            if not self.armed:
                if self.status!='TRACK' or norm(self.pos-HOME)>.07:
                    self.ready_since=0.
                elif not self.ready_since:
                    self.ready_since=now
                if select.select([sys.stdin],[],[],0)[0]:
                    line=sys.stdin.readline()
                    if not line: raise KeyboardInterrupt
                    if line.strip()=='ARM' and self.ready_since and now-self.ready_since>2:
                        self.armed=True
                        print('已允许输出，按回车停止并退出')
                    else:
                        print('未使能，需要 TRACK 稳定 2 秒并位于起点')
            elif dt>=.08 and now-self.last_update>.14:
                raise KeyboardInterrupt
            elif select.select([sys.stdin],[],[],0)[0] or self.done or self.status in ('WAIT SENSOR','OFF PATH','BOUNDS','CHECK ALIGN','CHECK START','WAIT MPC'):
                raise KeyboardInterrupt
            if not self.armed or self.status!='TRACK':
                vel=np.zeros(2)
            self.chassis.update(vel,self.yaw)
        if self.status=='TRACK' and dt>0:
            self.cross_track.append(float(norm(self.path-self.pos,axis=1).min()))
            self.peak_acc=max(self.peak_acc,norm(vel-self.applied)/dt)
        self.applied=vel
        if self.sim: self.pos+=vel*dt
        if self.done and self.last_status!='ARRIVED' and self.cross_track:
            print('MPC nearest reference sample error (cm) mean/max',
                  round(100*np.mean(self.cross_track),2),round(100*max(self.cross_track),2))
        if self.status!=self.last_status:
            print(self.status,self.pos.round(3),'RAW',self.raw,'CLEAN',self.kept)
            self.last_status=self.status

    def draw(self):
        objects=[]
        def mark(i,kind,x,y,size,color):
            m=Marker(header=Header(frame_id='map',stamp=self.stamp()),id=i,type=kind)
            m.pose.orientation.w=1.
            m.pose.position=Point(x=float(x),y=float(y),z=.17)
            m.scale.x=m.scale.y=m.scale.z=size
            m.color.r,m.color.g,m.color.b,m.color.a=color
            return m
        if not self.trace or norm(self.trace[-1]-self.pos)>(0. if self.done else .035):
            self.trace.append(self.pos.copy())
        for i,(width,color) in enumerate([(.055,(1.,.38,.01,1.)),(.125,(0.,.67,.26,1.)),(.046,(.04,.21,1.,1.))]):
            pts=self.trace if i==2 else self.finished[i]+self.layers[i]
            line=mark(i,Marker.LINE_STRIP,0.,0.,width,color)
            line.pose.position.z=[.2,.10,.15][i]
            line.points=[Point(x=float(x),y=float(y)) for x,y in pts]
            if i==0:
                line.type=Marker.LINE_LIST
                line.points=line.points[:len(pts)//2*2]
            if len(pts)<2: line.action=Marker.DELETE
            self.lines[i].publish(line)
        if self.selected: objects.append(mark(0,Marker.SPHERE,*GOAL,.32,(1.,.7,0.,1.)))
        car=mark(1,Marker.CUBE,*self.pos,BODY_SIDE_M,(.0,.4,1.,.45))
        car.scale.z=.04
        car.pose.orientation.z,car.pose.orientation.w=math.sin(self.yaw/2),math.cos(self.yaw/2)
        objects.append(car)
        objects.append(mark(2,Marker.SPHERE,*self.pos,.24,(0.,.35,1.,1.)))
        dot=mark(3,Marker.SPHERE_LIST,0.,0.,self.obstacle_diameter,(1.,.1,.05,1.))
        visible=getattr(self,'visible_hits',self.dynamic)
        dot.points=[Point(x=float(x),y=float(y)) for x,y in visible[::max(1,len(visible)//800)]]
        if not dot.points: dot.action=Marker.DELETE
        objects.append(dot)
        label=mark(4,Marker.TEXT_VIEW_FACING,6.3,8.95,.26,(1.,1.,1.,1.))
        label.text=f'{self.mode.upper()}   {self.last_status}    RAW {self.raw}   CLEAN {self.kept}    MINCO {self.minco_count}/{self.plans}   MPC'
        if self.site:
            label.pose.position.x,label.pose.position.y=10.05,20.7
            label.scale.z=.4
            label.text=f'{self.mode.upper()}    {self.last_status}   MATCH {self.align:.0%}   MINCO {self.minco_count}'
        if fixture(): label.text='DEMO   '+label.text
        objects.append(label)
        for i,(name,rgb) in enumerate([('A*  RAW',(1.,.48,.08,1.)),('MINCO  PLAN',(.15,.95,.47,1.)),('MPC  TRACK',(.3,.6,1.,1.))]):
            key=mark(6+i,Marker.TEXT_VIEW_FACING,2.1+i*4.2,-.43,.26,rgb)
            if self.site:
                key.pose.position.x=3.+i*7.
                key.scale.z=.42
            key.text=name
            objects.append(key)
        self.extra_markers(objects,mark)
        self.view.publish(MarkerArray(markers=objects))

    def extra_markers(self,objects,mark):
        pass

def fixture():
    return os.getenv('FIELD_FIXTURE')=='1'

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['sim','test','observe','drive','field_observe','field_drive'])
    args=parser.parse_args()
    site=None
    planner_args=[]
    controller_args=[]
    if args.mode.startswith('field_'):
        import field
        site=field.load()
        HOME[:]=field.HOME
        GOAL[:]=np.nan
        z=.3-site[1]['height']
        config.update(map_size_x=field.N,map_size_y=field.N,odom_to_map_x=float(HOME[0]),
            odom_to_map_y=float(HOME[1]),local_z_min=.08+z,local_z_max=1.25+z,
            maptransform_x=0.,maptransform_y=0.,pcd_scale=1.,grid_radius=8,
            map_pcd_file=str(site[0]/'navigation.pcd'),field_mode=True)
        for k,v in config.items():
            if k=='enable_load_global_map_from_pcd': continue
            planner_args.extend(['-p',k+':='+str(v).lower() if isinstance(v,bool) else k+':='+str(v)])
            if k in ('odom_to_map_x','odom_to_map_y'): controller_args.extend(['-p',k+':='+str(v)])
        print('请确认起点和朝向与建图时相同，检查红点与墙面重合，再用 2D Goal Pose 选择浅色空地。')
    if fixture() and not site: parser.error('隔离回放仅限现场地图模式')
    output=args.mode in ('drive','field_drive') and not fixture()
    if output:
        if not sys.stdin.isatty(): parser.error('实车需要交互终端')
        if input('确认空场、起点朝向及尺寸、断开发射机构、自瞄独占 USB、硬件急停和导航断流停车已核实，输入 CHECK 启动零速通信：')!='CHECK':
            return
    lock=socket.socket(socket.AF_UNIX)
    try: lock.bind('\0rmul_fixed_'+str(os.getuid())+'_'+os.environ['ROS_DOMAIN_ID'])
    except OSError: raise SystemExit('已有独立工程在运行，请先在旧终端按 Ctrl+C 退出。')
    rclpy.init()
    signal.signal(signal.SIGTERM,lambda *_: sys.exit(1))
    signal.signal(signal.SIGHUP,lambda *_: sys.exit(1))
    node=Trial(args.mode,site)
    jobs=[]
    def start(*cmd):
        jobs.append(subprocess.Popen(cmd,start_new_session=True,stdout=log,stderr=subprocess.STDOUT))
        return jobs[-1]
    log=open(Path.home()/('field_fixture.log' if fixture() else 'rmul_fixed_test.log' if args.mode=='test' else 'rmul_fixed.log'),'w')
    try:
        if output:
            node.chassis=AimRelay()
            print('当前仅发送零速。待 TRACK 稳定两秒后输入 ARM 回车允许输出。')
        topics=['goal_pose','planned_path','planned_trajectory','obstacle_grid_map','safe_corridors','grid_cells','trajectory_vel','replan_debug']
        start('ros2','run','path_planning','path_planning_node','--ros-args','--params-file',PARAM,
              '-p','use_odom_tf:=false',*planner_args,*[v for t in topics for v in ['-r','/'+t+':=/trial/'+t]])
        start('ros2','run','go_go_go','go_go_go_node','--ros-args','--params-file',
              'go_go_go/config/go_go_go.params.yaml',*controller_args,'-p','use_odom_tf:=false',
              '-p','max_lin_speed:='+('.48' if node.sim else '.12'),
              '-r','/planned_trajectory:=/trial/planned_trajectory','-r','/planned_path:=/trial/planned_path',
              '-r','/target_pos:=/trial/mpc')
        if not fixture(): start('ros2','run','small_point_lio','small_point_lio_node','--ros-args','--params-file','mid360.yaml',
              '-p','preview_only:='+str(node.sim).lower())
        if not node.sim:
            until=clock()+10
            while node.static is None and clock()<until:
                rclpy.spin_once(node,timeout_sec=.05)
            if node.static is None: raise RuntimeError('未收到静态地图')
        if not node.sim and not fixture(): start('ros2','launch','livox_ros_driver2','msg_MID360_launch.py')
        viewer=start('rviz2','-d',str(Path('field.rviz' if site else 'fixed.rviz').resolve())) if args.mode!='test' and not fixture() else None
        if fixture() and args.mode=='field_drive':
            from geometry_msgs.msg import Twist
            mirror=node.create_publisher(Twist,'/field/mock_velocity',1)
            def emit():
                msg=Twist()
                msg.linear.x,msg.linear.y=node.applied
                mirror.publish(msg)
            node.create_timer(.05,emit)
        deadline=clock()+95
        while rclpy.ok():
            if viewer and viewer.poll() is not None: break
            if any(j.poll()!=None for j in jobs): raise RuntimeError('子进程退出，检查 ~/rmul_fixed.log')
            rclpy.spin_once(node,timeout_sec=.05)
            if args.mode=='test':
                if node.done:
                    assert node.plans>=3 and node.recovered and node.filter_ok and node.moving_ok and node.kept==2
                    print('MINCO',node.minco_count,'peak accel',node.peak_acc)
                    assert node.minco_count==node.plans and node.peak_acc<=.701
                    print('PASS',node.plans,node.halts,norm(node.pos-GOAL))
                    break
                if clock()>deadline: raise RuntimeError((node.status,node.pos,node.plans,node.halts))
    finally:
        if node.chassis: node.chassis.close()
        for j in jobs:
            if j.poll() is None: os.killpg(j.pid,signal.SIGINT)
        for j in jobs:
            try: j.wait(timeout=3)
            except subprocess.TimeoutExpired: os.killpg(j.pid,signal.SIGKILL)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':
    try: main()
    except KeyboardInterrupt: pass
