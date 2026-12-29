"""Private ROS2 navigation loop. All motion goes through the guarded relay."""
import math
import select
import sys
import time
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import PoseStamped, Point, TransformStamped
from trajectory_msgs.msg import MultiDOFJointTrajectory
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Header, Int16MultiArray
from visualization_msgs.msg import Marker, MarkerArray
from livox_ros_driver2.msg import CustomMsg
from tf2_ros import StaticTransformBroadcaster
from display import Display

PARAM='path_planning/config/path_planning.params.yaml'
HOME=np.array([2.55,4.05])
GOAL=HOME+np.array([5.,0.])

def xyz(m):
    a=read_points(m,field_names=['x','y','z'],skip_nans=True)
    p=np.column_stack([a['x'],a['y'],a['z']])
    return p[np.isfinite(p).all(axis=1)]

BODY_SIDE_M=0.598  # Square footprint centred on the odometry reference point.
clock=time.monotonic
norm=np.linalg.norm

class Trial(Node,Display):
    obstacle_diameter=.15

    def __init__(self,mode,*,height=.34,odom_frame='odom'):
        super().__init__('fixed_goal_trial')
        self.odom_frame=odom_frame
        self.sim=mode in ('sim','test')
        self.mode=mode
        self.height=height
        self.route_id=None
        self.pending_cmd=None
        self.chassis=None
        self.armed=False
        self.last_stamp={}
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
        if not self.args.headless: self.create_timer(.2,self.draw)

    def stamp(self):
        return self.get_clock().now().to_msg()

    def count_raw(self,m):
        self.raw=m.point_num

    def command(self,m):
        if len(m.data)!=2 or len(m.layout.dim)!=1: return
        tag=m.layout.dim[0].label
        if not tag.isdecimal() or len(tag)>19: return
        if self.route_id is not None and int(tag)<int(self.route_id): return
        x,y=m.data
        c,s=math.cos(self.yaw),math.sin(self.yaw)
        cmd=np.array([c*x+s*y,s*x-c*y])/1000
        received=clock()
        if tag!=self.route_id:
            # The small velocity sample can arrive before the trajectory
            # on another DDS topic. Buffer one, never apply it unpaired.
            self.pending_cmd=(tag,cmd,received)
            return
        self.cmd,self.cmd_t=cmd,received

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
        pending=getattr(self,'pending_cmd',None)
        self.pending_cmd=None
        self.cmd_t=0.
        self.cmd[:]=0.
        self.route_id=None
        pts=[p.transforms[0].translation for p in m.points if p.transforms]
        self.path=np.array([(p.x,p.y) for p in pts]).reshape(-1,2)
        if not len(pts):
            self.halts+=1
            if self.last_status!='STOP / WAIT PATH':
                print('无可行轨迹，停车等待')
            return
        if len(pts)<2 or not np.isfinite(self.path).all() or norm(self.path[-1]-self.target)>.025:
            raise RuntimeError('无效轨迹或终点错误')
        self.route_id=str(m.header.stamp.sec*10**9+m.header.stamp.nanosec)
        self.plans+=1
        vs=np.array([[p.velocities[0].linear.x,p.velocities[0].linear.y] for p in m.points])
        ts=np.array([p.time_from_start.sec+p.time_from_start.nanosec*1e-9 for p in m.points])
        if np.any(np.diff(ts)<=0) or not np.isfinite(vs).all():
            raise RuntimeError('轨迹时间或速度无效')
        peak=norm(np.diff(vs,axis=0),axis=1)/np.diff(ts)
        print('Reference peaks m/s, m/s²',round(norm(vs,axis=1).max(),3),round(peak.max(),3))
        ref_limit=.5 if self.speed_limit>.12 else .12
        if not (norm(vs,axis=1).max()<=ref_limit+.001 and peak.max()<=.701):
            raise RuntimeError('参考速度或加速度越界')
        if pending and pending[0]==self.route_id and 0<=clock()-pending[2]<=.08:
            self.cmd,self.cmd_t=pending[1:]  # keep its original receive time
        print('轨迹',self.plans,'起点',self.path[0].round(2),'终点',self.path[-1],len(pts),'点')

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

    def filtered(self,m):
        if not self.fresh('clean',m): return
        self.kept=m.width*m.height
        if not self.kept: return
        self.clean_t=clock()
        if self.sim:
            self.cloud.publish(m)
            self.registered(m)

    def request_goal(self,now):
        if not self.goal.get_subscription_count(): return 'WAIT PLANNER'
        if not self.count_publishers('/trial/mpc'): return 'WAIT CONTROL'
        m=PoseStamped(header=Header(frame_id='map',stamp=self.stamp()))
        m.pose.position.x,m.pose.position.y=self.target
        m.pose.orientation.w=1.
        self.goal.publish(m)
        self.goal_stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        self.sent=now
        return None

    def velocity(self,now):
        zero=np.zeros(2)
        if self.done: return zero,'ARRIVED'
        if self.static is None or now-self.map_t>.65 or now-min(self.scan_t,self.odom_t,self.clean_t)>.35:
            return zero,'WAIT SENSOR'
        if not self.sent:
            wait=self.request_goal(now)
            if wait: return zero,wait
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
        cap=min(self.speed_limit,brake)
        target=self.cmd*min(1.,cap/max(speed,1e-9))
        if norm(self.pos-self.target)<.043: target=np.zeros(2)
        change=target-self.applied
        vel=self.applied+change*min(1.,.7*self.period/max(norm(change),1e-9))
        return self.check_live(vel)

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
        gate=self.start_gate
        if not self.armed and not self.sim_started:
            gate.update(self,now,vel,HOME)
            if self.sim and gate.ready:
                self.sim_started=True
                self.begin=now
            if not self.sim_started and not self.chassis:
                vel=np.zeros(2)
        if self.chassis:
            if not self.armed:
                if select.select([sys.stdin],[],[],0)[0]:
                    line=sys.stdin.readline()
                    if not line: raise KeyboardInterrupt
                    if line.strip()=='ARM' and gate.ready:
                        self.armed=True
                        print('已允许输出，按回车停止并退出')
                    else:
                        print('拒绝使能',gate.code,gate.reason if line.strip()=='ARM' else '请输入大写 ARM')
            elif now-self.last_update>.14:
                print('停止输出，控制间隔超过 140 ms')
                raise KeyboardInterrupt
            elif select.select([sys.stdin],[],[],0)[0] or self.done or self.status in ('WAIT SENSOR','OFF PATH','BOUNDS','CHECK START','WAIT MPC'):
                print('停止输出，回车退出或状态变化',self.status)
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
        objects.append(mark(0,Marker.SPHERE,*GOAL,.32,(1.,.7,0.,1.)))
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
        objects.append(label)
        for i,(name,rgb) in enumerate([('A*  RAW',(1.,.48,.08,1.)),('MINCO  PLAN',(.15,.95,.47,1.)),('MPC  TRACK',(.3,.6,1.,1.))]):
            key=mark(6+i,Marker.TEXT_VIEW_FACING,2.1+i*4.2,-.43,.26,rgb)
            key.text=name
            objects.append(key)
        self.extra_markers(objects,mark)
        self.view.publish(MarkerArray(markers=objects))
