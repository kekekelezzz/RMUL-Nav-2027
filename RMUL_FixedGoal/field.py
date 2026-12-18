"""Site maps. Point-LIO coordinates are in metres, with initial pose at (0,0)."""
from pathlib import Path
from datetime import datetime
import hashlib, json, math, os, signal, socket, subprocess, sys, time
import numpy as np
from scipy.ndimage import maximum_filter
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import TransformStamped, Point
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import StaticTransformBroadcaster
from display import Display

N=201
HOME=np.array([10.05,10.05])
SERVICE='/field/save'
ROOT=Path('demo_maps' if os.getenv('FIELD_FIXTURE')=='1' else 'field_maps').resolve()
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def pcd(path,pts):
    pts=np.asarray(pts,dtype='<f4').reshape(-1,3)
    header=f"""VERSION .7
FIELDS x y z
SIZE 4 4 4
TYPE F F F
COUNT 1 1 1
WIDTH {len(pts)}
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS {len(pts)}
DATA binary
"""
    path.write_bytes(header.encode()+pts.tobytes())

def load():
    pointer=ROOT/'latest.txt'
    if not pointer.exists(): raise SystemExit('尚未保存现场地图。先运行 mapping 和 save。')
    d=(ROOT/pointer.read_text().strip()).resolve()
    if d.parent!=ROOT: raise SystemExit('地图目录错误')
    info=json.loads((d/'info.json').read_text())
    for name in ('field.pcd','navigation.pcd','grid.npy'):
        if sha(d/name)!=info[name]: raise SystemExit('地图文件不完整 '+name)
    grid=np.load(d/'grid.npy',allow_pickle=False)
    if grid.shape!=(N,N) or not np.isin(grid,[0,50,100]).all() or grid[N//2,N//2]!=0:
        raise SystemExit('起点或地图格式无效')
    print('现场地图',d,'雷达离地高度',info['height'],'m')
    return d,info,grid

def xyz(m):
    a=read_points(m,field_names=['x','y','z'],skip_nans=True)
    p=np.column_stack([a['x'],a['y'],a['z']])
    return p[np.isfinite(p).all(axis=1)]

class Survey:
    def __init__(self,height):
        if not .1<=height<=2.: raise ValueError('雷达高度单位为米，范围 0.1~2.0')
        self.height=height
        self.visible=np.zeros((N,N),np.int32)
        self.obstacles=np.zeros_like(self.visible)
        self.voxels=set()
        self.frames=0

    def add(self,pts,pose):
        pts=pts.copy()
        pts[:,2]+=self.height-.30
        pts=pts[(np.abs(pts[:,:2])<9.94).all(axis=1)&(pts[:,2]>-.5)&(pts[:,2]<3.)]
        if not len(pts): return
        self.frames+=1
        # Downsample the 3-D survey separately from the 2-D navigation grid.
        if self.frames%3==1:
            keys=np.floor((pts+[10.,10.,1.])*10).astype(int)
            self.voxels.update(np.unique(keys[:,0]*100000+keys[:,1]*100+keys[:,2]).tolist())
        d=pts[:,:2]-pose
        r=np.linalg.norm(d,axis=1)
        hit=(pts[:,2]>.08)&(pts[:,2]<1.25)
        x,y=np.floor((pts[hit,:2]+HOME)*10).astype(int).T
        self.obstacles[y,x]+=1
        # Conservative ray carving. Stop at nearest in-band return in each
        # angular bin. A floor return may clear only up to its measured range.
        bins=720
        idx=np.floor((np.arctan2(d[:,1],d[:,0])+np.pi)*bins/(2*np.pi)).astype(int)%bins
        nearest=np.full(bins,np.inf)
        np.minimum.at(nearest,idx[hit],r[hit])
        floor=(pts[:,2]>=-.08)&(pts[:,2]<=.08)
        extent=np.zeros(bins)
        np.maximum.at(extent,idx[floor|hit],r[floor|hit])
        limit=np.minimum(extent,nearest)
        theta=(np.arange(bins)+.5)*2*np.pi/bins-np.pi
        rays,step=np.nonzero(np.arange(201)[None,:]*.075<limit[:,None]-.04)
        xx,yy=np.floor((pose+HOME+.075*step[:,None]*np.column_stack(
            [np.cos(theta[rays]),np.sin(theta[rays])]))*10).astype(int).T
        good=(xx>0)&(yy>0)&(xx<N-1)&(yy<N-1)
        self.visible[yy[good],xx[good]]+=1

    def grid(self):
        # 50 unknown, 100 measured obstacle, 0 repeatedly observed free.
        a=np.where(self.visible>=3,0,50).astype(np.uint8)
        a[self.obstacles>0]=100
        return a

    def save(self):
        grid=self.grid()
        if self.frames<12 or len(self.voxels)<100 or (grid==100).sum()<20:
            raise ValueError('有效扫描不足，请确认点云和安装高度，继续扫描')
        if np.any(grid[92:109,92:109]):
            raise ValueError('起点周围 0.8 m 存在未知格或障碍，请补扫或换到更开阔的起点重新建图')
        ROOT.mkdir(exist_ok=True)
        d=ROOT/datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        d.mkdir()
        k=np.array(sorted(self.voxels))
        pcd(d/'field.pcd',(np.column_stack([k//100000,k//100%1000,k%100])+.5)/10-[10.,10.,1.])
        y,x=np.nonzero(grid!=0)
        pcd(d/'navigation.pcd',np.column_stack([(x+.5)/10,(y+.5)/10,np.full(len(x),.4)]))
        np.save(d/'grid.npy',grid)
        info=dict(height=self.height,frames=self.frames,origin=HOME.tolist(),resolution=.1)
        for name in ('field.pcd','navigation.pcd','grid.npy'): info[name]=sha(d/name)
        (d/'info.json').write_text(json.dumps(info,indent=2))
        tmp=ROOT/'.latest.tmp'
        tmp.write_text(d.name)
        tmp.replace(ROOT/'latest.txt')
        return str(d)

class Mapper(Node,Display):
    def __init__(self,height):
        super().__init__('field_survey')
        self.survey=Survey(height)
        self.last_grid=None
        self.pos=np.zeros(2)
        self.last_pose=self.last_scan=self.stamp=0
        self.map_view=self.create_publisher(MarkerArray,'/trial/map_view',
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.objects=self.create_publisher(MarkerArray,'/trial/objects',2)
        self.tf=StaticTransformBroadcaster(self)
        poses=[]
        for parent,child,x,y,z in [('map','odom',*HOME,0.),('base_link','livox_frame',0.,0.,height)]:
            t=TransformStamped()
            t.header.frame_id=parent
            t.child_frame_id=child
            t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=x,y,z
            t.transform.rotation.w=1.
            poses.append(t)
        self.tf.sendTransform(poses)
        self.create_subscription(Odometry,'/Odometry',self.pose,1)
        self.create_subscription(PointCloud2,'/cloud_registered',self.scan,qos_profile_sensor_data)
        self.create_service(Trigger,SERVICE,self.save)
        self.create_timer(.55,self.draw)

    def pose(self,m):
        p=m.pose.pose.position
        if m.header.frame_id!='odom' or not np.isfinite([p.x,p.y]).all(): return
        self.pos=np.array([p.x,p.y])
        self.last_pose=time.monotonic()

    def scan(self,m):
        now=time.monotonic()
        ts=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if ts<=self.stamp or now-self.last_scan<.13 or m.header.frame_id!='odom' or now-self.last_pose>.25: return
        if max(abs(self.pos))>9.5: return
        p=xyz(m)
        if not len(p): return
        self.survey.add(p,self.pos)
        self.last_scan=now
        self.stamp=ts

    def save(self,req,res):
        try:
            if time.monotonic()-min(self.last_scan,self.last_pose)>1: raise ValueError('点云或定位已断流')
            res.message=self.survey.save()
            res.success=True
        except Exception as e: res.message=str(e)
        print('SAVE',res.success,res.message)
        return res

    def draw(self):
        grid=OccupancyGrid()
        grid.header.frame_id='map'
        grid.info.width=grid.info.height=N
        grid.info.resolution=.1
        grid.data=self.survey.grid().ravel().tolist()
        self.draw_map(grid)
        car=Marker(id=0,type=Marker.SPHERE)
        car.header.frame_id='map'
        car.pose.position=Point(x=self.pos[0]+HOME[0],y=self.pos[1]+HOME[1],z=.3)
        car.pose.orientation.w=1.
        car.scale.x=car.scale.y=car.scale.z=.38
        car.color.b=car.color.a=1.
        label=Marker(id=1,type=Marker.TEXT_VIEW_FACING)
        label.header.frame_id='map'
        label.pose.orientation.w=1.
        label.pose.position=Point(x=10.,y=20.65,z=.3)
        label.scale.z=.48
        label.color.r=label.color.g=label.color.b=label.color.a=1.
        state='SCAN' if time.monotonic()-self.last_scan<1 else 'WAIT SENSOR'
        label.text=f'{state}   FRAMES {self.survey.frames}   X {self.pos[0]:.2f}   Y {self.pos[1]:.2f}'
        if os.getenv('FIELD_FIXTURE')=='1': label.text='DEMO   '+label.text
        self.objects.publish(MarkerArray(markers=[car,label]))

def save_client():
    node=Node('field_save')
    srv=node.create_client(Trigger,SERVICE)
    if not srv.wait_for_service(timeout_sec=5): raise SystemExit('未找到 mapping，请保持建图窗口运行')
    f=srv.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node,f,timeout_sec=25)
    if not f.done(): raise SystemExit('保存超时，请检查建图终端')
    if not f.result().success: raise SystemExit(f.result().message)
    print('SAVED',f.result().message)

def mapping():
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--height',type=float,default=.30)
    args=parser.parse_args(sys.argv[2:])
    lock=socket.socket(socket.AF_UNIX)
    try: lock.bind('\0rmul_fixed_'+str(os.getuid())+'_'+os.environ['ROS_DOMAIN_ID'])
    except OSError: raise SystemExit('已有独立工程在运行，请先在旧终端按 Ctrl+C 退出。')
    node=Mapper(args.height)
    jobs=[]
    def start(*cmd):
        jobs.append(subprocess.Popen(cmd,start_new_session=True,stdout=log,stderr=subprocess.STDOUT))
    log=open(Path.home()/'field_mapping.log','w')
    try:
        print('雷达高度',args.height,'m。保持起始位置与正前方标记。另开终端执行 bash run.sh save')
        if os.getenv('FIELD_FIXTURE')!='1':
            start('ros2','run','small_point_lio','small_point_lio_node','--ros-args','--params-file','mid360.yaml','-p','save_pcd:=false')
            start('ros2','launch','livox_ros_driver2','msg_MID360_launch.py')
            start('rviz2','-d',str(Path('field.rviz').resolve()))
        while rclpy.ok() and all(j.poll() is None for j in jobs):
            rclpy.spin_once(node,timeout_sec=.1)
    finally:
        for job in jobs:
            if job.poll() is None: os.killpg(job.pid,signal.SIGINT)
        for job in jobs:
            try: job.wait(4)
            except subprocess.TimeoutExpired: os.killpg(job.pid,signal.SIGKILL)
        node.destroy_node()

if __name__=='__main__':
    rclpy.init()
    for sig in (signal.SIGHUP,signal.SIGTERM): signal.signal(sig,lambda *_:sys.exit(1))
    try:
        if sys.argv[1]=='save': save_client()
        else: mapping()
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): rclpy.shutdown()
