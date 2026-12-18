"""同帧对照。场地 CAD 采样加模拟飞点，由安装的 Point-LIO 节点实际过滤。"""
import subprocess
import sys
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


def scene(out):
    data = subprocess.check_output([out/'read_scene', 'src/path_planning/maps/RMUL2026.pcd'])
    points = np.frombuffer(data, '<f4').reshape(-1, 3)
    rng = np.random.default_rng(2026)
    base = points[rng.choice(len(points), 20000, replace=False)]
    noise = rng.uniform([-6,-4,-.23], [6,4,.55], (950,3)).astype('f')
    raw = np.vstack([base, noise])
    return raw[np.linalg.norm(raw, axis=1) > .31]


def process(node, out, raw):
    pub = node.create_publisher(CustomMsg, '/compare/input', qos_profile_sensor_data)
    result = []
    node.create_subscription(PointCloud2, '/compare/output', result.append, qos_profile_sensor_data)
    lio = out/'install/small_point_lio'
    cmd = [lio/'lib/small_point_lio/small_point_lio_node', '--ros-args', '--params-file',
           lio/'share/small_point_lio/config/mid360.yaml', '-p', 'save_pcd:=false',
           '-p', 'denoise_enabled:=true', '-r', '/livox/lidar:=/compare/input',
           '-r', '/livox/filtered_points:=/compare/output']
    proc = subprocess.Popen(cmd)
    try:
        msg = CustomMsg()
        msg.header.frame_id = 'livox_frame'
        msg.timebase = node.get_clock().now().nanoseconds
        msg.points = [CustomPoint(x=float(x), y=float(y), z=float(z), offset_time=i*4000)
                      for i,(x,y,z) in enumerate(raw)]
        msg.point_num = len(msg.points)
        deadline = time.monotonic()+12
        retry = 0
        while not result:
            if proc.poll() is not None or time.monotonic()>deadline:
                raise RuntimeError('未收到滤波结果')
            if pub.get_subscription_count() and time.monotonic()>retry:
                pub.publish(msg)
                retry = time.monotonic()+1
            rclpy.spin_once(node, timeout_sec=.1)
        cloud = result[0]
        kept = np.frombuffer(cloud.data,'<f4').reshape(-1,cloud.point_step//4)[:,:3]
        # 当前滤波器只删点并保持输入顺序，逐点比对，保留重复坐标的计数。
        mask = np.zeros(len(raw), dtype=bool)
        j = 0
        for i,p in enumerate(raw):
            if j < len(kept) and np.array_equal(p,kept[j]):
                mask[i] = True
                j += 1
        if j != len(kept):
            raise RuntimeError('滤波结果与输入帧不符')
        return mask
    finally:
        proc.terminate()
        proc.wait(timeout=5)


def show(node, raw, mask):
    header = Header(frame_id='map')
    tf = StaticTransformBroadcaster(node)
    t = TransformStamped(header=header, child_frame_id='scene')
    t.transform.rotation.w = 1.
    tf.sendTransform(t)
    left, right = [-6.95,0,0], [6.95,0,0]
    messages = []
    for name, points in [('before',raw[mask]+left), ('removed',raw[~mask]+left),
                         ('after',raw[mask]+right)]:
        messages.append((node.create_publisher(PointCloud2,'/compare/'+name,1),
                         create_cloud_xyz32(header,points.astype('f'))))
    labels = MarkerArray()
    def label(x,y,size,text,color=(.83,.91,1.)):
        m = Marker(header=header,id=len(labels.markers),type=Marker.TEXT_VIEW_FACING)
        m.pose.orientation.w = 1.
        m.pose.position.x, m.pose.position.y = float(x),float(y)
        m.scale.z = size
        m.color.r,m.color.g,m.color.b = color
        m.color.a = 1.
        m.text = text
        labels.markers.append(m)
    orange = (1.,.56,.19)
    aqua = (.21,.92,.84)
    label(0,6.55,.52,'RMUL 2026    /    POINT CLOUD')
    label(-6.95,5.25,.52,f'BEFORE     {len(raw):,} pts',orange)
    label(6.95,5.25,.52,f'AFTER     {mask.sum():,} pts',aqua)
    label(-6.95,-5.12,.41,f'Orange   /   {sum(~mask):,} removed',orange)
    label(6.95,-5.12,.41,'Cyan   /   retained points',aqua)
    label(0,-6.38,.36,'CAD sample + simulated noise     |     Adaptive radius filter')
    messages.append((node.create_publisher(MarkerArray,'/compare/labels',1),labels))
    print('Before',len(raw),'After',mask.sum(),'Removed',sum(~mask),flush=True)
    viewer = subprocess.Popen(['rviz2','-d',str(Path(__file__).with_name('compare.rviz').resolve())])
    try:
        while viewer.poll() is None and rclpy.ok():
            for pub,msg in messages:
                pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=.5)
    finally:
        if viewer.poll() is None:
            viewer.terminate()
            viewer.wait()


if __name__ == '__main__':
    root = Path(sys.argv[1])
    rclpy.init(args=[])
    node = rclpy.create_node('rmul_comparison')
    try:
        raw = scene(root)
        show(node,raw,process(node,root,raw))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
