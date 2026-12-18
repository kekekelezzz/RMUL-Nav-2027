"""显示同一时间戳的 Livox 原始点与比赛滤波输出。"""
import argparse
import json
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


class View:
    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(PointCloud2, '/mid360_compare/pair', 1)
        self.labels = node.create_publisher(MarkerArray, '/mid360_compare/status', 1)
        self.tf = StaticTransformBroadcaster(node)
        tf = TransformStamped()
        tf.header.frame_id = 'comparison'
        tf.child_frame_id = 'view_origin'
        tf.transform.rotation.w = 1.
        self.tf.sendTransform(tf)
        self.pending = [{}, {}]
        self.last = self.report = 0
        self.frames = 0
        self.reason = 'Waiting for MID-360'
        for i, name in enumerate(['/mid360_compare/raw','/mid360_compare/clean']):
            node.create_subscription(PointCloud2, name, lambda m, side=i: self.receive(side,m),
                                     qos_profile_sensor_data)
        node.create_timer(.5, self.watch)

    def watch(self):
        if time.monotonic()-self.last > 1.5:
            self.pending = [{}, {}]
            self.draw(np.empty((0,3)), np.empty((0,3)), self.reason)

    def receive(self, side, msg):
        stamp = msg.header.stamp
        key = (stamp.sec, stamp.nanosec, msg.header.frame_id)
        cache = self.pending[side]
        cache[key] = msg
        if len(cache)>5:
            cache.pop(next(iter(cache)))
        if key not in self.pending[1-side]:
            return
        raw, filtered = [q.pop(key) for q in self.pending]
        xyz = np.frombuffer(raw.data,'<f4').reshape(-1,raw.point_step//4)[:,:3]
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        clean = np.frombuffer(filtered.data,'<f4').reshape(-1,filtered.point_step//4)[:,:3]
        self.last = time.monotonic()
        self.frames += 1
        status = f'Frame {self.frames}   |   Removed {len(xyz)-len(clean):,}   |   Invalid {raw.width-len(xyz)}'
        self.draw(xyz, clean, status)
        if self.last-self.report >= 2:
            print(status, 'raw', len(xyz), 'filtered', len(clean), flush=True)
            self.report = self.last

    def draw(self, raw, clean, status):
        # 单条消息提交整对画面。仅显示坐标作相同比例缩放和平移。
        scale = 4.7/max(1.,float(np.abs(raw[:,:2]).max(initial=0)))
        header = Header(frame_id='comparison',stamp=self.node.get_clock().now().to_msg())
        data = np.empty((len(raw)+len(clean),4), dtype='<f4')
        for block,pts,x,rgb in [(data[:len(raw)],raw,-5.7,0xffac54),
                                (data[len(raw):],clean,5.7,0x39e6d0)]:
            block[:,:3] = pts*scale
            block[:,0] += x
            block[:,3].view('<u4')[:] = rgb
        fields = [PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1)
                  for i,n in enumerate(('x','y','z','rgb'))]
        # 空帧使用视野外占位点，防止 RViz 沿用断流前的画面。
        if not len(data):
            data = np.array([[10000,10000,0,0]],dtype='<f4')
        cloud = PointCloud2(header=header,height=1,width=len(data),fields=fields,
                            point_step=16,row_step=len(data)*16,is_dense=True)
        cloud.data.frombytes(data.tobytes())
        self.pub.publish(cloud)
        labels = MarkerArray()
        for x,y,title,color in [(-5.7,5.4,f'RAW  {len(raw):,}',(1.,.67,.33)),
                                (5.7,5.4,f'FILTERED  {len(clean):,}',(.22,.9,.82)),
                                (0.,-5.5,status,(.84,.9,1.))]:
            m = Marker(header=header,id=len(labels.markers),type=Marker.TEXT_VIEW_FACING)
            m.pose.position.x, m.pose.position.y = x,y
            m.pose.orientation.w = 1.
            m.scale.z = .42 if x else .33
            m.color.r,m.color.g,m.color.b = color
            m.color.a = 1.
            m.text = title
            labels.markers.append(m)
        self.labels.publish(labels)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('install',type=Path)
    parser.add_argument('--external',action='store_true')
    parser.add_argument('--topic',default='/livox/lidar')
    args = parser.parse_args()
    lio = args.install/'small_point_lio'
    params = lio/'share/small_point_lio/config/mid360.yaml'
    if not yaml.safe_load(params.read_text())['small_point_lio']['ros__parameters']['denoise_enabled']:
        raise RuntimeError('所选比赛配置未开启 denoise_enabled')
    config = args.install/'livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json'
    host = json.loads(config.read_text())['MID360']['host_net_info']['point_data_ip']
    rclpy.init(args=[])
    node = rclpy.create_node('mid360_compare')
    view = View(node)
    procs = []
    def start(command):
        child = subprocess.Popen(command,start_new_session=True)
        procs.append(child)
        return child
    try:
        worker = start([lio/'lib/small_point_lio/small_point_lio_node','--ros-args',
                        '--params-file',params,'-p','preview_only:=true','-p','save_pcd:=false',
                        '-p','lidar_topic:='+args.topic,'-r','/livox/filtered_points:=/mid360_compare/clean',
                        '-r','/Odometry:=/mid360_compare/odom','-r','/cloud_registered:=/mid360_compare/map',
                        '-r','/map_save:=/mid360_compare/map_save'])
        viewer = start(['rviz2','-d',str(Path('live.rviz').resolve())])
        driver = None
        check = 0
        while rclpy.ok() and viewer.poll() is None:
            if worker.poll() is not None:
                raise RuntimeError('滤波节点退出，请检查配置与编译结果')
            if not args.external and not driver and time.monotonic()>check:
                check = time.monotonic()+2
                addresses = subprocess.check_output(['hostname','-I'],text=True).split()
                if host not in addresses:
                    view.reason = 'Waiting for host IP  '+host
                elif not node.count_publishers(args.topic):
                    view.reason = 'Waiting for MID-360'
                    driver = start(['ros2','launch','livox_ros_driver2','msg_MID360_launch.py'])
            if driver and driver.poll() is not None:
                view.reason = 'Driver stopped - check network'
            rclpy.spin_once(node,timeout_sec=.1)
    finally:
        import os
        for child in reversed(procs):
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:
                    child.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid,signal.SIGKILL)
                    child.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
