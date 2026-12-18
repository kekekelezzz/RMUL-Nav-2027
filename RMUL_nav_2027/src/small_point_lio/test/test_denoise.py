#!/usr/bin/env python3
"""使用合成 Livox 消息对比实际安装的 Point-LIO 节点，不启动硬件驱动。"""
import math
import struct
import subprocess
import sys
import tempfile
import time
import yaml
from pathlib import Path

import rclpy
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2
from tf2_ros import StaticTransformBroadcaster


def run(prefix, enabled):
    node = rclpy.create_node('rmul_filter_test')
    ns = '/rmul_filter_test/' + ('on' if enabled else 'off')
    received = []
    pub = node.create_publisher(CustomMsg, ns+'/scan', qos_profile_sensor_data)
    node.create_subscription(PointCloud2, ns+'/filtered', received.append, qos_profile_sensor_data)
    command = [str(prefix/'lib/small_point_lio/small_point_lio_node'), '--ros-args',
               '--params-file', str(prefix/'share/small_point_lio/config/mid360.yaml'),
               '-p', 'save_pcd:=false', '-p', 'denoise_enabled:='+str(enabled).lower()]
    for name, alias in [('livox/lidar', 'scan'), ('livox/filtered_points', 'filtered'),
                        ('livox/imu', 'imu'), ('Odometry', 'odom'), ('cloud_registered', 'map')]:
        command.extend(['-r', '/'+name+':='+ns+'/'+alias])
    log = tempfile.TemporaryFile()
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)

    def wait(predicate):
        deadline = time.monotonic()+10
        while not predicate():
            if proc.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('未收到 Point-LIO 节点响应')
            rclpy.spin_once(node, timeout_sec=.03)

    def check(points, expected, label, base_ns=None):
        msg = CustomMsg()
        msg.header.frame_id = 'livox_frame'
        stamp = node.get_clock().now() if base_ns is None else Time(nanoseconds=base_ns)
        msg.header.stamp = stamp.to_msg()
        msg.timebase = stamp.nanoseconds
        msg.points = [CustomPoint(x=float(x), y=float(y), z=float(z), offset_time=i*4000)
                      for i, (x, y, z) in enumerate(points)]
        msg.point_num = len(msg.points)
        pub.publish(msg)
        wait(lambda: received)
        cloud = received.pop(0)
        if cloud.header != msg.header or cloud.width != len(expected) or cloud.height != 1:
            raise RuntimeError(f'{label} 预期 {len(expected)} 点，收到 {cloud.width} 点或帧头不符')
        for i, point in enumerate(expected):
            xyz = struct.unpack_from('<fff', cloud.data, i*cloud.point_step)
            if not math.dist(xyz, point) < 1e-5:
                raise RuntimeError(f'{label} 坐标或点序不符 {xyz} / {point}')
        if label:
            print(f'通过 {label}，输入 {len(points)}，保留 {cloud.width}', flush=True)

    def check_lio():
        # 模拟静止 IMU，先完成 200 个采样的重力初始化，再发送覆盖同一时段的扫描。
        imu_pub = node.create_publisher(Imu, ns+'/imu', qos_profile_sensor_data)
        odom, maps = [], []
        node.create_subscription(Odometry, ns+'/odom', odom.append, 10)
        node.create_subscription(PointCloud2, ns+'/map', maps.append, 10)
        tf_pub = StaticTransformBroadcaster(node)
        tf = TransformStamped()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'livox_frame'
        tf.transform.rotation.w = 1.
        tf.transform.translation.z = .3
        tf_pub.sendTransform(tf)
        wait(lambda: imu_pub.get_subscription_count() and node.count_publishers(ns+'/map'))
        start = node.get_clock().now().nanoseconds
        imu = Imu()
        imu.linear_acceleration.z = 1.
        for index in range(300):
            t = start + index*5_000_000
            imu.header.stamp = Time(nanoseconds=t).to_msg()
            imu_pub.publish(imu)
            time.sleep(.002)
            if index >= 239 and index % 20 == 19:
                check(wall+noise, wall, None, t-95_000_000)
                if odom and maps:
                    break
        wait(lambda: odom and maps)
        pos = odom[-1].pose.pose.position
        cloud = maps[-1]
        if not all(math.isfinite(n) for n in (pos.x, pos.y, pos.z)) or cloud.width == 0:
            raise RuntimeError('里程计异常或建图点云为空')
        for i in range(cloud.width):
            xyz = struct.unpack_from('<fff', cloud.data, i*cloud.point_step)
            if not all(math.isfinite(n) for n in xyz) or xyz[0] < 0:
                raise RuntimeError('建图点云出现无效点或负 X 区域的孤立噪声')
        print('通过 静止 IMU 与模拟扫描联测，里程计及配准点云均有输出')

    try:
        wait(lambda: pub.get_subscription_count() and node.count_publishers(ns+'/filtered'))
        # 等待传感器 QoS 的双方完成匹配。
        time.sleep(.4)
        wall = [(3, (i-100)*.025, j*.025) for j in range(100) for i in range(200)]
        noise = [(-2-i*.5, -3+j*.5, .2) for i in range(20) for j in range(10)]
        points = wall + noise
        check(points, wall if enabled else points, '开启降噪' if enabled else '关闭降噪对照')
        if enabled:
            close = [(3.04, i*.4, .5) for i in range(-5, 5)]
            check(points+close, wall+close, '贴墙噪声仍有邻点，预期保留 10 个')
            near = [(1, 0, 0), (1, .16, 0)]
            far = [(10, 0, 0), (10, .16, 0)]
            thin = [(-.01, 2, .2), (.01, 2, .2)]
            check(near+far+thin, far+thin, '距离自适应、跨格细小物体')
            cfg = yaml.safe_load((prefix/'share/small_point_lio/config/mid360.yaml').read_text())
            beyond = cfg['small_point_lio']['ros__parameters']['max_distance'] + 3.
            invalid = [(float('nan'), 0, 0), (float('inf'), 0, 0),
                       (.1, 0, 0), (.11, 0, 0), (beyond, 1, 1), (beyond, 1, 1.01)]
            check(invalid+thin, thin, '无效值和超量程点')
            check([(3, 0, 0)], [], '单点不计自身')
            check([], [], '空帧')
            check(far, far, '空帧后恢复')
            check_lio()
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        log.seek(0)
        for line in log.read().decode(errors='replace').splitlines():
            if 'LiDAR raw=' in line or 'ERROR' in line or proc.returncode:
                print(line)
        log.close()
        node.destroy_node()


if __name__ == '__main__':
    rclpy.init(args=[])
    try:
        for state in (False, True):
            run(Path(sys.argv[1]), state)
    finally:
        rclpy.try_shutdown()
