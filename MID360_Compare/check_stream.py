"""仅在隔离测试域 94 中发送带时间戳的模拟帧，检查实时视图。"""
import os
import time
import math
import rclpy
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import PointCloud2

if os.getenv('ROS_DOMAIN_ID') != '94' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
    raise SystemExit('需要独立测试域 94 和 ROS_LOCALHOST_ONLY=1')
rclpy.init()
node = rclpy.create_node('comparison_check')
pub = node.create_publisher(CustomMsg, '/mid360_test/input', qos_profile_sensor_data)
counts = []
node.create_subscription(PointCloud2, '/mid360_compare/pair', lambda m: counts.append(m.width), 10)
deadline = time.monotonic()+10
while pub.get_subscription_count()<1 or not node.count_publishers('/mid360_compare/pair'):
    if time.monotonic()>deadline:
        raise RuntimeError('对比窗口或滤波节点未就绪')
    rclpy.spin_once(node,timeout_sec=.1)
msg = CustomMsg()
msg.header.frame_id = 'livox_frame'
for i in range(20000):
    a = i*math.pi/500
    msg.points.append(CustomPoint(x=4.*math.cos(a), y=4.*math.sin(a), z=i//1000*.02, offset_time=i*4000))
for i in range(100):
    msg.points.append(CustomPoint(x=.5+.21*(i%10), y=-1.+.21*(i//10),z=.1,offset_time=80000000+i))
msg.point_num = len(msg.points)
for frame in range(60):
    start = time.monotonic()
    stamp = node.get_clock().now()
    msg.header.stamp = stamp.to_msg()
    msg.timebase = stamp.nanoseconds
    pub.publish(msg)
    while time.monotonic()-start < .1:
        rclpy.spin_once(node,timeout_sec=.005)
end = time.monotonic()+2.5
while time.monotonic()<end:
    rclpy.spin_once(node,timeout_sec=.05)
print('60 scans, matched:',counts.count(40100),'widths:',set(counts),'last:',counts[-1:])
if counts.count(40100)<50 or set(counts)!={1,40100} or counts[-1]!=1:
    raise RuntimeError('配对、点数或断流清屏检查未通过')
node.destroy_node()
rclpy.shutdown()
