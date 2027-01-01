"""仅测试动态重规划，不接收比赛决策或目标编号。"""
import argparse
import math
import os
import select
import signal
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Header
from trajectory_msgs.msg import MultiDOFJointTrajectory

from aim_relay import AimRelay, ZERO


DEFAULT_GOAL = ('left', 2.0)
ARRIVAL_RADIUS = .15
DIRECTIONS = {'left': '左移', 'right': '右移', 'forward': '前进'}
ALIASES = {'左': 'left', '左边': 'left', '左移': 'left',
           '右': 'right', '右边': 'right', '右移': 'right',
           '前': 'forward', '前面': 'forward', '前进': 'forward', 'front': 'forward'}


def parse_command(argv):
    parser = argparse.ArgumentParser(
        prog='bash run.sh', usage='%(prog)s {observe,drive} [方向 距离] | %(prog)s stop',
        description='方向为左/右/前或 left/right/forward，距离单位为米。省略两项默认左移 2 米。')
    parser.add_argument('mode', choices=('observe', 'drive', 'stop'))
    parser.add_argument('direction', nargs='?')
    parser.add_argument('distance', nargs='?', type=float)
    args = parser.parse_args(argv)
    if args.direction is None:
        return args.mode, DEFAULT_GOAL
    if args.mode == 'stop' or args.distance is None:
        parser.error('请同时指定方向和距离，例如 bash run.sh observe right 1.5')
    direction = args.direction.lower()
    direction = ALIASES.get(direction, direction)
    if direction not in DIRECTIONS:
        parser.error('方向只能是左、右、前（left、right、forward）')
    if not math.isfinite(args.distance) or args.distance <= ARRIVAL_RADIUS:
        parser.error(f'距离必须是大于到达半径 {ARRIVAL_RADIUS} 米的有限数值')
    return args.mode, (direction, args.distance)


def relative_goal(pose, direction, distance):
    q = pose.orientation
    if not all(map(math.isfinite, (pose.position.x, pose.position.y, q.x, q.y, q.z, q.w))):
        raise ValueError('里程计包含无效数值')
    if abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) > .01:
        raise ValueError('里程计姿态无效')
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    # 里程计车体系为前 x、左 y。自瞄接口的右正约定只用于速度转发。
    forward = distance if direction == 'forward' else 0.
    left = {'left': distance, 'right': -distance, 'forward': 0.}[direction]
    c, s = math.cos(yaw), math.sin(yaw)
    return pose.position.x + forward*c - left*s, pose.position.y + forward*s + left*c


class LeftTest(Node):
    def __init__(self, relay=None, command=DEFAULT_GOAL):
        super().__init__('come_on1_left_test')
        self.direction, self.distance = command
        print(f'本轮目标：按起步时车头方向{DIRECTIONS[self.direction]} {self.distance:g} m')
        self.relay = relay
        self.done = self.valid = False
        self.target = None
        self.last_scan = self.last_odom = self.last_mpc = 0.
        cfg = Path(__file__).resolve().parent / 'src/path_planning/config/path_planning.params.yaml'
        self.params = yaml.safe_load(cfg.read_text())['path_planning_node']['ros__parameters']
        self.pub = self.create_publisher(PoseStamped, '/come_on1/goal', 1)
        self.create_subscription(Bool, '/come_on1/estop', self.estop, 1)
        self.create_subscription(Header, '/come_on1/scan_ready', self.scan, 1)
        self.create_subscription(Odometry, '/Odometry', self.odom, 1)
        self.create_subscription(MultiDOFJointTrajectory, '/planned_trajectory', self.trajectory, 10)
        self.create_subscription(Vector3Stamped, '/come_on1/mpc', self.speed, 1)
        self.create_timer(.025, self.check)
        print('等待里程计、规划节点和首帧地图。回车或 Ctrl+C 结束本次测试。')

    def send(self, cmd):
        if self.relay is not None:
            self.relay.update(*cmd)

    def stop(self, reason):
        if not self.done:
            self.done = True
            self.valid = False
            print('本次测试结束，', reason)
            self.send(ZERO)

    def estop(self, msg):
        if msg.data:
            self.stop('收到独立急停')

    def scan(self, msg):
        self.last_scan = time.monotonic()

    def check(self):
        if self.done or self.target is None:
            return
        now = time.monotonic()
        if now-self.last_odom > .35 or now-self.last_scan > 1.1 or now-self.last_mpc > .35:
            self.stop('里程计、地图或 MPC 断流')

    def odom(self, msg):
        now = time.monotonic()
        self.last_odom = now
        if self.done:
            return
        pose = msg.pose.pose
        target = relative_goal(pose, self.direction, self.distance)
        if self.target is None:
            if now-self.last_scan > 1.1 or now-self.last_mpc > .35 or not self.pub.get_subscription_count():
                return
            self.target = target  # 只取启动姿态一次，之后重规划不移动终点。
            goal = PoseStamped()
            goal.header.frame_id = 'map'
            self.start = self.get_clock().now()
            goal.header.stamp = self.start.to_msg()
            goal.pose.position.x = target[0] + self.params['odom_to_map_x']
            goal.pose.position.y = target[1] + self.params['odom_to_map_y']
            # 与 PathPlanningNode.h 的 resolution = 10 格/米一致，越界时不截断目标。
            if not (0 <= goal.pose.position.x < self.params['map_size_x']/10 and
                    0 <= goal.pose.position.y < self.params['map_size_y']/10):
                self.stop('目标超出当前地图范围，请缩短距离或更换方向')
                return
            goal.pose.orientation.w = 1.
            self.pub.publish(goal)
            print(f'固定{DIRECTIONS[self.direction]} {self.distance:g} m，里程计系目标', self.target)
        elif math.hypot(pose.position.x-self.target[0], pose.position.y-self.target[1]) <= ARRIVAL_RADIUS:
            self.stop('到达目标')

    def trajectory(self, msg):
        if self.done or self.target is None:
            return
        stamp = msg.header.stamp
        if not msg.points:
            self.valid = False
            self.send(ZERO)
            print('原轨迹失效，零速等待重规划')
        elif stamp.sec*10**9 + stamp.nanosec >= self.start.nanoseconds:
            self.route_stamp = stamp
            self.valid = True
            print('新轨迹', len(msg.points), '点')

    def speed(self, msg):
        if self.done:
            return
        self.last_mpc = time.monotonic()
        self.check()
        if not self.done:
            if self.valid and msg.header.stamp == self.route_stamp:
                # YH 已完成车体系转换。只在进入自瞄接口时换算为整毫米每秒。
                self.send((int(1000*msg.vector.x), int(1000*msg.vector.y)))
            else:
                self.send(ZERO)


def request_stop():
    node = Node('come_on1_stop')
    try:
        pub = node.create_publisher(Bool, '/come_on1/estop', 1)
        deadline = time.monotonic()+2.
        while time.monotonic() < deadline:
            if pub.get_subscription_count():
                for _ in range(5):
                    pub.publish(Bool(data=True))
                    time.sleep(.04)
                print('已发出软件急停，请核实底盘状态')
                return
            time.sleep(.025)
        raise SystemExit('未找到测试节点，无法确认停车。紧急情况请直接使用硬件急停。')
    finally:
        node.destroy_node()


def main(mode, command):
    if os.environ.get('ROS_DOMAIN_ID') != '84' or mode not in ('observe', 'drive', 'stop'):
        raise SystemExit('请通过 bash run.sh 运行')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    relay = node = None
    try:
        if mode == 'stop':
            return request_stop()
        node = LeftTest(command=command)
        if mode == 'drive':
            if not sys.stdin.isatty():
                raise SystemExit('实车测试需要交互终端')
            print('实车转发模式，确保硬件急停可用，按回车停止。')
            relay = AimRelay()
            node.relay = relay
        else:
            print('观察模式，仅计算，不向自瞄发速度')
        while not node.done:
            if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                node.stop('回车停止')
                break
            rclpy.spin_once(node, timeout_sec=.025)
    except KeyboardInterrupt:
        print('用户中止')
    finally:
        if relay is not None:
            relay.close()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    def interrupt(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupt)
    main(*parse_command(sys.argv[1:]))
