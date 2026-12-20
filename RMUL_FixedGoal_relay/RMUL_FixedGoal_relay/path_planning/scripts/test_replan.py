#!/usr/bin/env python3
"""ROS 2 Humble: python3 test_replan.py [--auto]，独立启动规划器，不连接底盘。"""
import argparse
import math
import os
import select
import socket
import errno
import subprocess
import sys
import tempfile
import termios
import time
import tty
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PointStamped, PoseWithCovarianceStamped, Point
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import StaticTransformBroadcaster
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, Int16MultiArray
from trajectory_msgs.msg import MultiDOFJointTrajectory

PACKAGE = Path(__file__).resolve().parents[1]
PARAMS = PACKAGE / 'config/path_planning.params.yaml'
PREFIX = '/rmul_sim/'
TOPICS = ('Odometry', 'cloud_registered', 'goal_pose', 'planned_path',
          'planned_trajectory', 'obstacle_grid_map', 'grid_cells',
          'safe_corridors', 'trajectory_vel', 'replan_debug')
GOAL = (10., 4.3)
CROSS_FIELD = (10.95, 4.25)
HELP = 'RViz: 2D Pose Estimate 设置起点 | 2D Goal Pose 设置终点 | Publish Point 添加或移除障碍\n终端: u 撤销添加 | 0 清空障碍 | q 退出'


class Simulator(Node):
    def __init__(self, automatic):
        super().__init__('test_replan')
        cfg = yaml.safe_load(PARAMS.read_text())['path_planning_node']['ros__parameters']
        self.ox, self.oy = cfg['odom_to_map_x'], cfg['odom_to_map_y']
        self.radius = cfg['grid_radius']
        self.rows = cfg['map_size_y']
        self.odom = self.create_publisher(Odometry, PREFIX+'Odometry', 10)
        self.cloud = self.create_publisher(PointCloud2, PREFIX+'cloud_registered', 10)
        self.goal = self.create_publisher(PoseStamped, PREFIX+'goal_pose', 10)
        self.sub = self.create_subscription(MultiDOFJointTrajectory,
                                            PREFIX+'planned_trajectory', self.receive, 10)
        self.x, self.y = (self.ox, self.oy) if not automatic else (3.5, 4.3)
        self.cols = cfg['map_size_x']
        self.centers = []
        self.destination = None
        self.viewer = None
        self.manual_mode = not automatic
        if self.manual_mode:
            self.markers = self.create_publisher(Marker, PREFIX+'objects', 10)
            self.create_subscription(PointStamped, PREFIX+'clicked_point', self.click, 10)
            self.create_subscription(PoseWithCovarianceStamped, PREFIX+'initialpose', self.start, 10)
            self.create_subscription(PoseStamped, PREFIX+'target', self.target, 10)
        self.cells = []
        self.events = []
        self.create_timer(0.1, self.publish_inputs)

    def valid(self, header, p):
        return (header.frame_id == 'map' and 0 <= p.x < self.cols/10
                and 0 <= p.y < self.rows/10)

    def start(self, msg):
        p = msg.pose.pose.position
        if self.valid(msg.header, p):
            self.x, self.y = p.x, p.y
            self.publish_inputs()
            status = '重新规划到当前终点' if self.destination else '等待设置终点'
            print(f'已移动起点至 ({self.x:.3f}, {self.y:.3f}) m，{status}', flush=True)
            if self.destination:
                self.pending_goal = time.monotonic() + .2

    def target(self, msg):
        if self.valid(msg.header, msg.pose.position):
            self.destination = msg
            self.pending_goal = None
            self.goal.publish(msg)

    def click(self, msg):
        p = msg.point
        if not self.valid(msg.header, p):
            return
        center = (int(p.x*10), int(p.y*10))
        for old in reversed(self.centers):
            if max(abs(a-b) for a, b in zip(old, center)) <= 1:
                self.centers.remove(old)
                break
        else:
            self.centers.append(center)
        self.refresh()

    def refresh(self):
        self.cells = sorted({(x+i, y+j) for x, y in self.centers
                             for i in range(-1, 2) for j in range(-1, 2)
                             if 0 <= x+i < self.cols and 0 <= y+j < self.rows})
        print(f'自定义障碍 {len(self.centers)} 个', flush=True)
        self.publish_inputs()

    def draw(self, stamp):
        end = self.destination.pose.position if self.destination else None
        for idx, points in enumerate(([Point(x=self.x, y=self.y, z=.12)],
                                      [Point(x=(x+.5)/10, y=(y+.5)/10, z=.08)
                                       for x, y in self.cells],
                                      [Point(x=end.x, y=end.y, z=.12)] if end else [])):
            marker = Marker()
            marker.header = Header(frame_id='map', stamp=stamp)
            marker.id = idx
            marker.type = Marker.CUBE_LIST if idx == 1 else Marker.SPHERE_LIST
            marker.action = Marker.ADD if points else Marker.DELETE
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = marker.scale.z = .1 if idx == 1 else .32
            marker.color.r, marker.color.g, marker.color.b = (1., .1, .02) if idx else (0., .45, 1.)
            if idx == 2:
                marker.color.r, marker.color.g, marker.color.b = 1., .75, .0
            marker.color.a = 1.
            marker.points = points
            self.markers.publish(marker)

    def publish_inputs(self):
        stamp = self.get_clock().now().to_msg()
        msg = Odometry()
        msg.header = Header(stamp=stamp, frame_id='odom')
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self.x - self.ox
        msg.pose.pose.position.y = self.y - self.oy
        if self.manual_mode:
            self.draw(stamp)
        msg.pose.pose.orientation.w = 1.
        self.odom.publish(msg)
        # 在栅格中心生成点，避免浮点舍入跨格。空场景保留一个被高度过滤的点。
        points = [((i+.5)/10-self.ox, (j+.5)/10-self.oy, .3) for i, j in self.cells]
        self.cloud.publish(create_cloud_xyz32(msg.header, points or [(0., 0., 5.)]))

    def receive(self, msg):
        xy = [(p.transforms[0].translation.x, p.transforms[0].translation.y)
              for p in msg.points if p.transforms]
        if not self.manual_mode:
            self.events.append(xy)

        def endpoint(point):
            if not point.transforms:
                return '坐标不可用'
            pos = point.transforms[0].translation
            return f'({pos.x:.3f}, {pos.y:.3f}) m'

        lines = ['========== 规划结果 ==========',
                 f'设置起点  ({self.x:.3f}, {self.y:.3f}) m']
        if msg.points:
            lines.extend([f'轨迹起点  {endpoint(msg.points[0])}',
                          f'轨迹终点  {endpoint(msg.points[-1])}'])
        else:
            lines.append('当前无路，收到空轨迹')
        lines.append(f'轨迹点数  {len(msg.points)}')
        print('\n'.join(lines), flush=True)

    def spin(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            if self.process.poll() is not None:
                raise RuntimeError('规划器提前退出')
            rclpy.spin_once(self, timeout_sec=.04)

    def scene(self, key):
        if key == 'r':
            self.x, self.cells = 3.5, []
            self.spin(1.1)
            pose = PoseStamped()
            pose.header = Header(stamp=self.get_clock().now().to_msg(), frame_id='map')
            pose.pose.position.x, pose.pose.position.y = GOAL
            pose.pose.orientation.w = 1.
            self.goal.publish(pose)
        elif key in '123':
            cx, cy = {'1': (65, 43), '2': (65, 64), '3': (50, 43)}[key]
            if key == '3':
                self.x = 7.5
            self.cells = [(i, j) for i in range(cx-1, cx+2) for j in range(cy-2, cy+3)]
        elif key == '4':
            self.cells = [(65, j) for j in range(self.rows)]
        elif key == '0':
            self.cells = []
        elif key in 'ad':
            self.x = min(10., max(3.5, self.x + (.5 if key == 'd' else -.5)))
        else:
            return
        print(f'场景 {key}，机器人 x={self.x}，障碍栅格 {len(self.cells)}', flush=True)
        self.publish_inputs()

    def automatic(self):
        for key, expected in [('r', '初始轨迹'), ('2', '不重规划'), ('3', '不重规划'),
                              ('r', '初始轨迹'), ('1', '绕行'), ('4', '空轨迹'), ('0', '恢复')]:
            self.events.clear()
            self.scene(key)
            if expected == '不重规划':
                self.spin(1.6)
                ok = not self.events
            elif expected == '空轨迹':
                self.spin(6, lambda: bool(self.events))
                ok = self.events == [[]]
            else:
                self.spin(8, lambda: any(self.events))
                xy = self.events[-1] if self.events else []
                ok = bool(xy) and math.dist(xy[-1], GOAL) < .2
                if expected == '绕行' and ok:
                    # 每隔至多 2 cm 检查一次插值位置是否进入方形膨胀区。
                    for a, b in zip(xy, xy[1:]):
                        n = max(1, math.ceil(math.dist(a, b)/.02))
                        for k in range(n+1):
                            x, y = [math.floor(10*(u+(v-u)*k/n)) for u, v in zip(a, b)]
                            if any(max(abs(i-x), abs(j-y)) <= self.radius for i, j in self.cells):
                                ok = False
                    self.events.clear()
                    self.spin(1.2)
                    ok = ok and not self.events
            if not ok:
                raise RuntimeError(f'场景 {key} 未通过，预期 {expected}')
            print('通过', expected, flush=True)

    def match(self):
        """在真实点云投影上验证跨场轨迹、动态障碍、断路恢复与反向通行。"""
        self.manual_mode = False
        maps = []
        sub = self.create_subscription(OccupancyGrid, PREFIX+'obstacle_grid_map', maps.append, 1)
        self.spin(5, lambda: bool(maps))
        self.destroy_subscription(sub)
        if not maps:
            raise RuntimeError('未收到 RMUL 地图')
        base = maps[0]
        info = base.info
        occupied = base.data.count(100)
        if ((info.width, info.height) != (126, 86) or abs(info.resolution - .1) > 1e-6
                or not 3800 < occupied < 4500):
            raise RuntimeError(f'地图投影异常 {info.width} × {info.height}，占用 {occupied}')
        print(f'RMUL 地图 {info.width} × {info.height}，障碍 {occupied} 格，可行 {base.data.count(0)} 格')

        def free(x, y, relaxed=()):
            if not (0 <= x < self.cols and 0 <= y < self.rows):
                return False
            if any(max(abs(i-x), abs(j-y)) <= self.radius for i, j in self.cells):
                return False
            value = base.data[y*self.cols+x]
            return value == 0 or (value == 50 and any(
                max(abs(i-x), abs(j-y)) <= self.radius for i, j in relaxed))

        cfg = PACKAGE.parent / 'go_go_go/config/go_go_go.params.yaml'
        points = yaml.safe_load(cfg.read_text())['go_go_go_node']['ros__parameters']
        if (points['odom_to_map_x'], points['odom_to_map_y']) != (self.ox, self.oy):
            raise RuntimeError('规划器与控制器的地图原点不一致')
        for name in ('origin', 'left_patrol', 'right_patrol', 'front_patrol', 'back_patrol', 'sign'):
            if not free(math.floor(10*points[name+'_x']), math.floor(10*points[name+'_y'])):
                raise RuntimeError(f'{name} 不在空闲栅格内')

        def send(goal):
            pose = PoseStamped()
            pose.header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
            pose.pose.orientation.w = 1.
            pose.pose.position.x, pose.pose.position.y = goal
            self.goal.publish(pose)

        def verify(title, goal, relaxed=()):
            self.spin(15, lambda: bool(self.events))
            if not self.events:
                raise RuntimeError(f'{title} 未发布轨迹')
            xy = self.events[-1]
            if goal is None:
                if xy:
                    raise RuntimeError(f'{title} 应发布空轨迹')
            else:
                if (len(xy) < 2 or math.dist(xy[0], (self.x, self.y)) > .001
                        or math.dist(xy[-1], goal) > .001):
                    raise RuntimeError(f'{title} 无有效轨迹或端点偏离')
                # 逐段按不超过 1 cm 的间距检查，覆盖稀疏轨迹点之间的位置。
                for a, b in zip(xy, xy[1:]):
                    n = max(1, math.ceil(math.dist(a, b)/.01))
                    for k in range(n+1):
                        x, y = [math.floor(10*(u+(v-u)*k/n)) for u, v in zip(a, b)]
                        if not free(x, y, relaxed):
                            raise RuntimeError(f'{title} 进入障碍或膨胀区 {(x, y)}')
            self.spin(.8)
            if len(self.events) != 1:
                raise RuntimeError(f'{title} 地图未改变时重复规划')
            self.events.clear()
            length = sum(math.dist(a,b) for a,b in zip(xy,xy[1:]))
            print(f'通过 {title}，{len(xy)} 点，{length:.2f} m', flush=True)
            return xy

        home = self.x, self.y
        self.spin(1.)
        send(CROSS_FIELD)
        route = verify('跨场', CROSS_FIELD)
        x, y = min(route, key=lambda p: math.dist(p, (6.3, 4.3)))
        self.centers = [(math.floor(10*x), math.floor(10*y))]
        self.refresh()
        verify('中央绕行', CROSS_FIELD)
        self.centers = []
        self.cells = [(40, j) for j in range(self.rows)]
        self.publish_inputs()
        verify('通道封闭', None)
        self.refresh()
        verify('移除障碍恢复', CROSS_FIELD)
        self.x, self.y = CROSS_FIELD
        self.spin(.8)
        self.events.clear()
        send(home)
        verify('反向跨场', home)
        send((8.75, 3.05))
        verify('拒绝障碍内目标', None)
        send((-.01, 3.05))
        verify('拒绝越界目标', None)

        # 复现 RViz 选点记录。只允许指定端点附近的静态膨胀格例外。
        edge = (1.8882356, 8.1039219)
        cell = (18, 81)
        if base.data[81*self.cols+18] != 50:
            raise RuntimeError('截图起点已不在静态膨胀区，请检查地图')
        send(edge)
        verify('终点在静态膨胀区', edge, [cell])
        self.x, self.y = edge
        self.spin(.7)
        send(CROSS_FIELD)
        verify('截图起点从静态膨胀区出发', CROSS_FIELD, [cell])
        maps.clear()
        sub = self.create_subscription(OccupancyGrid, PREFIX+'obstacle_grid_map', maps.append, 1)
        self.spin(3, lambda: bool(maps))
        self.destroy_subscription(sub)
        if not maps or maps[-1].data != base.data:
            raise RuntimeError('端点规划后静态地图未恢复')
        # 障碍位于起点旁边，只有动态膨胀区与起点重叠。
        self.cells = [(18, 78)]
        self.publish_inputs()
        verify('起点叠加动态膨胀时阻止通行', None)
        self.refresh()
        verify('动态障碍移除后从膨胀区恢复', CROSS_FIELD, [cell])
        self.x, self.y = 1.85, 8.45
        self.spin(.7)
        send(CROSS_FIELD)
        verify('拒绝实体障碍内起点', None)

    def control(self, log):
        """按控制器 0.1 s 周期积分模拟平移，固定 yaw=0，车体右轴与地图 Y 相反。"""
        self.manual_mode = False
        pkg = PACKAGE.parent / 'go_go_go'
        params = pkg / 'config/go_go_go.params.yaml'
        speed = yaml.safe_load(params.read_text())['go_go_go_node']['ros__parameters']['max_lin_speed']
        command = [os.environ['RMUL_CONTROL'], '--ros-args', '--params-file', str(params),
                   '-p', 'use_odom_tf:=false']
        for name in ('Odometry', 'planned_path', 'planned_trajectory', 'target_number',
                     'target_pos', 'goal_pose'):
            command.extend(['-r', '/'+name+':='+PREFIX+name])
        velocities = []

        def integrate(msg):
            vx, vy = msg.data
            if math.hypot(vx, vy) > speed*1000 + 1:
                raise RuntimeError('控制器速度超出配置值')
            velocities.append((vx, vy))
            self.x += vx * .0001
            self.y -= vy * .0001

        self.create_subscription(Int16MultiArray, PREFIX+'target_pos', integrate, 10)
        controller = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            self.spin(8, lambda: len(velocities) >= 3 and
                      self.count_subscribers(PREFIX+'planned_trajectory') >= 2)
            if len(velocities) < 3 or any(v != (0, 0) for v in velocities):
                raise RuntimeError('控制器未正常启动或空闲时速度非零')
            goal = (self.ox, self.oy - 2.)
            pose = PoseStamped()
            pose.header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
            pose.pose.orientation.w = 1.
            pose.pose.position.x, pose.pose.position.y = goal
            self.goal.publish(pose)

            def stopped():
                return (math.dist((self.x, self.y), goal) <= .15 and
                        velocities[-3:] == [(0, 0)] * 3)

            self.spin(24, stopped)
            error = math.dist((self.x, self.y), goal)
            if not self.events or not self.events[-1] or not stopped():
                raise RuntimeError(f'闭环未到达或未停车，误差 {error:.3f} m')
            peak = max(math.hypot(*v) for v in velocities) / 1000.
            print(f'通过 MPC 直线闭环，停车误差 {error:.3f} m，峰值 {peak:.3f} m/s')
        finally:
            stop_process(controller)

    def draw_map(self, grid):
        # VirtualBox 中 RViz 的索引纹理可能无法链接。将同行同色格合并为矩形，
        # 仅地图变化时重绘。数据直接取自规划器发布的 OccupancyGrid。
        if grid.data == self.last_grid:
            return
        self.last_grid = grid.data
        layers = {}
        for value, color in [(0, (.86, .90, .92)), (50, (.47, .56, .62)), (100, (.09, .15, .21))]:
            m = Marker()
            m.header = grid.header
            m.ns, m.id, m.type = 'rmul', value, Marker.TRIANGLE_LIST
            m.scale.x = m.scale.y = m.scale.z = 1.
            m.pose.orientation.w = 1.
            m.color.r, m.color.g, m.color.b = color
            m.color.a = 1.
            layers[value] = m
        cols, step = grid.info.width, grid.info.resolution
        for y in range(grid.info.height):
            row = grid.data[y*cols:(y+1)*cols]
            x = 0
            while x < cols:
                value = row[x]
                end = x + 1
                while end < cols and row[end] == value:
                    end += 1
                if value in layers:
                    a, b, c, d = [Point(x=i*step, y=j*step) for i, j in
                                  [(x,y), (end,y), (end,y+1), (x,y+1)]]
                    layers[value].points.extend([a,b,c,a,c,d])
                x = end
        for layer in layers.values():
            if not layer.points:
                layer.action = Marker.DELETE
        self.map_view.publish(MarkerArray(markers=list(layers.values())))

    def manual(self):
        self.static_tf = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        tf.child_frame_id = 'odom'
        tf.transform.translation.x, tf.transform.translation.y = self.ox, self.oy
        tf.transform.rotation.w = 1.
        self.static_tf.sendTransform(tf)
        self.last_grid = None
        self.map_view = self.create_publisher(MarkerArray, PREFIX+'map_view',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, PREFIX+'obstacle_grid_map', self.draw_map, 1)
        self.pending_goal = None
        print(HELP)
        if self.viewer:
            self.spin(15, lambda: self.count_subscribers(PREFIX+'planned_path') > 0
                      or self.viewer.poll() is not None)
            if self.viewer.poll() is not None:
                raise RuntimeError('RViz2 启动失败或窗口已关闭')
            self.spin(.5)
            if self.destination is None:
                pose = PoseStamped()
                pose.header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
                pose.pose.orientation.w = 1.
                pose.pose.position.x, pose.pose.position.y = CROSS_FIELD
                self.target(pose)
        old = termios.tcgetattr(sys.stdin)
        try:
            tty.setcbreak(sys.stdin.fileno())
            while rclpy.ok():
                if self.viewer and self.viewer.poll() is not None:
                    break
                self.spin(.05)
                if self.pending_goal and time.monotonic() >= self.pending_goal:
                    self.target(self.destination)
                if select.select([sys.stdin], [], [], 0)[0]:
                    key = sys.stdin.read(1).lower()
                    if key in ('q', ''):
                        break
                    if key == '0':
                        self.centers.clear()
                        self.refresh()
                    elif key == 'u' and self.centers:
                        self.centers.pop()
                        self.refresh()
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)


def stop_process(process):
    if process and process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def main():
    print(f'[RMUL 2026] {Path(__file__).resolve()}', flush=True)
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--auto', action='store_true', help='空场重规划测试')
    mode.add_argument('--match', action='store_true', help='RMUL 点云跨场与封路测试')
    mode.add_argument('--control', action='store_true', help='MPC 直线闭环测试')
    mode.add_argument('--rviz', action='store_true', help='启动比赛地图交互窗口')
    args = parser.parse_args()
    if not (args.auto or args.match or args.control) and not sys.stdin.isatty():
        parser.error('交互模式需要终端，批量测试请使用 --auto 或 --match')
    if args.control and not os.getenv('RMUL_CONTROL'):
        parser.error('请执行 bash nav.sh control')
    exe = Path(os.environ.get('RMUL_PLANNER',
                              PACKAGE.parents[1] / 'build/path_planning/path_planning_node'))
    if not exe.exists():
        parser.error(f'找不到规划程序 {exe}，请先编译 path_planning')
    command = [str(exe), '--ros-args', '--params-file', str(PARAMS),
               '-p', 'use_odom_tf:=false',
               '-p', f'enable_load_global_map_from_pcd:={str(not args.auto).lower()}']
    for name in TOPICS:
        command.extend(['-r', '/'+name+':='+PREFIX+name])
    # 参数文件按节点名匹配，保持原节点名和命名空间，仅重映射话题。
    # Linux 抽象套接字随进程退出自动释放。不同 ROS 域可独立运行测试。
    guard = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    domain = int(os.getenv('ROS_DOMAIN_ID') or '0')
    try:
        guard.bind(f'\0test_replan_{os.getuid()}_{domain}')
    except OSError as exc:
        if exc.errno != errno.EADDRINUSE:
            raise
        parser.error(f'ROS 域 {domain} 已有测试实例，请在原终端按 q 退出后再启动。')
    rclpy.init(args=[])
    sim = Simulator(args.auto)
    try:
        # 兼容启动防重检查加入前已运行的旧版实例。
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            if sim.count_publishers(PREFIX+'Odometry') > 1 or sim.count_publishers(PREFIX+'planned_path'):
                parser.error(f'ROS 域 {domain} 已有测试数据源，请使用现有 RViz2 窗口。')
            time.sleep(.05)
        with tempfile.NamedTemporaryFile(prefix='test_replan_', delete=False) as log:
            print('规划日志', log.name, flush=True)
            proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
            sim.process = proc
            try:
                def ready():
                    return all(p.get_subscription_count() for p in (sim.odom, sim.cloud, sim.goal)) and sim.count_publishers(PREFIX+'planned_trajectory')
                sim.spin(10, ready)
                if not ready():
                    raise RuntimeError('ROS 话题连接超时')
                if args.control:
                    sim.control(log)
                elif args.match:
                    sim.match()
                elif args.auto:
                    sim.automatic()
                else:
                    if args.rviz:
                        sim.viewer = subprocess.Popen(['rviz2', '-d', str(PACKAGE / 'config/test_replan.rviz')])
                    sim.manual()
            finally:
                stop_process(sim.viewer)
                stop_process(proc)
    finally:
        sim.destroy_node()
        rclpy.try_shutdown()
        guard.close()


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
