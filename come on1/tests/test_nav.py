"""只在隔离域模拟里程计、点云和底盘，运行编译出的规划器和 MPC。"""
import contextlib
import io
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import socket
import threading

import rclpy
from geometry_msgs.msg import TransformStamped, Pose
from nav_msgs.msg import Odometry
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header, Bool, Int16, Int16MultiArray
from tf2_ros import StaticTransformBroadcaster
from trajectory_msgs.msg import MultiDOFJointTrajectory
import aim_relay
from left2 import LeftTest, parse_command, relative_goal, ZERO


class MemoryRelay:
    def __init__(self):
        self.frames = []

    def update(self, x, y):
        self.frames.append((x, y))


def watchdog():
    frames, errors = [], []
    a, b = socket.socketpair(type=socket.SOCK_SEQPACKET)

    def work():
        try:
            aim_relay.stream(b, lambda: True, frames.append)
        except RuntimeError as e:
            errors.append(str(e))

    with a, b:
        a.settimeout(3.)
        worker = threading.Thread(target=work, daemon=True)
        worker.start()
        assert a.recv(32) == b'READY'
        a.send(aim_relay.COMMAND.pack(time.monotonic(), 0, -60))
        worker.join(2.)
        assert errors and '140' in errors[0] and (0, -60) in frames and frames[-8:] == [ZERO]*8
    print('PASS 转发器 140 ms 断流，退出 8 帧零速')


def relay_test():
    # 同一份转发代码，仅使用本机测试话题和模拟订阅者。
    topic = '/come_on1/mock_speed'
    receiver = rclpy.create_node('nav_subscriber')
    frames = []
    receiver.create_subscription(Int16MultiArray, topic, lambda m: frames.append(tuple(m.data)), 20)
    a, b = socket.socketpair(type=socket.SOCK_SEQPACKET)
    try:
        with a, b:
            code = ('import socket,sys,aim_relay; '
                    'aim_relay.run_ros(socket.socket(fileno=int(sys.argv[1])),sys.argv[2])')
            proc = subprocess.Popen([sys.executable, '-c', code, str(b.fileno()), topic], pass_fds=(b.fileno(),))
            try:
                b.close()
                a.settimeout(10.)
                assert a.recv(128) == b'READY'
                for _ in range(6):
                    a.send(aim_relay.COMMAND.pack(time.monotonic(), 0, -60))
                    rclpy.spin_once(receiver, timeout_sec=.03)
                    time.sleep(.02)
                a.close()
                deadline = time.monotonic()+1.
                while time.monotonic() < deadline:
                    rclpy.spin_once(receiver, timeout_sec=.03)
                assert proc.wait(timeout=2.) == 0 and (0, -60) in frames and frames[-1] == ZERO, frames
                print('PASS 模拟自瞄收到左移速度，断开后收到零速')
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=3)
    finally:
        receiver.destroy_node()


def check(nav, relay, children, moving):
    tf = StaticTransformBroadcaster(nav)
    tr = TransformStamped()
    tr.header.frame_id, tr.child_frame_id = 'map', 'odom'
    tr.transform.translation.x, tr.transform.translation.y = 3.5, 7.5
    tr.transform.rotation.w = 1.
    tr.header.stamp = nav.get_clock().now().to_msg()
    tf.sendTransform(tr)
    odom = nav.create_publisher(Odometry, '/Odometry', 1)
    cloud = nav.create_publisher(PointCloud2, '/cloud_registered', 1)
    match = nav.create_publisher(Int16, '/target_number', 1)
    halt = nav.create_publisher(Bool, '/come_on1/estop', 1)
    paths = []
    nav.create_subscription(MultiDOFJointTrajectory, '/planned_trajectory', paths.append, 10)
    pos = Odometry()
    pos.header.frame_id = 'odom'
    pos.pose.pose.orientation.w = 1.
    p = pos.pose.pose.position
    points = [(4., 4., .3)]
    trace = []
    states = []
    def tick(move=False):
        assert all(proc.poll() is None for proc in children), '规划或控制进程退出'
        vx, vy = relay.frames[-1] if relay.frames else ZERO
        if move:
            p.x += vx*.0001
            p.y -= vy*.0001
            trace.append((p.x, p.y))
            states.append((p.x, p.y, vx*.001, -vy*.001))
            pos.twist.twist.linear.x, pos.twist.twist.linear.y = vx*.001, -vy*.001
        stamp = nav.get_clock().now().to_msg()
        pos.header.stamp = stamp
        odom.publish(pos)
        match.publish(Int16(data=0))
        cloud.publish(create_cloud_xyz32(Header(frame_id='odom', stamp=stamp), points))
        end = time.monotonic()+.1
        while time.monotonic() < end:
            rclpy.spin_once(nav, timeout_sec=.005)

    def until(condition, count=40, move=False):
        for _ in range(count):
            tick(move)
            if condition():
                return
        raise AssertionError((len(paths), nav.valid, nav.done, relay.frames[-4:], p))

    if nav.direction in ('right', 'forward'):
        axis = 1 if nav.direction == 'right' else 0
        expected = (0., -nav.distance) if axis == 1 else (nav.distance, 0.)
        until(lambda: nav.valid and paths and relay.frames and relay.frames[-1][axis] > 0, 140)
        assert nav.target == expected
        until(lambda: nav.done, 150, True)
        error = math.dist((p.x, p.y), expected)
        assert error <= .15 and relay.frames[-1] == ZERO, (p, expected)
        print('PASS %s %.2f m 到达，终点误差 %.3f m' % (nav.direction, nav.distance, error))
        return

    until(lambda: nav.valid and paths and relay.frames[-1][1] < 0, 140)
    assert match.get_subscription_count() == 0 and not nav.count_publishers('/target_pos')
    assert nav.target == (0., 2.)
    first = next(frame for frame in relay.frames if frame != ZERO)
    assert math.hypot(*first) <= 80.001, first  # YH 0.8 m/s² × 0.1 s
    print('PASS 编号持续为 0，无比赛订阅，左移指令', relay.frames[-1])
    if moving:
        until(lambda: p.y >= .06, 25, True)
        old = len(paths)
        points.append((.02, 1.22, .3))
        until(lambda: len(paths) > old and paths[-1].points and nav.valid, 30, True)
        # 在本例中里程计新鲜、起点在走廊内，检查新轨迹承接最近的真实输入。
        first_point = paths[-1].points[0]
        start = first_point.transforms[0].translation
        vel = first_point.velocities[0].linear
        start_xy = (start.x-nav.params['odom_to_map_x'], start.y-nav.params['odom_to_map_y'])
        x, y, vx, vy = min(states[-3:], key=lambda s: math.dist(s[:2], start_xy))
        pos_err = math.dist((x, y), start_xy)
        vel_err = math.hypot(vx-vel.x, vy-vel.y)
        assert pos_err < 1e-5 and vel_err < 1e-5 and math.hypot(vx, vy) > .01, (pos_err, vel_err)
        peak = max(math.hypot(pt.velocities[0].linear.x, pt.velocities[0].linear.y)
                   for pt in paths[-1].points)
        assert peak <= aim_relay.speed_limit_mm()/1000. + 1e-6
        print('PASS 重规划首点位置误差 %.4f m，速度误差 %.4f m/s，轨迹速度峰值 %.3f m/s'
              % (pos_err, vel_err, peak))
        until(lambda: nav.done, 180, True)
        closest = min(math.dist(xy, (.02, 1.22)) for xy in trace)
        print('运动中遇障，最近中心距 %.3f m，终点 (%.3f, %.3f) m' % (closest, p.x, p.y))
        assert closest > .425 and math.hypot(p.x, p.y-2.) <= .15 and relay.frames[-1] == ZERO
        print('PASS 运动中改道到达')
        return
    old = len(paths)
    points.append((.02, 1.02, .3))
    until(lambda: len(paths)>old and paths[-1].points and nav.valid)
    route = [pt.transforms[0].translation for pt in paths[-1].points]
    offset = max(abs(t.x-3.5) for t in route)
    assert offset >= .4 and any(not m.points for m in paths[old:])
    assert not any(-.4 <= t.x-3.5 < .5 and .6 <= t.y-7.5 < 1.5 for t in route)
    print('PASS 途中插入障碍，轨迹横向偏移 %.3f m' % offset)
    points[:] = [(-3.45+.1*i, 1.02, .3) for i in range(280)]
    until(lambda: not nav.valid and relay.frames[-1] == ZERO)
    for _ in range(7):
        tick()
        assert relay.frames[-1] == ZERO
    points[:] = [(4., 4., .3)]
    until(lambda: nav.valid and relay.frames[-1][1] < 0)
    print('PASS 封路停车，移除后恢复')
    until(lambda: p.y > .15, 40, True)
    halt.publish(Bool(data=True))
    until(lambda: nav.done, 10)
    after = len(relay.frames)
    assert relay.frames[-1] == ZERO
    halt.publish(Bool(data=False))
    for _ in range(7):
        tick()
    assert len(relay.frames) == after and nav.done
    print('PASS 运动中独立急停，不自行恢复')


def main(prefix):
    assert os.environ.get('ROS_DOMAIN_ID') == '85' and os.environ.get('FIELD_FIXTURE') == '1'
    pose = Pose()
    pose.orientation.z = pose.orientation.w = math.sqrt(.5)
    pose.position.x, pose.position.y = 1., 3.
    for args, expected in [([], (-1., 3.)), (['左', '1.5'], (-.5, 3.)),
                           (['right', '1.25'], (2.25, 3.)), (['前', '3'], (1., 6.))]:
        for mode in ('observe', 'drive'):
            cmd, goal = parse_command([mode, *args])
            assert cmd == mode and math.dist(relative_goal(pose, *goal), expected) < 1e-6
    for args in (['右'], ['back', '2'], ['前', '0.15'], ['左', '-1'],
                 ['left', 'nan'], ['right', 'inf'], ['forward', '2', '3']):
        with contextlib.redirect_stderr(io.StringIO()):
            try:
                parse_command(['drive', *args])
            except SystemExit as exc:
                assert exc.code == 2
            else:
                raise AssertionError(args)
    print('PASS 自定义相对目标，含非零起点、90 度航向和无效指令拒绝')
    watchdog()
    rclpy.init(args=[])
    relay_test()
    children = []
    relay = MemoryRelay()
    nav = LeftTest(relay)
    try:
        for pkg in ['path_planning','go_go_go']:
            root = prefix/pkg
            with (prefix.parent/(pkg+'.log')).open('w') as log:
                children.append(subprocess.Popen([
                    str(root/'lib'/pkg/(pkg+'_node')), '--ros-args', '--params-file',
                    str(root/'share'/pkg/'config'/(pkg+'.params.yaml'))],
                    stdout=log, stderr=subprocess.STDOUT))
        check(nav, relay, children, False)
        nav.destroy_node()
        relay = MemoryRelay()
        nav = LeftTest(relay)
        check(nav, relay, children, True)
        for args in (['右', '1.5'], ['forward', '2.5']):
            nav.destroy_node()
            relay = MemoryRelay()
            nav = LeftTest(relay, parse_command(['observe', *args])[1])
            check(nav, relay, children, False)
    finally:
        for proc in children:
            proc.terminate()
        for proc in children:
            proc.wait(timeout=4)
        nav.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main(Path(sys.argv[1]))
