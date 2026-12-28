"""Only the guarded chassis command crosses into the teammate's ROS domain."""
import math
import os
import signal
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

TOPIC = '/target_pos'
TYPE = 'std_msgs/msg/Int16MultiArray'
ZERO = (0, 0)
COMMAND = struct.Struct('!dhh')
PERIOD = .025
TIMEOUT = .14


def body_speed(v, yaw):
    """Map m/s -> original chassis axes, signed integer mm/s."""
    x, y = v
    if not all(map(math.isfinite, (x, y, yaw))) or math.hypot(x, y) > .120001:
        raise ValueError('速度越界')
    c, s = math.cos(yaw), math.sin(yaw)
    return int(1000*(c*x+s*y)), int(1000*(s*x-c*y))


def relay_env():
    env = os.environ.copy()
    domain = int(env.get('AUTOAIM_DOMAIN_ID', '0'))
    local = env.get('AUTOAIM_LOCALHOST_ONLY', '0')
    if not 0 <= domain <= 232 or local not in ('0', '1'):
        raise ValueError('请核对自瞄 ROS 域和 LOCALHOST_ONLY')
    if env.get('FIELD_FIXTURE') == '1' or env.get('ROS_DOMAIN_ID') != '94':
        raise RuntimeError('仅允许从实车测试域 94 启动转发')
    env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY=local)
    return env


class AimRelay:
    def __init__(self):
        env = relay_env()
        print('自瞄接口', TOPIC, 'ROS_DOMAIN_ID', env['ROS_DOMAIN_ID'],
              'ROS_LOCALHOST_ONLY', env['ROS_LOCALHOST_ONLY'], '等待 nav_subscriber')
        self.sock, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
        with child:
            self.worker = subprocess.Popen(
                [sys.executable, '-u', str(Path(__file__).resolve()), str(child.fileno())],
                pass_fds=(child.fileno(),), env=env, start_new_session=True)
        try:
            self.sock.settimeout(12.)
            if self.sock.recv(128) != b'READY':
                raise RuntimeError('转发未就绪，请检查自瞄程序、ROS 域和重复发布者')
            self.sock.setblocking(False)
        except BaseException:
            self.close()
            raise

    def update(self, v, yaw):
        if self.worker.poll() is not None:
            raise RuntimeError('自瞄转发已退出，请检查急停和通信')
        msg = COMMAND.pack(time.monotonic(), *body_speed(v, yaw))
        if self.sock.send(msg) != len(msg):
            raise IOError('转发短写')

    def close(self):
        self.sock.close()  # EOF also stops the worker if the parent dies.
        try:
            self.worker.wait(timeout=2.)
        except subprocess.TimeoutExpired:
            print('转发进程未正常退出，请立即检查硬件急停', file=sys.stderr)
            self.worker.terminate()


def check_subscriber(node, pub, topic):
    publishers = node.count_publishers(topic)
    if publishers > 1:
        raise RuntimeError(f'{topic} 发布者数量异常，禁止与其他导航同时发送')
    peers = [e for e in node.get_subscriptions_info_by_topic(topic)
             if e.node_name == 'nav_subscriber' and e.topic_type == TYPE]
    if len(peers) > 1:
        raise RuntimeError('检测到多个自瞄接收端')
    return bool(publishers == 1 and peers and pub.get_subscription_count())


def stream(sock, connected, publish):
    deadline = time.monotonic() + 8.
    while not connected():
        if time.monotonic() >= deadline:
            raise RuntimeError('找不到自瞄 nav_subscriber，检查话题、域和网络设置')
        time.sleep(.1)
    sock.setblocking(False)
    last, speed = 0., ZERO
    try:
        publish(ZERO)
        sock.send(b'READY')
        while True:
            if not connected():
                raise RuntimeError('自瞄接收端断开')
            previous = speed
            while True:
                try:
                    msg = sock.recv(COMMAND.size + 1)
                except BlockingIOError:
                    break
                if not msg:
                    return
                stamp, x, y = COMMAND.unpack(msg)
                if not last < stamp <= time.monotonic() or math.hypot(x, y) > 120.001:
                    raise RuntimeError('转发帧错误')
                last, speed = stamp, (x, y)
            if speed != ZERO and time.monotonic()-last >= TIMEOUT:
                raise RuntimeError('导航速度超过 140 ms 未更新，停止转发')
            publish(speed)
            if (previous == ZERO) != (speed == ZERO):
                print('自瞄转发 mm/s', speed)
            if speed != ZERO:
                time.sleep(max(0., min(PERIOD, last + TIMEOUT - time.monotonic())))
            else:
                time.sleep(PERIOD)
    finally:
        for _ in range(8):
            publish(ZERO)
            time.sleep(PERIOD)


def run_ros(sock, topic=TOPIC):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Int16MultiArray
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('fixed_goal_velocity_relay')
    try:
        if node.count_publishers(topic):
            raise RuntimeError(f'{topic} 已有发布者')
        pub = node.create_publisher(Int16MultiArray, topic, 1)

        def publish(speed):
            pub.publish(Int16MultiArray(data=list(speed)))

        stream(sock, lambda: check_subscriber(node, pub, topic), publish)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    def stop(*_):
        raise SystemExit(1)
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, stop)
    with socket.socket(fileno=int(sys.argv[1])) as link:
        run_ros(link)
