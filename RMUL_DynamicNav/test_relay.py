"""ROS 2 loopback. Private topic + localhost only, no USB or real speed topic."""
import math
import os
import socket
import struct
import subprocess
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch
import rclpy
from std_msgs.msg import Int16MultiArray
from aim_relay import AimRelay, body_speed, check_subscriber, stream, COMMAND, ZERO, TYPE



def checks():
    for v in [(.10,0), (0,.12), (.06,-.07), (-.04,.06), ZERO]:
        for yaw in [0, .75, -math.pi/2, math.pi]:
            x,y=body_speed(v,yaw)
            assert math.hypot(x,y)<=120.001
    assert body_speed((.06,.08),0)==(60,-80)
    assert body_speed((.1,0.),math.pi/2)==(0,100)
    for v in [(.1,.1), (float('nan'),0), (0,float('inf'))]:
        try: body_speed(v,0)
        except ValueError: pass
        else: raise AssertionError('invalid speed accepted')

    ep=SimpleNamespace(node_name='nav_subscriber',topic_type=TYPE)
    node=SimpleNamespace(count_publishers=lambda _:1, get_subscriptions_info_by_topic=lambda _:[ep])
    pub=SimpleNamespace(get_subscription_count=lambda:1)
    assert check_subscriber(node,pub,'mock')
    ep.node_name='some_monitor'
    assert not check_subscriber(node,pub,'mock')
    node.count_publishers=lambda _:2
    try: check_subscriber(node,pub,'mock')
    except RuntimeError: pass
    else: raise AssertionError('publisher conflict')
    # Stale and malformed frames, or peer loss during a drive, must end in zero.
    for payload in [b'x',COMMAND.pack(time.monotonic()-1,50,0),COMMAND.pack(time.monotonic(),120,1),None]:
        a,b=socket.socketpair(type=socket.SOCK_SEQPACKET)
        with a,b:
            seen=[]
            a.send(payload or COMMAND.pack(time.monotonic(),50,0))
            try: stream(b,lambda:len(seen)<2,seen.append)
            except (RuntimeError, struct.error): pass
            else: raise AssertionError('missing stop')
            assert seen[-8:]==[ZERO]*8
            assert ((50,0) in seen)==(payload is None)
    print('PASS axes, limits, identity, conflict, invalid frames and receiver loss')


def mock_relay(topic):
    # Only a private topic on a separate local ROS domain is allowed.
    if not topic.startswith('/trial/mock_velocity_'):
        raise ValueError('private loopback topic required')
    worker="""import socket,sys
from aim_relay import run_ros
with socket.socket(fileno=int(sys.argv[1])) as sock:
    try: run_ros(sock,sys.argv[2])
    except RuntimeError as error:
        if '140 ms' not in str(error): raise
        sys.exit(14)
"""
    popen=subprocess.Popen
    def launch(cmd,**opts):
        assert opts['env']['ROS_DOMAIN_ID']=='95' and opts['env']['ROS_LOCALHOST_ONLY']=='1'
        return popen([sys.executable,'-u','-c',worker,cmd[-1],topic],**opts)

    with patch.dict(os.environ,ROS_DOMAIN_ID='94',AUTOAIM_DOMAIN_ID='95',AUTOAIM_LOCALHOST_ONLY='1'), \
            patch('aim_relay.TOPIC',topic), patch('subprocess.Popen',launch):
        return AimRelay()


def loopback():
    topic='/trial/mock_velocity_'+str(os.getpid())
    os.environ.update(ROS_DOMAIN_ID='95',ROS_LOCALHOST_ONLY='1')
    rclpy.init(args=[])
    node=rclpy.create_node('nav_subscriber')
    received=[]
    node.create_subscription(Int16MultiArray,topic,lambda m:received.append(tuple(m.data)),10)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.01)
    def expect_change(value):
        # Check a new DDS sample within the watchdog interval. A fixed
        # sleep can end before the callback even on a connected VM.
        first=len(received)
        end=time.monotonic()+.14
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.005)
            if len(received)>first and received[-1]==value: return
        raise AssertionError((value,received[first:]))
    try:
        for timeout in (False,True):
            received.clear()
            relay=mock_relay(topic)
            try:
                spin(.15)
                assert received and set(received)=={ZERO},received
                for _ in range(6):
                    relay.update((.06,.08),0.)
                    spin(.045)
                assert (60,-80) in received,received
                if timeout:
                    spin(.32)
                    assert received[-3:]==[ZERO]*3
                    assert relay.worker.wait(timeout=3)==14
                else:
                    relay.update(ZERO,0.)
                    expect_change(ZERO)
                    relay.update((.06,.08),0.)
                    expect_change((60,-80))
            finally:
                relay.close()
            spin(.2)
            assert received[-3:]==[ZERO]*3,received
            if not timeout: assert relay.worker.returncode==0
            print('PASS ROS subscriber', 'watchdog' if timeout else 'stop/resume/exit',len(received),'frames')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    checks()
    loopback()
