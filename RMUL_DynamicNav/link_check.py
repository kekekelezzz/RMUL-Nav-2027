"""Read-only inspection of the ROS handoff. No commands or USB access."""
import os
import time
import rclpy
from std_msgs.msg import Int16MultiArray
from aim_relay import TOPIC, TYPE, TIMEOUT


def evaluate(publishers,subscriptions,samples,now):
    receivers=[s for s in subscriptions if s.node_name=='nav_subscriber' and s.topic_type==TYPE]
    if len(receivers)!=1:
        return False,f'匹配的自瞄接收端有 {len(receivers)} 个，应为 1。检查程序、话题类型和 ROS 域。'
    if not publishers:
        return True,'自瞄接收端可见，当前无发布者。启动 drive 前或仅观察时符合预期。'
    if (len(publishers)!=1 or publishers[0].node_name!='fixed_goal_velocity_relay'
            or publishers[0].topic_type!=TYPE):
        return False,'存在重复或其他来源的发布者。先退出冲突程序。'
    if not samples or now-samples[-1][0]>TIMEOUT:
        return False,'转发节点可见，但最近 140 ms 没有收到速度。检查转发状态和网络。'
    if any(len(v)!=2 or v[0]**2+v[1]**2>120**2 for _,v in samples):
        return False,'速度帧长度或数值异常。'
    if samples[-1][1]==(0,0):
        return True,'最近一帧是零速。请看导航终端的 START、等待原因或到达状态。'
    return True,'最近一帧有速度。若轮子没动，请在台架上核对自瞄接收、串口和电控档位。'


def inspect(node,topic=TOPIC):
    frames=[]
    node.create_subscription(Int16MultiArray,topic,
        lambda m:frames.append((time.monotonic(),tuple(m.data))),10)
    end=time.monotonic()+3.
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.04)
    pubs=node.get_publishers_info_by_topic(topic)
    subs=[s for s in node.get_subscriptions_info_by_topic(topic)
          if s.node_name!=node.get_name()]
    print('发布节点', [p.node_name for p in pubs], '订阅节点', [s.node_name for s in subs])
    if frames:
        dt=frames[-1][0]-frames[0][0]
        hz=(len(frames)-1)/dt if dt>0 else 0.
        print(f'收到 {len(frames)} 帧，平均 {hz:.1f} Hz，最后速度 {frames[-1][1]} mm/s')
    ok,reason=evaluate(pubs,subs,frames,time.monotonic())
    print('LINK OK' if ok else 'LINK CHECK',reason)
    print('只读检查仅反映本机 ROS 图和收到的数据，无法确认串口、电控或车轮状态。')
    return ok


if __name__=='__main__':
    print('只读检查',TOPIC,'域',os.environ.get('ROS_DOMAIN_ID','0'),
          'LOCALHOST_ONLY',os.environ.get('ROS_LOCALHOST_ONLY','0'))
    rclpy.init(args=[])
    node=rclpy.create_node('dynamic_nav_link_check',enable_rosout=False,start_parameter_services=False)
    try:
        if not inspect(node): raise SystemExit(1)
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
