"""Readiness shared by the forward5 display, console and real ARM decision."""
import math
import numpy as np
from aim_relay import TIMEOUT, body_speed

HOLD = 2.0
MAX_OFFSET = .07
MAX_YAW = .09
REASONS = {
    'WAIT SCAN': '等待有效点云并预热 0.6 秒',
    'WAIT PLANNER': '等待规划节点订阅目标',
    'WAIT CONTROL': '等待 MPC 发布者',
    'STOP / WAIT PATH': '没有可跟踪的轨迹，等待规划器',
    'WAIT NEW PATH': '新轨迹已到，等待匹配的 MPC 指令',
    'OFF PATH': '车心距最近轨迹点超过 32 cm',
    'ARRIVED': '已到达目标',
    'WALL': '车身扫过未知区域',
    'OBSTACLE': '障碍回波进入停车检查范围',
    'BOUNDS': '停车检查范围越界',
    'ZERO CMD': 'MPC 指令为零或限速后不足 1 mm/s',
    'CONTROL GAP': '控制循环中断，重新计时',
    'WAIT CLEARANCE': '没有可达的局部推进目标',
}


def age_ms(now, stamp):
    return f'{max(0,now-stamp)*1000:.0f}' if stamp else '--'


class StartGate:
    def __init__(self):
        self.since = None
        self.code = 'INIT'
        self.reason = '等待初始化'
        self.remaining = HOLD
        self.ready = False
        self.last_log = -math.inf
        self.last_code = None
        self.offset = self.angle = 0.

    def update(self, node, now, vel, home):
        self.offset = float(np.linalg.norm(node.pos-home))
        self.angle = abs(node.yaw)
        code = node.status
        if not node.sim and code == 'TRACK' and (
                self.offset > MAX_OFFSET or self.angle > MAX_YAW):
            code = 'CHECK START'
        if code == 'TRACK':
            if now-node.last_update > TIMEOUT:
                code = 'CONTROL GAP'
            elif not np.any(node.cmd) or (not node.sim and body_speed(vel,node.yaw)==(0,0)):
                code = 'ZERO CMD'
        if code != 'TRACK':
            self.since = None
        elif self.since is None:
            self.since = now
        elapsed = now-self.since if self.since is not None else 0.
        self.ready = elapsed >= HOLD
        self.remaining = math.ceil(max(0.,HOLD-elapsed)*10)/10
        self.code = ('READY' if self.ready else 'COUNTDOWN') if code=='TRACK' else code
        self.reason = self.explain(node, now)
        if self.code != self.last_code or now-self.last_log >= (.5 if self.code in ('COUNTDOWN','WAIT ORIGIN') else 2.):
            print('START',self.code,self.reason)
            self.last_code, self.last_log = self.code, now

    def explain(self, n, now):
        code = self.code
        if code=='READY':
            if n.sim: return '仅仿真，开始模拟运动'
            note='先侧移至粉色局部目标。' if getattr(n,'side_active',False) else ''
            if getattr(n,'exit_active',False): note='先沿短路径驶出起点膨胀区。'
            return note+('允许输入 ARM，尚未使能' if n.chassis else '观察模式，条件满足，不输出实车速度')
        if code=='COUNTDOWN':
            return f'连续稳定还需 {self.remaining:.1f} 秒'
        if code=='CHECK START':
            return (f'位置偏差 {100*self.offset:.2f}/{100*MAX_OFFSET:g} cm，'
                    f'航向偏差 {math.degrees(self.angle):.2f}/{math.degrees(MAX_YAW):.2f} 度')
        if code=='CONTROL GAP':
            return f'控制间隔 {1000*(now-n.last_update):.1f} ms 超过 {1000*TIMEOUT:g} ms，重新计时'
        if code=='WAIT ORIGIN':
            if not n.clean_t or now-n.clean_t>.35: return '等待雷达数据'
            return n.origin.message if now-n.last_raw_odom<.35 else '等待有效里程计'
        if code=='WAIT SENSOR':
            ages = [('点云',n.scan_t,.35),('定位',n.odom_t,.35),
                    ('滤波',n.clean_t,.35),('地图',n.map_t,.65)]
            return ' '.join(f'{name} {age_ms(now,t)}/{limit*1000:.0f} ms'
                            for name,t,limit in ages if not t or now-t>limit) or '等待传感器'
        if code=='WAIT MPC':
            return f'MPC 指令延时 {age_ms(now,n.cmd_t)}/180 ms'
        if code=='WAIT CLEARANCE' and getattr(n,'guard_result',None):
            guard = n.guard_result
            if guard.reason!='CLEAR':
                return {'HIT':'起点有障碍回波','UNKNOWN':'行进方向有未知格',
                        'BOUNDS':'起点检查范围越界'}[guard.reason]+f'，阻挡格 {len(guard.cells)}'
            if n.free is not None and n.waypoint is None:
                state=n.local.start_state(n.free,n.pos)
                if state=='FREE' and getattr(n,'start_anchor',None) is not None:
                    x,y=(n.pos*10).astype(int)
                    if n.local.relaxed[y,x] and not n.departed:
                        return '起点在膨胀区，尚未找到连通且可安全驶入的出口'
                return {'HIT':'起点被占用','UNKNOWN':'起点尚未观测','MARGIN':'起点在障碍余量内',
                        'PLANNER_BLOCKED':'规划器未放行起点','OUTSIDE':'起点越界'}.get(state,REASONS[code])
        return REASONS.get(code,code)
