"""Unmapped 2 m left tests. Only the simulated LiDAR knows the obstacle pose."""
import csv

import numpy as np
from forward_grid import unit

SCENES = ('cross', 'standing', 'pass', 'blocked', 'release')


def obstacle(scene, t):
    """Ground truth in the start frame (forward, left), in metres and seconds."""
    if scene == 'blocked':
        if not .8 <= t < 4.:
            return None
        return np.array([0., 1.15]), np.array([5., .06])
    if scene == 'release':
        if not .8 <= t < 4.:
            return None
        return np.array([0., 2.]), np.array([.30, .30])
    if scene == 'standing':
        x = 0.
    elif scene == 'cross':
        # Move onto the original line after departure. Stay there. Waiting
        # for simulated returns to disappear can never pass this scenario.
        x = max(0., 1.10-.80*max(0.,t-.15))
    elif scene == 'pass':
        x = min(1.65, -1.10+.80*max(0.,t-.15))
    else:
        raise ValueError('未知仿真场景')
    return np.array([x, 1.10]), np.array([.30, .30])


def scan(scene, pos, t, sight):
    """First return per beam. The area behind a hit receives no floor rays."""
    ranges = np.full(len(unit), float(sight))
    z = np.zeros(len(unit))
    box = obstacle(scene,t)
    if box is not None:
        center,half = box
        # The 720 bin-centred rays have no exactly zero direction component.
        a,b = (center-pos-half)/unit, (center-pos+half)/unit
        enter = np.minimum(a,b).max(axis=1)
        leave = np.maximum(a,b).min(axis=1)
        valid = (enter>0) & (enter<=leave) & (enter<=sight)
        ranges[valid] = enter[valid]
        z[valid] = .32
    return np.column_stack((unit*ranges[:,None],z))


def gap(scene, pos, t):
    """L-infinity distance from vehicle centre to the true box surface."""
    box = obstacle(scene,t)
    if box is None:
        return np.inf
    center,half = box
    return float(np.max(np.abs(pos-center)-half))


class LeftRun:
    """Check independent truth after each controller tick. Never choose a route."""
    def __init__(self, scene):
        self.scene=scene
        self.origins={}
        self.previous=np.zeros(2)
        self.path_m=self.side_m=self.peak=0.
        self.minimum=np.inf
        self.first_stop=self.resumed=None
        self.saw_hit=False
        self.rows=[]

    def record(self,n,home,t):
        pos=n.pos-home
        speed=float(np.linalg.norm(n.applied))
        distance=gap(self.scene,pos,t)
        self.path_m+=np.linalg.norm(pos-self.previous)
        self.previous=pos.copy()
        self.side_m=max(self.side_m,abs(pos[0]))
        self.minimum=min(self.minimum,distance)
        self.peak=max(self.peak,speed)
        box=obstacle(self.scene,t)
        if box is not None and len(n.dynamic):
            center,half=box
            self.saw_hit |= bool((np.abs(n.dynamic-home-center)<=half+.025).all(axis=1).any())
        if distance<=.299:
            raise RuntimeError('车身与仿真障碍物相交')
        if speed>n.speed_limit+1e-6 or (speed>0. and n.status!='TRACK'):
            raise RuntimeError('输出速度或状态异常')
        if self.scene in ('blocked','release'):
            if box is not None and self.first_stop is None and speed==0. and n.status=='STOP / WAIT PATH':
                self.first_stop=(t,n.plans)
                print(f'BLOCKED t={t:.3f}s speed=0 plan={n.plans}')
            if self.first_stop is not None and self.resumed is None and speed>0.:
                if box is not None or n.plans<=self.first_stop[1]:
                    raise RuntimeError('封路期间恢复运动或重用了旧轨迹')
                self.resumed=t
                print(f'RESUMED t={t:.3f}s stopped={t-self.first_stop[0]:.3f}s plan={n.plans}')
        if n.args.trace:
            gx,gy=np.floor((home+[0.,2.])*10).astype(int)
            self.rows.append((round(t,4),*pos.round(5),round(speed,5),n.status,n.plans,
                              int(box is not None),*(n.target-home).round(4),
                              round(distance,5) if box is not None else '',
                              int(n.local.unknown[gy,gx])))
        if not n.done:
            return
        error=float(np.linalg.norm(pos-[0.,2.]))
        print(f'LEFT RESULT scene={self.scene} time_s={t:.2f} error_m={error:.4f} '
              f'path_m={self.path_m:.3f} side_m={self.side_m:.3f} '
              f'center_m={self.minimum:.3f} peak_mps={self.peak:.3f} '
              f'plans={n.plans} final_mps={speed:.3f}')
        if error>=.045 or speed!=0 or self.minimum<.50 or not self.saw_hit:
            raise RuntimeError('未到达、未停稳、间距不足或未观测到障碍')
        if self.scene in ('cross','standing') and self.side_m<.80:
            raise RuntimeError('未绕过停在路线上的障碍')
        if self.scene=='cross' and n.plans<2:
            raise RuntimeError('未触发重规划')
        if self.scene in ('blocked','release') and self.resumed is None:
            raise RuntimeError('未验证停车和恢复')
        if n.args.trace:
            with open(n.args.trace,'x',encoding='utf-8',newline='') as f:
                writer=csv.writer(f,lineterminator='\n')
                writer.writerow(('time_s','forward_m','left_m','speed_mps','state','route',
                                 'obstacle','target_forward_m','target_left_m','center_m','goal_unknown'))
                writer.writerows(self.rows)
        print('PASS forward5 left',self.scene)
        n.finished_test=True
