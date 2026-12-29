"""Live-scan navigation in the startup frame. Default goal is 2 m to the left."""
import argparse
import csv
from copy import deepcopy
import math
import os
import signal
import socket
import subprocess
import sys
from pathlib import Path
import numpy as np
import yaml
from forward_grid import (BINS, H, W, LIO_Z_OFFSET, LocalGrid, filter_dense,
                          next_target, scan_target, unit)
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from livox_ros_driver2.msg import CustomMsg, CustomPoint

from trial import Trial, HOME, GOAL, PARAM, BODY_SIDE_M, clock, norm
from trial import xyz
from aim_relay import AimRelay
from forward_origin import StartupOrigin
from forward_start import StartGate, MAX_OFFSET, MAX_YAW, HOLD, age_ms
from forward_guard import clearance, nearby_start, side_waypoint, split_posts, validate_posts
import left_scene

LIDAR_HEIGHT=.34
LOCAL_ODOM='/forward5/odometry'

class Forward(Trial):
    obstacle_diameter=.03

    def __init__(self,args):
        self.args=args
        self.speed_limit=.48 if args.sim and not args.slow else .12
        self.left_run=left_scene.LeftRun(args.scene) if args.sim and getattr(args,'scene',None) else None
        HOME[:]=[2.55,4.05]
        GOAL[:]=HOME+args.goal
        super().__init__('sim' if args.sim else 'forward5',height=args.height,
                         odom_frame='odom' if args.sim else 'forward5_odom')
        mode='SIM' if args.sim else 'DRIVE' if args.drive else 'OBSERVE'
        self.mode=f'{mode} ({args.goal[0]:g},{args.goal[1]:g})m'
        self.waypoint=None
        self.last_pick=0.
        self.last_clearance_log=-float('inf')
        self.stages=0
        self.start_gate=StartGate()
        self.sim_started=False
        self.guard_result=None
        self.guard_log_at=-float('inf')
        self.post_count=0
        self.local=LocalGrid()
        if not self.sim:
            self.origin=StartupOrigin()
            self.local_odom=self.create_publisher(Odometry,LOCAL_ODOM,5)
            self.last_raw_odom=0.
            lidar=yaml.safe_load(Path('mid360.yaml').read_text())['small_point_lio']['ros__parameters']
            self.dense_min_distance=float(lidar['min_distance'])
            self.extrinsic_t=np.asarray(lidar['extrinsic_T'],dtype=float)
            post_config=yaml.safe_load(Path('forward_posts.yaml').read_text(encoding='utf-8'))
            self.posts=validate_posts(post_config['posts'],BODY_SIDE_M)
            self.guard_grid=LocalGrid()
            print('实测支柱数量',len(self.posts),'，未配置的近距回波保留')
            self.odom_pose=None
        self.obstacle_pub=self.create_publisher(PointCloud2,'/forward5/obstacles',1)
        self.lateral=0.
        self.min_clearance=float('inf')
        self.last_pub=0.
        self.block_stop=False
        self.stop_time=None
        self.restart_time=None
        self.stop_plan=None
        self.peak_speed=0.
        self.wall_seen=False
        self.start_scan=0.
        self.route_time=0.
        self.retry_target=None
        self.retry_since=0.
        self.retry_scan=0.
        self.side_active=False
        self.exit_active=False
        self.start_anchor=None
        self.departed=False
        self.deferred_target=None
        self.side_retry_at=float('inf')
        self.refusal=None
        self.status='INIT'
        self.finished_test=False
        self.records=[]

    def publish_origin(self):
        # map -> forward5_odom -> odom -> base_link. Point-LIO owns the last edge.
        t=TransformStamped()
        t.header=Header(frame_id=self.odom_frame,stamp=self.stamp())
        t.child_frame_id='odom'
        t.transform.translation.x,t.transform.translation.y=self.origin.local_xy([0.,0.]).tolist()
        t.transform.rotation.z=math.sin(-self.origin.yaw/2)
        t.transform.rotation.w=math.cos(self.origin.yaw/2)
        self.static_transforms.append(t)
        self.tf.sendTransform(self.static_transforms)
        print('ORIGIN LOCKED xy(m)',self.origin.xy.round(4),
              'yaw(deg)',round(math.degrees(self.origin.yaw),2),self.origin.message)

    def localize(self,m):
        if m.header.frame_id!='odom' or not self.fresh('raw_pose',m): return
        now=clock()
        p,q=m.pose.pose.position,m.pose.pose.orientation
        v,w=m.twist.twist.linear,m.twist.twist.angular
        quat=np.array([q.x,q.y,q.z,q.w])
        if (not np.isfinite([p.x,p.y,p.z,*quat,v.x,v.y,v.z,w.x,w.y,w.z]).all()
                or abs(norm(quat)-1)>.01):
            self.origin.interrupt('里程计数据无效')
            return
        self.last_raw_odom=now
        if not self.origin.locked:
            if not self.clean_t or now-self.clean_t>.35:
                self.origin.interrupt('等待雷达数据')
                return
            x,y,z,s=quat/norm(quat)
            yaw=math.atan2(2*(s*z+x*y),1-2*(y*y+z*z))
            self.origin.observe(self.last_stamp['raw_pose']*1e-9,now,(p.x,p.y),yaw)
            if not self.origin.locked: return
            self.publish_origin()
        local=deepcopy(m)
        local.header.frame_id=self.odom_frame
        self.origin.transform(local.pose.pose,local.twist.twist)
        super().localize(local)
        self.local_odom.publish(local)

    def grid(self,m):
        if (m.info.width,m.info.height)!=(W,H): raise RuntimeError('unexpected grid')
        self.map_t=clock()
        self.free=np.array(m.data).reshape(H,W)==0
        if self.static is None: self.static=np.ones((H,W),bool)
        # The C++ dynamic layer receives a binary pre-inflated mask. Restore
        # RViz's grey margin layer without opening any cells for planning.
        m.data=m.data.__class__('b',self.local.display_grid(self.free).ravel().tolist())
        if not self.args.headless: self.draw_map(m)

    def registered(self,m):
        if m.header.frame_id!='odom' or not m.width or not self.fresh('cloud',m): return
        now=clock()
        if now-self.odom_t>.30 or now-self.last_pub<.06: return
        points=xyz(m)
        if not len(points): return
        if self.left_run:
            # Filter beams in sensor coordinates. Register each scan using
            # its own capture position, even when the callback is delayed.
            origin=self.left_run.origins.pop(self.last_stamp['cloud'],None)
            if origin is None: return
            points[:,:2]+=origin
        if not self.sim:
            if self.odom_pose is None or self.last_stamp['cloud']*1e-9<self.origin.stamp: return
            points[:,:2]=self.origin.local_xy(points[:,:2])
            p,q=self.odom_pose.position,self.odom_pose.orientation
            if not np.isfinite(p.z): return
            position=[p.x,p.y,p.z]
            quaternion=[q.x,q.y,q.z,q.w]
            # Never apply a body mask at a mismatched pose.
            synced=abs(self.last_stamp['pose']-self.last_stamp['cloud'])<=30_000_000
            raw,posts=split_posts(points,position,quaternion,self.posts if synced else ())
            self.post_count=len(posts)
            points=filter_dense(raw,position,quaternion,
                                self.extrinsic_t,self.dense_min_distance)
            points[:,2]+=self.height-LIO_Z_OFFSET
        points[:,:2]+=HOME
        if np.count_nonzero((points[:,2]>=-.08)&(points[:,2]<1.25))<30: return
        if self.sim:
            self.dynamic=self.local.update(points,self.pos,now)
        else:
            # One safety map for the planner and the guard. Never hide a
            # near hit from planning just because the dense display omits it.
            raw[:,:2]+=HOME
            raw[:,2]+=self.height-LIO_Z_OFFSET
            posts[:,:2]+=HOME
            self.visible_hits=self.local.update(points,self.pos,now,occluders=posts)
            self.dynamic=self.guard_grid.update(raw,self.pos,now,occluders=posts)
            self.local.include_guard(self.guard_grid)
        # Anchor the departure window once. It cannot travel with the robot
        # and shrink inflation around each new obstacle along the route.
        if self.start_anchor is None: self.start_anchor=self.pos.copy()
        if norm(self.pos-self.start_anchor)>.55: self.departed=True
        self.local.prepare_plan(None if self.departed else self.start_anchor,
                                GOAL,BODY_SIDE_M,self.yaw,self.pos)
        self.static=self.local.occupied
        if not self.start_scan: self.start_scan=now
        # Send a single complete mask. The planner must not inflate it again.
        y,x=np.nonzero(self.local.planning_blocked)
        # z is a class tag for this private 2-D mask only. Only real hits
        # seed a soft detour. The reusable base grid remains untouched.
        tag=np.where(self.local.occupied[y,x],.55,.35)
        data=np.column_stack([(x+.5)/10-HOME[0],(y+.5)/10-HOME[1],tag])
        header=Header(frame_id=self.odom_frame,stamp=m.header.stamp)
        self.obstacle_pub.publish(create_cloud_xyz32(header,data))
        self.scan_t=self.last_pub=now

    def check_live(self,vel):
        result=clearance(self.local,self.dynamic,self.pos,self.yaw,vel,BODY_SIDE_M,self.target)
        self.guard_result=result
        if result.reason=='CLEAR': return vel,'TRACK'
        return np.zeros(2),{'HIT':'OBSTACLE','UNKNOWN':'WALL','BOUNDS':'BOUNDS'}[result.reason]

    def log_guard(self,now,status):
        result=self.guard_result
        if result is None or result.reason=='CLEAR' or now-self.guard_log_at<1.: return
        self.guard_log_at=now
        print('GUARD',status,result.reason,'cells',len(result.cells),'post_points',self.post_count)
        if len(result.cells):
            delta=(result.cells+.5)/10-self.pos
            i=norm(delta,axis=1).argmin()
            c,s=math.cos(self.yaw),math.sin(self.yaw)
            relative=np.array([[c,s],[-s,c]])@delta[i]
            print('最近阻挡格 [列 行]',result.cells[i],'前/左(m)',relative.round(3),
                  '距车心(m)',round(float(norm(relative)),3))

    @property
    def target(self):
        return self.waypoint if self.waypoint is not None else GOAL

    def extra_markers(self,objects,mark):
        dot=mark(12,Marker.SPHERE,*self.target,.24,(1.,.1,.8,1.))
        dot.pose.position.z=.48
        if self.waypoint is None or norm(self.target-GOAL)<.01: dot.action=Marker.DELETE
        objects.append(dot)
        txt=mark(13,Marker.TEXT_VIEW_FACING,5.,8.32,.22,(1.,.63,.9,1.))
        stage='EXIT' if self.exit_active else 'SIDE STEP' if self.side_active else 'LOCAL'
        txt.text=f'{stage} {self.stages}    REMAIN {norm(self.pos-GOAL):.2f} m'
        objects.append(txt)
        if self.start_gate is not None:
            self.start_panel(objects,mark)
        result=self.guard_result
        outline=mark(14,Marker.LINE_LIST,0.,0.,.022,(1.,.55,.03,1.))
        cells=mark(15,Marker.CUBE_LIST,0.,0.,.095,(1.,.05,.85,.95))
        cells.scale.z=.035
        cells.pose.position.z=.32
        if result is not None:
            txt.text+=f'    GUARD {result.reason} {len(result.cells)}'
            corners=result.corners
            for center in (self.pos,result.end):
                for x,y in (center+corners)[[0,1,1,2,2,3,3,0]]:
                    outline.points.append(Point(x=float(x),y=float(y)))
            for x,y in result.cells:
                cells.points.append(Point(x=float((x+.5)/10),y=float((y+.5)/10)))
        if not outline.points: outline.action=Marker.DELETE
        if not cells.points: cells.action=Marker.DELETE
        objects.extend([outline,cells])

    def start_panel(self,objects,mark):
        gate=self.start_gate
        now=clock()
        green=(.33,1.,.66,1.)
        amber=(1.,.72,.25,1.)
        white=(.84,.91,1.,1.)
        blue=(.38,.78,1.,1.)
        running=self.armed or self.sim_started
        def blocked_hint(result):
            count=len(result.cells)
            return f'{result.reason}   {count} CELL' + ('S' if count!=1 else '')
        mode='SIM ONLY' if self.sim else 'DRIVE' if self.chassis else 'OBSERVE'
        if running:
            state=self.status
            hint=f'REMAIN  {norm(self.pos-GOAL):.2f} m' if self.sim else 'ARMED'
            if state=='STOP / WAIT PATH': hint='NO ROUTE   0 mm/s'
            elif state in ('WALL','OBSTACLE','BOUNDS') and self.guard_result is not None:
                hint=blocked_hint(self.guard_result)
            elif self.exit_active and state=='TRACK': hint='EXIT START'
            elif self.side_active and state=='TRACK': hint='SIDE STEP'
            color=green if state in ('TRACK','ARRIVED') else amber
        else:
            state=gate.code
            hint='NOT READY'
            color=amber
            if gate.ready:
                hint='ENTER ARM' if self.chassis else 'NO OUTPUT'
                color=green
            elif state=='COUNTDOWN':
                hint=f'{gate.remaining:.1f} s LEFT'
                color=blue
            elif state=='WAIT CLEARANCE':
                result=self.guard_result
                hint='NO LOCAL GOAL'
                if result is not None and result.reason!='CLEAR':
                    hint=blocked_hint(result)
                elif self.free is not None and self.waypoint is None:
                    cause=self.local.start_state(self.free,self.pos)
                    if cause!='FREE': hint='START '+cause.replace('PLANNER_BLOCKED','BLOCKED')
            elif state=='WAIT ORIGIN':
                if not self.clean_t or now-self.clean_t>.35: hint='NO LIDAR'
                elif now-self.last_raw_odom>=.35: hint='NO ODOM'
                elif self.origin.remaining>0:
                    hint=f'STILL  {math.ceil(self.origin.remaining*10)/10:.1f} s LEFT'
                elif len(self.origin.samples)<self.origin.MIN_FRAMES: hint='MORE SAMPLES'
                else: hint='POSE UNSTABLE'
            elif state=='CHECK START':
                hint='OFFSET HIGH' if gate.offset>MAX_OFFSET else 'YAW HIGH'
            elif state=='ZERO CMD':
                hint='CHECK MPC'
            elif state=='WAIT SENSOR':
                hint='STALE DATA'
            elif state=='STOP / WAIT PATH':
                hint='NO ROUTE'
            elif state=='CONTROL GAP':
                hint='OVER 140 ms'
            elif state in ('OBSTACLE','WALL','BOUNDS') and self.guard_result is not None:
                hint=blocked_hint(self.guard_result)
        x=12.65
        bg=mark(20,Marker.CUBE,x,4.,1.,(.05,.094,.14,.97))
        bg.scale.x,bg.scale.y,bg.scale.z=4.48,7.95,.02
        objects.append(bg)
        fraction=1.-gate.remaining/HOLD
        if running:
            fraction=1. if self.done else max(0.,1.-norm(self.pos-GOAL)/norm(GOAL-HOME))
        if state=='WAIT ORIGIN' and hint.startswith('STILL'):
            fraction=1.-self.origin.remaining/self.origin.WINDOW
        for i,width,tint in ((21,3.76,(.19,.26,.32,1.)),(22,3.76*fraction,color)):
            bar=mark(i,Marker.CUBE,x-1.88+width/2,5.55,.1,tint)
            bar.scale.x=max(width,.001)
            bar.pose.position.z=.22 if i==21 else .33
            if width<=0: bar.action=Marker.DELETE
            objects.append(bar)
        offset=f'{100*gate.offset:.1f} / {MAX_OFFSET*100:g} cm'
        yaw=f'{math.degrees(gate.angle):.1f} / {math.degrees(MAX_YAW):.2f} deg'
        if running:
            offset=f'{norm(self.pos-HOME):.2f} m'
            yaw=f'{math.degrees(self.yaw):.1f} deg'
        elif state in ('WAIT ORIGIN','INIT'):
            offset=yaw='--'
        def age(name,t,limit):
            return (f'{name}  {age_ms(now,t)} ms',white if t and now-t<=limit else amber)
        rows=[(7.48,.25,mode,blue),(6.82,.32,state,color),(6.15,.32,hint,color),
              (4.97,.24,('FROM START   ' if running else 'START OFFSET   ')+offset,amber if not running and gate.offset>MAX_OFFSET else white),
              (4.47,.24,'YAW   '+yaw,amber if not running and gate.angle>MAX_YAW else white),
              (3.92,.24,*age('SCAN',self.scan_t,.35)),
              (3.49,.24,*age('ODOM',self.last_raw_odom if state=='WAIT ORIGIN' else self.odom_t,.35)),
              (3.06,.24,*age('FILTER',self.clean_t,.35)),
              (2.63,.24,*age('MAP',self.map_t,.65)),
              (2.20,.24,*age('MPC',self.cmd_t,.18)),
              (1.49,.24,f'MPC IN   {norm(self.cmd)*1000:.0f} mm/s',white),
              (.76,.25,f'{"SIM" if self.sim else "NAV"} OUT   {norm(self.applied)*1000 if running else 0:.0f} mm/s',blue)]
        for i,(y,size,text,tint) in enumerate(rows,23):
            item=mark(i,Marker.TEXT_VIEW_FACING,x,y,size,tint)
            item.pose.position.z=.45
            item.text=text
            objects.append(item)

    def route(self,msg):
        if self.waypoint is None or not self.sent: return
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if stamp<getattr(self,'goal_stamp',0) or not self.fresh('route',msg): return
        if msg.points:
            end=msg.points[-1].transforms[0].translation
            if norm(self.target-[end.x,end.y])>.025: return
            self.retry_target=None
        super().route(msg)
        self.route_time=clock()

    def velocity(self,now):
        self.guard_result=None
        vel,status=self.plan_velocity(now)
        if self.guard_result is None and status in ('WAIT CLEARANCE','STOP / WAIT PATH','WAIT NEW PATH'):
            # No command to project. Diagnose the present footprint only.
            self.check_live(np.zeros(2))
        self.log_guard(now,status)
        if status in ('WALL','OBSTACLE'):
            if self.try_side_route(status,now):
                return np.zeros(2),'WAIT NEW PATH'
        else:
            self.refusal=None
        return vel,status

    def change_target(self,candidate,side=False,exit_start=False):
        self.waypoint=candidate
        self.side_active=side
        self.exit_active=exit_start
        self.retry_target=self.refusal=None
        self.sent=self.cmd_t=0.
        self.path=np.empty((0,2))
        self.route_id=None
        self.pending_cmd=None
        self.cmd[:]=0.
        if candidate is None: return
        self.stages+=1
        if exit_start:
            print('EXIT 起点在膨胀区，先驶向附近空闲格，实际起点不变。出口偏移(m)',
                  (candidate-self.pos).round(3))
        if side:
            print('直行时车身边缘受阻，尝试先侧移。局部目标相对当前地图坐标增量(m)',
                  (candidate-self.pos).round(3))
        print('SIDE' if side else 'LOCAL',self.stages,'relative',(self.target-HOME).round(2),
              'remaining',round(norm(self.pos-GOAL),2))

    def try_side_route(self,status,now):
        if self.exit_active: return False
        # Never act on a single noisy frame. Require the same refusal on a
        # fresh scan, a valid current footprint and a reachable original goal.
        if self.refusal is None or self.refusal[0]!=status:
            self.refusal=(status,now,self.scan_t)
            return False
        if now-self.refusal[1]<.35 or self.scan_t<=self.refusal[2]: return False
        self.refusal=None
        if self.side_active:
            self.change_target(None)
            return True
        remaining=norm(self.pos-GOAL)
        if remaining>self.side_retry_at or self.waypoint is None: return False
        reachable=next_target(self.free,self.local.planning_blocked,self.pos,self.target)
        if reachable is None or norm(reachable-self.target)>.01: return False
        candidate=side_waypoint(self.local,self.free,self.dynamic,self.pos,self.yaw,
                                self.target,self.guard_result,BODY_SIDE_M)
        if candidate is None: return False
        # One attempt per incident. Require forward progress before retrying
        # to prevent bouncing between the two sides of a blocked corridor.
        self.side_retry_at=remaining-.30
        self.change_target(candidate,side=True)
        return True

    def plan_velocity(self,now):
        zero=np.zeros(2)
        if not self.sim and not self.origin.locked:
            return zero,'WAIT ORIGIN'
        if self.start_scan and now-self.scan_t>.35: return zero,'WAIT SENSOR'
        if not self.start_scan or now-self.start_scan<.6: return zero,'WAIT SCAN'
        if self.chassis and not self.armed and (norm(self.pos-HOME)>MAX_OFFSET or abs(self.yaw)>MAX_YAW):
            return zero,'CHECK START'
        if self.done: return zero,'ARRIVED'
        if now-self.map_t>.65 or now-min(self.odom_t,self.clean_t)>.35:
            return zero,'WAIT SENSOR'
        if self.exit_active:
            check=self.check_live(zero)
            if self.guard_result.reason!='CLEAR': return check
            sx,sy=np.floor(self.pos*10).astype(int)
            if norm(self.pos-self.target)<(.045 if self.local.inflated[sy,sx] else .06):
                # An exit is never the destination, even if the new scan
                # has put this waypoint back inside a margin.
                self.departed=not self.local.inflated[sy,sx]
                self.change_target(None)
                self.last_pick=0.
            elif (self.sent and not len(self.path) and now-self.sent>.65):
                self.change_target(None)
                self.last_pick=0.
        if self.side_active and (norm(self.pos-self.target)<.06 or
                (self.sent and not len(self.path) and now-self.sent>.65)):
            self.change_target(None)
            self.last_pick=0.
        final=norm(self.target-GOAL)<.01
        near=not final and norm(self.pos-self.target)<.55
        pending=bool(self.sent) and not len(self.path) and now-self.sent>.45
        if self.free is None: return zero,'WAIT SCAN'
        if self.waypoint is None:
            # Keep real obstacles, body clearance and map boundaries hard.
            self.check_live(zero)
            if self.guard_result.reason!='CLEAR': return zero,'WAIT CLEARANCE'
            sx,sy=np.floor(self.pos*10).astype(int)
            if not self.departed and self.local.relaxed[sy,sx]:
                exit_point=nearby_start(self.local,self.free,self.dynamic,
                                        self.pos,self.yaw,GOAL,BODY_SIDE_M)
                if exit_point is None: return zero,'WAIT CLEARANCE'
                self.change_target(exit_point,exit_start=True)
                return super().velocity(now)
        # A slow car can lose sight of a previously reachable goal before
        # it clears a moving obstacle. A rejected trajectory then needs an
        # observed flank; never reuse velocity from the invalidated plan.
        hidden=final and pending and self.route_time>=self.sent
        if not (self.side_active or self.exit_active) and now-self.last_pick>=.22 and (self.waypoint is None or not final or hidden):
            self.last_pick=now
            candidate=scan_target(self.free,self.local,self.pos,GOAL,rejected=hidden)
            if self.should_switch(candidate,now,near,pending):
                # Finish this already valid cycle before issuing a voluntary
                # goal change. The next cycle requires the new trajectory ID.
                if ((self.sim_started or self.armed) and self.waypoint is not None
                        and len(self.path) and norm(self.pos-self.target)>.06):
                    current,state=super().velocity(now)
                    if state=='TRACK' and norm(current)>0:
                        self.deferred_target=candidate
                        return current,state
                self.change_target(candidate)
        if self.waypoint is None:
            if now-self.last_clearance_log>=2.:
                self.last_clearance_log=now
                state=self.local.start_state(self.free,self.pos)
                print('CLEARANCE start='+state,
                      'unknown',self.local.unknown.sum(),'hits',self.local.occupied.sum(),
                      'margin',(self.local.planning_blocked & ~self.local.occupied).sum(),
                      'relaxed',self.local.relaxed.sum(),
                      'allowed',(self.free & ~self.local.planning_blocked).sum())
            return zero,'WAIT CLEARANCE'
        if not self.exit_active and norm(self.target-GOAL)>.01 and norm(self.pos-self.target)<.06:
            return zero,'WAIT CLEARANCE'
        # A volatile goal or the first trajectory can be missed while the ROS
        # graph is forming. Resend only an unacknowledged goal. An empty path
        # is an explicit rejection: let the planner wait for a changed map.
        if self.sent and not len(self.path) and self.route_time<self.sent and now-self.sent>1.:
            print('目标超过 1 秒未收到规划响应，重发本次目标')
            self.sent=0.
        vel,status=super().velocity(now)
        # After a fresh route, the first MPC result is asynchronous. Hold zero
        # for one short handoff. A real timeout still disarms the vehicle.
        if status=='WAIT MPC' and now-self.route_time<.16:
            return zero,'WAIT NEW PATH'
        return vel,status

    def should_switch(self,candidate,now,near,pending):
        if candidate is None:
            self.retry_target=None
            return False
        if self.waypoint is None: return True
        to_final=norm(candidate-GOAL)<.01
        delta=norm(candidate-self.target)
        if delta<.01 or not (to_final or near or pending):
            self.retry_target=None
            return False
        if near and not pending and not to_final:
            return delta>.25
        # One frame at the edge of visibility must not invalidate an active route.
        if self.retry_target is None or norm(candidate-self.retry_target)>.01:
            self.retry_target=candidate.copy()
            self.retry_since=now
            self.retry_scan=self.scan_t
            return False
        return now-self.retry_since>=.22 and self.scan_t>self.retry_scan

    def scene_time(self,now):
        return (now-self.begin)*self.speed_limit/.48 if self.sim_started else 0.

    def synthetic(self):
        # Synthetic floor rays and dense moving returns pass through Point-LIO's filter.
        elapsed=self.scene_time(clock())
        origin=self.pos-HOME
        if self.left_run:
            # Other cars keep real-time speed even with the slow drive limit.
            t=clock()-self.begin if self.sim_started else 0.
            return self.send_scan(left_scene.scan(self.left_run.scene,origin,t,self.args.sight),origin)
        floor=np.column_stack([origin+unit*self.args.sight,np.zeros(BINS)])
        parts=[floor]
        if not self.args.clear and 1.<elapsed<5.8:
            y=.12+.14*(elapsed-1)
            parts.append(np.array([[2.55+dx,y+dy,.38] for dx in (-.04,0.,.04)
                                   for dy in np.arange(-.17,.18,.04)]))
        if not self.args.clear and 6.5<elapsed<11.:
            parts.append(np.array([[4.,y,.4] for y in np.arange(-4.,4.1,.05)]))
        pts=np.vstack(parts)
        pts=pts[norm(pts[:,:2]-origin,axis=1)<=self.args.sight+1e-6]
        self.send_scan(pts)

    def send_scan(self,pts,origin=None):
        m=CustomMsg()
        m.header=Header(frame_id='odom',stamp=self.stamp())
        if origin is not None:
            stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
            cache=self.left_run.origins
            cache[stamp]=origin
            if len(cache)>32: del cache[next(iter(cache))]
        m.timebase=self.get_clock().now().nanoseconds
        m.points=[CustomPoint(x=float(x),y=float(y),z=float(z),offset_time=i*4000)
                  for i,(x,y,z) in enumerate(pts)]
        m.point_num=self.raw=len(pts)
        self.laser.publish(m)

    def step(self):
        super().step()
        if self.deferred_target is not None:
            target,self.deferred_target=self.deferred_target,None
            self.change_target(target)
            self.request_goal(clock())
        if not self.sim: return
        if self.left_run:
            if self.sim_started and not self.finished_test:
                self.left_run.record(self,HOME,clock()-self.begin)
            return
        dx,dy=GOAL-HOME
        offset=abs((self.pos-HOME)@np.array([-dy,dx]))/norm(GOAL-HOME)
        self.lateral=max(self.lateral,offset)
        if len(self.dynamic):
            self.min_clearance=min(self.min_clearance,np.max(abs(self.dynamic-self.pos),axis=1).min())
        speed=norm(self.applied)
        self.peak_speed=max(self.peak_speed,speed)
        now=clock()
        phase=self.scene_time(now)
        if self.args.trace and self.sim_started and not self.finished_test:
            x,y=self.pos-HOME
            self.records.append((round(now-self.begin,4),round(x,5),round(y,5),
                                 round(speed,5),self.status,self.plans,
                                 int(not self.args.clear and 6.5<phase<11.)))
        if self.sim_started and not self.args.clear and 6.5<phase<11.:
            if len(self.dynamic) and np.any(abs(self.dynamic[:,0]-HOME[0]-4.)<.03):
                self.wall_seen=True
            if self.wall_seen and self.halts and not len(self.path) and speed==0 and not self.block_stop:
                self.block_stop=True
                self.stop_time=now
                self.stop_plan=self.plans
                print(f'BLOCKED t={now-self.begin:.3f}s speed=0 plan={self.plans}')
            if self.block_stop and speed>0:
                raise RuntimeError('封路期间恢复运动')
        if (self.block_stop and not self.recovered and phase>=11. and speed>0
                and self.status=='TRACK' and self.plans>self.stop_plan):
            self.recovered=True
            self.restart_time=now
            print(f'RESUMED t={now-self.begin:.3f}s stopped={now-self.stop_time:.3f}s plan={self.plans}')
        if self.done and not self.finished_test:
            self.finished_test=True
            error=norm(self.pos-GOAL)
            print('RESULT displacement',self.pos-HOME,'error',error,'lateral',self.lateral,
                  'min L-infinity distance',self.min_clearance,'halt',self.block_stop,'recovery',self.recovered)
            print(f'METRICS elapsed={now-self.begin:.3f}s peak={self.peak_speed:.3f}m/s plans={self.plans}')
            if self.peak_speed>self.speed_limit+1e-6: raise RuntimeError('speed limit')
            if error>=.045 or speed>0 or self.min_clearance<.5: raise RuntimeError('clearance/arrival')
            if self.args.clear and self.lateral>.08: raise RuntimeError('unexpected turn')
            if not self.args.clear and not (self.lateral>.65 and self.block_stop and self.recovered):
                raise RuntimeError('detour or stop/recovery missing')
            if self.args.trace:
                with open(self.args.trace,'x',encoding='utf-8',newline='') as f:
                    writer=csv.writer(f,lineterminator='\n')
                    writer.writerow(('time_s','forward_m','left_m','speed_mps','state','route','wall_active'))
                    writer.writerows(self.records)
            print('PASS forward5')

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--sim',action='store_true',help='隔离模拟，不连接雷达和底盘')
    parser.add_argument('--clear',action='store_true',help='空场模拟')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--slow',action='store_true',help='仅仿真，使用实机 0.12 m/s 限速')
    parser.add_argument('--trace',type=Path,help='仅仿真，成功后保存逐帧 CSV，不覆盖已有文件')
    parser.add_argument('--drive',action='store_true',help='经自瞄 /target_pos 转发给实车')
    parser.add_argument('--goal',nargs=2,type=float,metavar=('X','Y'),default=[0.,2.],help='启动时车前、左方向的相对目标（米），默认向左 2 米')
    parser.add_argument('--scene',choices=left_scene.SCENES,help='仅左移 2 米动态仿真，默认 cross')
    parser.add_argument('--height',type=float,help='可选覆盖雷达高度，实机默认 0.34 米')
    parser.add_argument('--observe',action='store_true',help='只观察，不转发速度')
    parser.add_argument('--sight',type=float,default=3.3,help='模拟扫描范围（米）')
    args=parser.parse_args()
    if args.trace and (not args.sim or args.trace.exists() or not args.trace.parent.is_dir()):
        parser.error('--trace 只用于仿真，请指定已有目录下的新文件名')
    if not 1.3<=args.sight<=8: parser.error('模拟视距范围 1.3 到 8 m')
    if sum((args.drive,args.sim,args.observe))>1: parser.error('实车、仿真、观察互斥')
    if args.drive and (not sys.stdin.isatty() or os.getenv('FIELD_FIXTURE')=='1'):
        parser.error('实车需要交互终端，禁止回放输出')
    if args.scene and (not args.sim or args.clear or args.goal!=[0.,2.]):
        parser.error('--scene 仅用于左移 2 米的动态仿真')
    if args.sim and not args.clear:
        if args.goal==[0.,2.]: args.scene=args.scene or 'cross'
        elif args.goal!=[5.,0.]: parser.error('动态仿真支持左移 0 2 或旧场景 5 0，自定义空场请加 --clear')
    x,y=args.goal
    if not (.8<=2.55+x<W/10-.8 and .8<=4.05+y<H/10-.8 and np.hypot(x,y)>=.1):
        parser.error('目标超出局部地图安全范围或过近')
    if args.height is None: args.height=LIO_Z_OFFSET if args.sim else LIDAR_HEIGHT
    if not .1<=args.height<=2: parser.error('height 单位为米，范围 0.1 到 2')
    if not args.sim and (args.clear or args.headless or args.slow): parser.error('仅模拟支持 --clear、--slow 和 --headless')
    if args.sim: os.environ['ROS_DOMAIN_ID']='98' if args.headless else '97'
    with socket.socket(socket.AF_UNIX) as lock:
        try: lock.bind('\0rmul_fixed_'+str(os.getuid())+'_'+os.environ['ROS_DOMAIN_ID'])
        except OSError: raise SystemExit('独立工程正在运行，请先退出旧窗口。')
        run(args)


def start_navigation(start,node):
    """Same planner, controller and topic remaps for live and bench tests."""
    common=['-p','use_odom_tf:=false','-p','odom_to_map_x:=2.55','-p','odom_to_map_y:=4.05']
    if not node.sim: common.extend(['-r','/Odometry:='+LOCAL_ODOM])
    topics=['goal_pose','planned_path','planned_trajectory','obstacle_grid_map','safe_corridors','grid_cells','trajectory_vel','replan_debug']
    start('ros2','run','path_planning','path_planning_node','--ros-args','--params-file',PARAM,*common,
          '-p','map_size_x:=100','-p','map_size_y:=80','-p','grid_radius:=0','-p','field_mode:=true',
          '-p','reference_speed:='+str(.5 if node.speed_limit>.12 else .12),
          '-p','enable_load_global_map_from_pcd:=false','-r','/cloud_registered:=/forward5/obstacles',
          *[v for t in topics for v in ['-r','/'+t+':=/trial/'+t]])
    # Keep the remap as a fail-safe if an older binary is present.
    start('ros2','run','go_go_go','go_go_go_node','--ros-args','--params-file','go_go_go/config/go_go_go.params.yaml',
          *common,'-p','max_lin_speed:='+(str(node.speed_limit)),
          '-r','/planned_trajectory:=/trial/planned_trajectory','-r','/planned_path:=/trial/planned_path','-r','/target_pos:=/trial/mpc')


def run(args):
    if args.drive:
        print('实车相对目标（前、左）',args.goal,'m，雷达高度',args.height,'m')
        if input('确认空场、朝向、断开发射机构、自瞄独占 USB、硬件急停和导航断流停车已核实，输入 CHECK 开始零速通信：')!='CHECK': return
    rclpy.init()
    for sig in (signal.SIGHUP,signal.SIGTERM): signal.signal(sig,lambda *_:sys.exit(1))
    node=Forward(args)
    jobs=[]
    log=open(Path.home()/('rmul-dynamic-'+os.environ['ROS_DOMAIN_ID']+'.log'),'w')
    def start(*cmd):
        jobs.append(subprocess.Popen(cmd,start_new_session=True,stdout=log,stderr=subprocess.STDOUT))
        return jobs[-1]
    try:
        if not args.sim: print('雷达高度',args.height,'m，导航稠密点云最小距离',node.dense_min_distance,'m，保持静止初始化。')
        print(node.mode,'起点 [0,0]，目标',args.goal,'不加载 PCD，不需选点。')
        if args.drive:
            node.chassis=AimRelay()
            print('看到 START READY 后输入 ARM 才允许运动，之后按回车退出。')
        start_navigation(start,node)
        start('ros2','run','small_point_lio','small_point_lio_node','--ros-args','--params-file','mid360.yaml',
              '-p','save_pcd:=false','-p','preview_only:='+str(args.sim).lower())
        if not args.sim: start('ros2','launch','livox_ros_driver2','msg_MID360_launch.py')
        viewer=None if args.headless else start('rviz2','-d',str(Path('forward5.rviz').resolve()))
        deadline=clock()+(125 if args.slow else 60)
        while rclpy.ok():
            if viewer and viewer.poll() is not None: break
            if any(j.poll() is not None for j in jobs): raise RuntimeError('子进程退出 '+log.name)
            rclpy.spin_once(node,timeout_sec=.05)
            if args.headless and node.done: break
            if args.sim and not node.done and clock()>deadline: raise RuntimeError((node.status,node.pos))
    finally:
        if node.chassis: node.chassis.close()
        for j in jobs:
            if j.poll() is None: os.killpg(j.pid,signal.SIGINT)
        for j in jobs:
            try: j.wait(4)
            except subprocess.TimeoutExpired: os.killpg(j.pid,signal.SIGKILL)
        log.close()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':
    try: main()
    except KeyboardInterrupt: pass
