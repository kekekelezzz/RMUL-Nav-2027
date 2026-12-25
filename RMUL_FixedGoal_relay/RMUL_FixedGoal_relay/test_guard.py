"""Exercise the same velocity guard without ROS services, USB or sensors."""
from types import SimpleNamespace
from trial import Trial,HOME,GOAL,np
v=SimpleNamespace(target=GOAL,pos=HOME.copy(),yaw=0.,done=False,sent=1,sim=False,
    cmd_t=2.,cmd=np.array([0.,-.1]),applied=np.zeros(2),period=.05,map_t=2.,scan_t=2.,clean_t=2.,odom_t=2.,static=np.zeros((86,126),bool),
    dynamic=np.empty((0,2)),path=np.array([HOME,HOME-[0,.18],GOAL]))
def check(expected):
    speed,state=Trial.velocity(v,2.05)
    assert state==expected,(state,expected)
    assert (np.linalg.norm(speed)>0)==(expected=='TRACK')
check('TRACK')
for name in ('cmd_t','map_t','scan_t','odom_t','clean_t'):
    setattr(v,name,1.)
    check('WAIT MPC' if name=='cmd_t' else 'WAIT SENSOR')
    setattr(v,name,2.)
# The last lookahead sample is 0.12 m ahead. A 598 mm square plus
# 0.07 m dynamic clearance reaches 0.489 m straight and ~0.613 m at 45 deg.
v.dynamic=np.array([HOME-[0.,.55]])
check('TRACK')
v.yaw=np.pi/4
check('OBSTACLE')
v.yaw=0.
v.dynamic=np.array([HOME-[0.,.48]])
check('OBSTACLE')
v.dynamic=np.empty((0,2))
v.static[72,19]=True
check('TRACK')
v.yaw=np.pi/4
check('WALL')
v.yaw=0.
v.static[73,19]=True
check('WALL')
v.path=np.empty((0,2))
check('STOP / WAIT PATH')
v.path=np.array([GOAL])
v.pos=GOAL.copy()
check('ARRIVED')
print('PASS input loss, object, wall, no path and arrival')
# Even a persistently fast upstream command must slow down before the goal.
for dt in (.03,.05,.08):
    v.sim=True
    v.period=dt
    v.done=False
    v.pos=GOAL-[0.,.28]
    v.path=np.vstack([v.pos,GOAL])
    v.applied=np.array([0.,.48])
    v.cmd=v.applied.copy()
    v.static[:]=False
    for i in range(120):
        speed,state=Trial.velocity(v,2.05)
        assert np.linalg.norm(speed-v.applied)<=.7*dt+1e-8
        v.applied=speed
        v.pos+=speed*dt
        if state=='ARRIVED': break
    assert v.done and np.linalg.norm(v.pos-GOAL)<.045 and not np.any(v.applied)
print('PASS braking with 30, 50, 80 ms updates')


# Exercise the exact arm gate used by both real entry points with a fake output.
import io
from unittest.mock import patch
out=[]
state='TRACK'
g=SimpleNamespace(prev=0.,sim=False,done=False,armed=False,ready_since=0.,
    pos=HOME.copy(),yaw=0.,last_status='',raw=0,kept=0,cross_track=[],peak_acc=0.,
    path=np.array([HOME]),applied=np.zeros(2),
    velocity=lambda now:(np.array([.03,0.]),state),
    chassis=SimpleNamespace(update=lambda v,yaw:out.append(tuple(v))))
def tick(t,key=''):
    with patch('trial.clock',return_value=t), patch('trial.sys.stdin',io.StringIO(key)), \
            patch('trial.select.select',return_value=([1] if key else [],[],[])):
        Trial.step(g)
tick(1.,'ARM\n')
assert not g.armed and out[-1]==(0,0)
for i in range(1,42): tick(1.+i*.05)
tick(3.10,'ARM\n')
assert g.armed and out[-1]==(.03,0)
for state in ['OBSTACLE','STOP / WAIT PATH','WAIT CLEARANCE']:
    tick(g.prev+.05)
    assert out[-1]==(0,0)
state='TRACK'
tick(g.prev+.05)
assert out[-1]==(.03,0)
for state,key in [('WAIT SENSOR',''),('WAIT MPC',''),('TRACK','\n')]:
    try: tick(g.prev+.05,key)
    except KeyboardInterrupt: pass
    else: raise AssertionError('missing guarded exit')
print('PASS arm delay, blocked zero, recovery, sensor/MPC loss and enter stop')
