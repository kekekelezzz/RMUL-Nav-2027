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
v.dynamic=np.array([[1.9,7.16]])
check('OBSTACLE')
v.dynamic=np.empty((0,2))
v.static[72,19]=True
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
