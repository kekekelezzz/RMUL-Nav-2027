"""Offline grid regression, no USB or ROS publishers."""
import numpy as np
from forward5 import LocalGrid,unit
g=LocalGrid()
origin=np.array([2.55,4.05])
floor=np.column_stack([origin+unit*8.,np.zeros(len(unit))])
assert g.blocked.all()
g.update(floor,origin,1.)
assert g.blocked[40,75]
g.update(floor,origin,1.1)
assert not g.blocked[40,75]
g.update(np.vstack([floor,[4.55,4.05,.32]]),origin,1.2)
assert g.blocked[40,45]
for t in (1.3,1.4,1.5):
    g.update(floor,origin,t)
    assert g.blocked[40,45]
g.update(floor,origin,1.8)
assert not g.blocked[40,45]
g.update(floor[:4],origin,4.)
assert g.blocked[40,45]
print('PASS unknown, scan confirmation, obstacle, hold, clearing, stale space')
from forward5 import next_target
free=np.ones_like(g.blocked)
goal=origin+[5.,0.]
assert next_target(free,~free,origin,goal).tolist()==goal.tolist()
assert next_target(free,free,origin,goal) is None
free[:,42]=False
mid=next_target(free,g.blocked*False,origin,goal)
assert mid[0]<4.2 and mid[0]>origin[0]
assert next_target(free,g.blocked*False,mid,goal) is None
print('PASS reachable endpoint, unknown region, disconnected goal and stalled frontier')
