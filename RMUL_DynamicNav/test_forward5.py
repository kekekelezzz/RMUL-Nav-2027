"""Offline grid regression, no USB or ROS publishers."""
import numpy as np
from forward_grid import LocalGrid, next_target, planning_mask, unit, filter_dense, stop_window_blocked

# Registered cloud, translated odometry and a 90-degree yaw about the IMU.
# lidar origin = (2,3,.2) + Rz(90) * (.25,0,0) + (0,0,.30).
center=np.array([2.,3.25,.5])
points=center+np.array([[.499,0,0],[.5,0,0],[.501,0,0],[0,.4,.31],[0,.4,0]])
kept=filter_dense(points,[2.,3.,.2],[0,0,1,1],[.25,0,0],.5)
assert np.array_equal(kept,points[[1,2,3]])
assert len(filter_dense(points[:1],[2.,3.,.2],[0,0,1,1],[.25,0,0],.5))==0
print('PASS dense cloud 3D cutoff at 0.50 m with translated and rotated lidar')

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
assert g.occupied[40,45] and not g.unknown[40,45]
assert g.planning_blocked[40,49] and not g.planning_blocked[40,50]
for t in (1.3,1.4,1.5):
    g.update(floor,origin,t)
    assert g.blocked[40,45]
g.update(floor,origin,1.8)
assert not g.blocked[40,45]
assert not g.occupied[40,45] and not g.planning_blocked[40,49]
g.update(floor[:4],origin,4.)
assert g.blocked[40,45]
assert g.unknown[40,45] and not g.occupied[40,45]
print('PASS unknown, scan confirmation, obstacle, hold, clearing, stale space')
free=np.ones_like(g.blocked)
goal=origin+[5.,0.]
assert next_target(free,~free,origin,goal).tolist()==goal.tolist()
assert next_target(free,free,origin,goal) is None
free[:,42]=False
mid=next_target(free,g.blocked*False,origin,goal)
assert mid[0]<4.2 and mid[0]>origin[0]
assert next_target(free,g.blocked*False,mid,goal) is None
print('PASS reachable endpoint, unknown region, disconnected goal and stalled frontier')

# Keep the map edge out of the cell counts.
empty=np.zeros_like(g.blocked)
one=empty.copy()
one[40,45]=True
blind=planning_mask(empty,one)
solid=planning_mask(one,empty)
assert blind[36:45,41:50].sum()==1 and blind[40,45]
assert solid[30:51,35:56].sum()==81 and solid[36:45,41:50].all()
assert not solid[40,50] and not blind[40,46]
assert blind[:4].all() and blind[:,:4].all()
print('PASS isolated interior cell: unknown 1, obstacle 81, edge margin retained')

# A single hit must block exactly the same centres for planning and stopping.
# Check every map edge too, including the first valid and last valid centres.
for y,x in np.ndindex(one.shape):
    assert stop_window_blocked(one,((x+.5)/10,(y+.5)/10)) == solid[y,x], (x,y)
assert not stop_window_blocked(one,(4.05,4.05))  # five cells from the hit
assert stop_window_blocked(one,(4.15,4.05))      # four cells from the hit
assert stop_window_blocked(one,(4.15,3.65))      # corner of the same window
assert stop_window_blocked(empty,(-.05,4.05))
print('PASS 9x9 planning and stopping windows agree on all 8000 centres')

# A blind stripe beside the start must not cut a visible path. Moving the
# same stripe across the path must still prevent a goal on the far side.
stripe=empty.copy()
stripe[37,:]=True
all_free=~empty
assert next_target(all_free,planning_mask(empty,stripe),origin,goal) is not None
assert next_target(all_free,planning_mask(stripe,empty),origin,goal) is None
wall=empty.copy()
wall[:,42]=True
mid=next_target(all_free,planning_mask(empty,wall),origin,goal)
assert mid is not None and mid[0]<4.2
assert next_target(all_free,planning_mask(empty,wall),mid,goal) is None
print('PASS no blind halo, obstacle margin retained, no crossing unknown stripe')

# Missing rays next to a real scan, using the actual grid update pipeline.
g=LocalGrid()
partial=floor[abs(unit[:,1])>.2]
for t in (1.,1.1):
    g.update(partial,origin,t)
assert g.unknown[40,45] and g.blocked[40,45]
assert np.array_equal(g.planning_blocked[4:-4,4:-4],g.unknown[4:-4,4:-4])
assert not g.blocked[40,25] and g.start_state(all_free,origin)=='FREE'
assert g.start_state(empty,origin)=='PLANNER_BLOCKED'
assert g.start_state(all_free,[4.55,4.05])=='UNKNOWN'
g.update(np.vstack([partial,[2.55,5.05,.32]]),origin,1.2)
assert g.start_state(all_free,[2.55,5.05])=='HIT'
assert g.start_state(all_free,[2.55,4.85])=='MARGIN'
view=g.display_grid(all_free)
assert view[50,25]==100 and view[40,45]==100 and view[48,25]==50
assert np.array_equal(view==0,~g.planning_blocked)
assert not (g.display_grid(empty)==0).any()
print('PASS scan shadows, raw guard mask, start diagnostics and RViz colours')
