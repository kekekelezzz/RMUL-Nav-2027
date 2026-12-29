"""Forward5 live clearance checks. Coordinates in metres, cells as (x, y)."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.ndimage import label

from forward_grid import BODY_MARGIN, LIO_Z_OFFSET, OBSTACLE_RADIUS, START_SEARCH


def validate_posts(rows, side):
    """Measured vertical cylinders in the Point-LIO IMU frame. No guessed geometry."""
    if not isinstance(rows, list) or len(rows) > 3:
        raise ValueError('支柱配置应为 0 至 3 行实测数据')
    if not rows:
        return np.empty((0, 5))
    a = np.asarray(rows, dtype=float)
    if a.shape != (len(rows), 5) or not np.isfinite(a).all():
        raise ValueError('每行需要 x, y, radius, z_min, z_max，单位米')
    for x, y, r, lo, hi in a:
        if not (0 < r <= .04 and max(abs(x), abs(y))+r < side/2
                and -.34 <= lo < hi <= 1.25):
            raise ValueError('支柱应在车身内，半径不超过 4 cm，请检查尺寸和单位')
    return a


def split_posts(points, position, quaternion, posts):
    """Keep masked returns as ray limits. Never clear the area behind a post."""
    if not len(posts):
        return points, points[:0]
    offset = np.asarray(position) + [0., 0., LIO_Z_OFFSET]
    x, y, z = Rotation.from_quat(quaternion).inv().apply(points-offset).T
    inside = np.zeros(len(points), bool)
    for cx, cy, r, low, high in posts:
        inside |= ((x-cx)**2 + (y-cy)**2 <= r*r) & (z >= low) & (z <= high)
    return points[~inside], points[inside]


@dataclass
class Clearance:
    reason: str
    cells: np.ndarray
    end: np.ndarray
    corners: np.ndarray


def clearance(grid, hits, pos, yaw, vel, side, target=None):
    """Check all hits and the freshly entered part of the footprint for blind spots."""
    speed = np.linalg.norm(vel)
    brake = vel*(.25+speed/1.4)
    lookahead=.12
    if target is not None:
        gx,gy=np.floor(np.asarray(target)*10).astype(int)
        h,w=grid.occupied.shape
        if 0<=gx<w and 0<=gy<h and grid.relaxed[gy,gx]:
            # Do not project through a close stop. Never truncate braking.
            lookahead=min(lookahead,np.linalg.norm(target-pos))
    motion = vel/max(speed, 1e-9)*max(lookahead, np.linalg.norm(brake))
    end = pos+motion
    c, s = math.cos(yaw), math.sin(yaw)
    body = np.array([[c, s], [-s, c]])
    # Allow 4 cm around the physical footprint for unobserved space.
    half = side/2+BODY_MARGIN
    corners = half*np.array([[-1,-1], [1,-1], [1,1], [-1,1]]) @ body
    result = Clearance('CLEAR', np.empty((0,2), int), end, corners)
    height, width = grid.occupied.shape
    centers = np.floor(np.array([pos, pos+brake])*10).astype(int)
    r = OBSTACLE_RADIUS
    extent = np.abs(corners).max(axis=0)
    lower = np.minimum(pos, end)-extent
    upper = np.maximum(pos, end)+extent
    if (np.any(centers < r) or np.any(centers+r >= [width,height])
            or np.any(lower <= 0) or np.any(upper >= [width/10,height/10])):
        result.reason = 'BOUNDS'
        return result

    # Only the outer ring can be relaxed. The swept collision test below
    # always uses the original occupied cells and raw returns.
    occupied = set()
    for x, y in centers:
        if grid.relaxed[y,x]: continue
        rows, cols = np.nonzero(grid.occupied[y-r:y+r+1,x-r:x+r+1])
        occupied.update(zip(cols+x-r, rows+y-r))
    if np.all(centers[0] != centers[1]):
        # On a diagonal include every crossed centre cell, even a corner contact.
        x0,y0 = centers.min(axis=0)
        x1,y1 = centers.max(axis=0)
        normal = np.array([-brake[1], brake[0]])
        for col in range(x0,x1+1):
            for row in range(y0,y1+1):
                if grid.relaxed[row,col]: continue
                offset=np.array([(col+.5)/10,(row+.5)/10])-pos
                if abs(offset@normal)>.05*np.abs(normal).sum()+1e-10: continue
                yy,xx=np.nonzero(grid.occupied[row-r:row+r+1,col-r:col+r+1])
                occupied.update(zip(xx+col-r,yy+row-r))
    body_radius = side/2*(abs(c)+abs(s))
    for xy in (pos, pos+.5*motion, end):
        x0, y0 = np.floor((xy-body_radius)*10).astype(int)
        x1, y1 = np.floor((xy+body_radius)*10).astype(int)
        rows, cols = np.nonzero(grid.occupied[y0:y1+1,x0:x1+1])
        occupied.update(zip(cols+x0,rows+y0))
        if len(hits):
            close = hits[np.abs(hits-xy).max(axis=1)<body_radius+.07]
            occupied.update(map(tuple,np.floor(close*10).astype(int)))
    if occupied:
        result.reason = 'HIT'
        result.cells = np.array(sorted(occupied))
        return result

    # Separating axes of a square swept along a segment versus a 10 cm cell.
    # Use the whole cell, including its corners, not just its centre.
    x0,y0 = np.floor((lower-1e-9)*10).astype(int).clip(min=0)
    x1,y1 = np.floor((upper+1e-9)*10).astype(int)
    rows,cols = np.nonzero(grid.blocked[y0:y1+1,x0:x1+1])
    cells = np.column_stack((cols+x0, rows+y0))
    if len(cells):
        axes = np.vstack((np.eye(2),body,[-motion[1],motion[0]]))
        radius = (half*np.abs(axes@body.T).sum(axis=1) +
                  .05*np.abs(axes).sum(axis=1) + .5*np.abs(axes@motion))
        gap = np.abs(((cells+.5)/10 - (pos+end)/2) @ axes.T)
        cells=cells[(gap <= radius+1e-9).all(axis=1)]
        if len(cells):
            hit=grid.occupied[cells[:,1],cells[:,0]]
            if hit.any():
                result.reason='HIT'
                result.cells=cells[hit]
                return result
            # A missing ray under the stationary vehicle cannot, by itself,
            # invalidate the start. Check every advancing face, including
            # corner contacts, against cells extending past the current body.
            local=((cells+.5)/10-pos)@body.T
            direction=motion@body.T
            edge=local*np.sign(direction)+.05*(abs(c)+abs(s))
            entering=((edge>=half-1e-9)&(abs(direction)>1e-9)).any(axis=1)
            result.cells=cells[entering]
            if len(result.cells): result.reason='UNKNOWN'
    return result


def nearby_start(grid, free, hits, pos, yaw, goal, side):
    """Return an exit waypoint. Never move the odometry origin to a grid cell."""
    sx,sy=np.floor(pos*10).astype(int)
    gx,gy=np.floor(goal*10).astype(int)
    allowed=free & ~grid.planning_blocked
    h,w=allowed.shape
    if not all(0<=x<w and 0<=y<h and allowed[y,x] for x,y in ((sx,sy),(gx,gy))):
        return None
    if not grid.relaxed[sy,sx]: return None
    regions,_=label(allowed)
    if regions[sy,sx]!=regions[gy,gx]: return None
    rows,cols=np.nonzero((regions==regions[sy,sx]) & ~grid.inflated & ~grid.unknown)
    rings=np.maximum(abs(cols-sx),abs(rows-sy))
    local=(rings>0)&(rings<=START_SEARCH)
    points=(np.column_stack([cols[local],rows[local]])+.5)/10
    # Search the nearest ring first, favouring a short exit towards the goal.
    cost=np.linalg.norm(points-pos,axis=1)+np.linalg.norm(points-goal,axis=1)
    for k in np.lexsort((cost,rings[local])):
        point=points[k]
        distance=np.linalg.norm(point-pos)
        if distance<.075: continue
        direction=(point-pos)/distance
        steps=np.linspace(pos,point,int(np.ceil(distance/.04))+1)
        x,y=np.floor(steps*10).astype(int).T
        if not allowed[y,x].all(): continue
        if all(clearance(grid,hits,p,yaw,.12*direction,side).reason=='CLEAR' for p in steps):
            return point
    return None


def side_waypoint(grid, free, hits, pos, yaw, target, rejected, side):
    """Find a short fully observed lateral leg, never an actuator command.

    A centre-line path can graze a blind corner with the robot's footprint.
    Check the actual body along both possible translations and the start of
    the return leg. The normal planner and live guard must still accept it.
    """
    if (rejected is None or rejected.reason not in ('HIT','UNKNOWN')
            or not len(rejected.cells) or free is None):
        return None
    delta=target-pos
    distance=np.linalg.norm(delta)
    if distance<.65: return None
    if clearance(grid,hits,pos,yaw,np.zeros(2),side).reason!='CLEAR': return None
    lateral=np.array([-delta[1],delta[0]])/distance
    if ((rejected.cells+.5)/10-pos).mean(axis=0)@lateral>0: lateral=-lateral
    def segment(start,direction,length):
        # The guard sweeps at least 12 cm at this speed; successive sweeps
        # overlap. Also check the planner's immutable snapshot at each step.
        for d in np.linspace(0.,length,int(np.ceil(length/.05))+1):
            xy=start+d*direction
            col,row=np.floor(10*xy).astype(int)
            if not (0<=col<free.shape[1] and 0<=row<free.shape[0]
                    and free[row,col] and not grid.planning_blocked[row,col]):
                return False
            if clearance(grid,hits,xy,yaw,.12*direction,side).reason!='CLEAR':
                return False
        return True
    view=None
    for direction in (lateral,-lateral):
        turn=pos+.40*direction
        back=(target-turn)/np.linalg.norm(target-turn)
        if not segment(pos,direction,.40): continue
        if segment(turn,back,.18): return turn
        # A blind sector may be visible only from the new viewpoint.
        # Commit only the checked leg, then re-scan before turning.
        if rejected.reason=='UNKNOWN' and view is None: view=turn
    return view
