"""Scan classification and local goal selection, independent of ROS."""
import numpy as np
from numpy.linalg import norm
from scipy.ndimage import label, maximum_filter
from scipy.spatial.transform import Rotation

W,H=100,80
BINS=720
OBSTACLE_RADIUS=4  # Shared by obstacle inflation and both stopping windows (9 x 9).
START_SEARCH=5
BODY_MARGIN=.04
LIO_Z_OFFSET=.30  # Translation already applied by small_point_lio.cpp.
# Coordinates in the initial odometry frame. No absolute heading is required.
theta=(np.arange(BINS)+.5)*2*np.pi/BINS-np.pi
unit=np.column_stack([np.cos(theta),np.sin(theta)])
ranges=np.arange(1,142)*.065

def filter_dense(points, position, quaternion, extrinsic_t, min_distance):
    """Range in /cloud_registered before HOME and installation-height corrections."""
    # Point-LIO publishes R_imu * (R_ext * point + t_ext) + p_imu + z_offset.
    center=Rotation.from_quat(quaternion).apply(extrinsic_t)+position
    center[2]+=LIO_Z_OFFSET
    delta=points-center
    return points[np.einsum('ij,ij->i',delta,delta) >= min_distance**2]

def planning_mask(occupied):
    """Only returns and the map edge impose a margin on the global search."""
    return maximum_filter(occupied, size=2*OBSTACLE_RADIUS+1, mode='constant', cval=1)


def endpoint_mask(inflated, occupied, start, goal, side, yaw):
    """Make a per-scan planning copy. Never edit evidence or the normal margins."""
    r=OBSTACLE_RADIUS
    h,w=occupied.shape
    mask=inflated.copy()
    # Round outward against the nearest face of each occupied cell. Keep
    # at least the projected vehicle plus 4 cm, even inside an endpoint.
    half=(.5*side+BODY_MARGIN)*(abs(np.cos(yaw))+abs(np.sin(yaw)))
    keep=int(np.floor(10*half+.5+1e-9))
    if keep>=r: return mask
    core=None
    for point in (start,goal):
        if point is None: continue
        x,y=np.floor(np.asarray(point)*10).astype(int)
        if not (r<=x<w-r and r<=y<h-r) or occupied[y,x]: continue
        if not inflated[y,x]: continue
        if core is None:
            core=maximum_filter(occupied,size=2*keep+1,mode='constant',cval=1)
        if core[y,x]: continue
        # The real endpoint need not lie at the centre of its grid cell.
        rows,cols=np.nonzero(occupied[y-r:y+r+1,x-r:x+r+1])
        offsets=(np.column_stack((cols+x-r,rows+y-r))+.5)/10-point
        if (np.abs(offsets)<=half+.05+1e-9).all(axis=1).any(): continue
        area=np.s_[max(r,y-r):min(h-r,y+r+1), max(r,x-r):min(w-r,x+r+1)]
        mask[area]=core[area]
    return mask

def stop_window_blocked(blocked, pos):
    """Check the uninflated guard grid, including unknown cells and near hits."""
    x,y=np.floor(np.asarray(pos)*10).astype(int)
    h,w=blocked.shape
    r=OBSTACLE_RADIUS
    if not (r<=x<w-r and r<=y<h-r):
        return True
    return blocked[y-r:y+r+1,x-r:x+r+1].any()

class LocalGrid:
    def __init__(self):
        self.seen=np.full((H,W),-np.inf)
        self.hit=self.seen.copy()
        self.count=np.zeros((H,W),np.uint8)
        self.occupied=np.zeros((H,W),bool)
        self.unknown=np.ones((H,W),bool)
        self.inflated=planning_mask(self.occupied)
        self.planning_blocked=self.inflated.copy()
        self.relaxed=np.zeros_like(self.occupied)

    @property
    def blocked(self):
        """Unconfirmed or occupied cells, used for motion checks only."""
        return self.occupied | self.unknown

    def prepare_plan(self,start,goal,side,yaw,pos):
        self.planning_blocked=endpoint_mask(self.inflated,self.occupied,start,goal,side,yaw)
        # When a real hit cuts the direct route, do not detour through
        # arbitrary space beyond scan range. Keep a two-cell allowance for
        # holes between nearby beams. The drive guard checks the actual sweep.
        near,_=blocking_depth(self.occupied,pos,goal)
        if near is not None:
            supported=maximum_filter(~self.unknown,size=5,mode='constant')
            self.planning_blocked |= ~supported
        self.relaxed=self.inflated & ~self.planning_blocked

    def rebuild(self):
        # Evidence is retained for the driver even where A* may look for a path.
        self.inflated=planning_mask(self.occupied)
        self.planning_blocked=self.inflated.copy()
        self.relaxed.fill(False)

    def update(self,points,pos,now,occluders=None):
        delta=points[:,:2]-pos
        radius=norm(delta,axis=1)
        bins=(np.floor((np.arctan2(delta[:,1],delta[:,0])+np.pi)*BINS/(2*np.pi)).astype(int)%BINS)
        hit=(points[:,2]>.08)&(points[:,2]<1.25)
        floor=abs(points[:,2])<=.08
        end=np.zeros(BINS)
        nearest=np.full(BINS,np.inf)
        np.maximum.at(end,bins[hit|floor],radius[hit|floor])
        np.minimum.at(nearest,bins[hit],radius[hit])
        if occluders is not None and len(occluders):
            shadow=occluders[:,:2]-pos
            sectors=(np.floor((np.arctan2(shadow[:,1],shadow[:,0])+np.pi)*BINS/(2*np.pi)).astype(int)%BINS)
            np.minimum.at(nearest,sectors,norm(shadow,axis=1))
        # A beam may clear cells only up to the closest obstacle in its sector.
        ray,j=np.nonzero(ranges[None,:]<np.minimum(end,nearest)[:,None]-.035)
        x,y=np.floor((pos+unit[ray]*ranges[j,None])*10).astype(int).T
        valid=(x>0)&(x<W-1)&(y>0)&(y<H-1)
        xx,yy=x[valid],y[valid]
        self.count[now-self.seen>2.]=0
        self.seen[yy,xx]=now
        self.count[yy,xx]=np.minimum(self.count[yy,xx]+1,10)
        px,py=np.floor(points[hit,:2]*10).astype(int).T
        valid=(px>=0)&(px<W)&(py>=0)&(py<H)
        self.hit[py[valid],px[valid]]=now
        self.count[py[valid],px[valid]]=0
        # Losing sight of a real obstruction must not turn it into free space.
        # Retire a hit after its hold time and two observed clear scans.
        self.hit[(now-self.hit>=.48)&(self.count>=2)]=-np.inf
        self.occupied=np.isfinite(self.hit)
        self.unknown=((self.count<2)|(now-self.seen>2.)) & ~self.occupied
        self.rebuild()
        return points[hit,:2]

    def include_guard(self,guard):
        """Use unfiltered rays for visibility, and retain hits from either grid."""
        self.occupied |= guard.occupied
        # The dense view drops rays shorter than 0.50 m. Only the raw
        # scan can say which cells were observed up to the first near hit.
        self.unknown = guard.unknown & ~self.occupied
        self.rebuild()

    def display_grid(self, free):
        # A delayed planner frame can veto a cell, never open a new one.
        values=np.where(free & ~self.planning_blocked, 0, 100).astype(np.int8)
        values[(values==0)&self.unknown]=20
        values[self.planning_blocked & ~self.occupied]=50
        return values

    def start_state(self, free, pos):
        x,y=np.floor(np.asarray(pos)*10).astype(int)
        if not (0<=x<W and 0<=y<H): return 'OUTSIDE'
        if self.occupied[y,x]: return 'HIT'
        if self.planning_blocked[y,x]: return 'MARGIN'
        if not free[y,x]: return 'PLANNER_BLOCKED'
        return 'FREE'

def next_target(free,planning_blocked,pos,goal):
    # Require both the latest scan and the asynchronous planner to agree.
    allowed=free & ~planning_blocked
    x,y=np.floor(pos*10).astype(int)
    if not (0<=x<W and 0<=y<H and allowed[y,x]): return None
    regions,_=label(allowed)
    reached=regions==regions[y,x]
    gx,gy=np.floor(goal*10).astype(int)
    if reached[gy,gx]: return goal.copy()
    row,col=np.nonzero(reached)
    pts=(np.column_stack([col,row])+.5)/10
    dist=norm(pts-goal,axis=1)
    best=dist.argmin()
    if norm(pos-goal)-dist[best]<.30: return None
    return pts[best]


def blocking_depth(occupied,pos,goal):
    delta=goal-pos
    length=norm(delta)
    if length<.85: return None,None
    along=delta/length
    side=np.array([-along[1],along[0]])
    y,x=np.nonzero(occupied)
    hits=(np.column_stack([x,y])+.5)/10-pos
    depths=hits@along
    near=depths[(np.abs(hits@side)<.45) & (depths>.2) & (depths<length-.4)]
    return (near.min(),along) if len(near) else (None,None)


def scan_target(free, grid, pos, goal, rejected=False):
    """Choose a reachable goal, or observed space past a blocking return.

    A rejected final route must not be replaced with the nearest cell
    facing a wall. Wait for an observed flank or a fresh route to the
    destination. All candidates still pass A*, MINCO and the body guard.
    """
    if free is None:
        return None
    gx,gy=np.floor(goal*10).astype(int)
    sx,sy=np.floor(pos*10).astype(int)
    h,w=free.shape
    if not (0<=gx<w and 0<=gy<h and 0<=sx<w and 0<=sy<h):
        return None
    if grid.inflated[gy,gx] and not grid.relaxed[gy,gx]:
        return None
    def ordinary():
        return None if rejected else next_target(free,grid.planning_blocked,pos,goal)
    delta=goal-pos
    length=norm(delta)
    if not grid.unknown[gy,gx] or length<.85:
        return ordinary()
    near,along=blocking_depth(grid.occupied,pos,goal)
    if near is None:
        if not rejected:
            # A destination beyond the measured scan radius is different
            # from a narrow blind sector inside it. Advance to the observed
            # frontier when possible, and promote the final goal as we move.
            row,col=np.nonzero(~grid.unknown)
            observed=(np.column_stack((col,row))+.5)/10-pos
            if len(observed) and length>norm(observed,axis=1).max()+.08:
                frontier=next_target(free,grid.planning_blocked|grid.unknown,pos,goal)
                if frontier is not None: return frontier
        return ordinary()
    allowed=free & ~grid.planning_blocked
    if not allowed[sy,sx]:
        return None
    regions,_=label(allowed)
    # Require live observations for the waypoint footprint only. No extra
    # blind-zone inflation is added to the planner's traversability map.
    known=~maximum_filter(grid.unknown,size=2*OBSTACLE_RADIUS+1,mode='constant',cval=1)
    y,x=np.nonzero((regions==regions[sy,sx]) & known)
    pts=(np.column_stack([x,y])+.5)/10
    progress=(pts-pos)@along
    distance=norm(pts-goal,axis=1)
    viable=(progress>near+.1) & (progress<length) & (distance<length-.10)
    if not viable.any():
        return None
    pts=pts[viable]
    cost=distance[viable]+.25*norm(pts-pos,axis=1)
    return pts[cost.argmin()]
