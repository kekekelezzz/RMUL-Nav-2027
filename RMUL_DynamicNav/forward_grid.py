"""Scan classification and local goal selection, independent of ROS."""
import numpy as np
from numpy.linalg import norm
from scipy.ndimage import label, maximum_filter
from scipy.spatial.transform import Rotation

W,H=100,80
BINS=720
OBSTACLE_RADIUS=4  # Shared by obstacle inflation and both stopping windows (9 x 9).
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

def planning_mask(occupied, unknown):
    # Preserve clearance at the map boundary. Unknown cells inside the
    # map block their own centres, but do not generate a margin.
    inflated=maximum_filter(occupied, size=2*OBSTACLE_RADIUS+1, mode='constant', cval=1)
    return inflated | unknown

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
        self.blocked=self.unknown.copy()
        self.planning_blocked=self.unknown.copy()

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
        self.occupied=now-self.hit<.48
        self.unknown=((self.count<2)|(now-self.seen>2.)) & ~self.occupied
        # Footprint and stopping checks still include every unknown cell.
        self.blocked=self.occupied | self.unknown
        self.planning_blocked=planning_mask(self.occupied, self.unknown)
        return points[hit,:2]

    def include_guard(self,guard):
        """Combine current masks, without feeding them back into scan history."""
        self.occupied |= guard.occupied
        self.unknown = (self.unknown | guard.unknown) & ~self.occupied
        self.blocked = self.occupied | self.unknown
        self.planning_blocked = planning_mask(self.occupied,self.unknown)

    def display_grid(self, free):
        # A delayed planner frame can veto a cell, never open a new one.
        values=np.where(free & ~self.planning_blocked, 0, 100).astype(np.int8)
        values[self.planning_blocked & ~self.blocked]=50
        return values

    def start_state(self, free, pos):
        x,y=np.floor(np.asarray(pos)*10).astype(int)
        if not (0<=x<W and 0<=y<H): return 'OUTSIDE'
        if self.occupied[y,x]: return 'HIT'
        if self.unknown[y,x]: return 'UNKNOWN'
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
