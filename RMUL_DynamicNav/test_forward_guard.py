"""Offline regression for forward5 live grid and stopping decisions."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from forward_grid import LocalGrid, unit, theta, stop_window_blocked, next_target
from forward_guard import clearance, side_waypoint, split_posts, validate_posts

POS=np.array([2.55,4.05])
LEFT=np.array([0.,.12])
SIDE=.598


def scene(blind=0.,hits=(),shadow=None):
    grid=LocalGrid()
    rays=unit[np.abs(theta)>np.deg2rad(blind/2)]
    pts=np.column_stack((POS+3*rays,np.zeros(len(rays))))
    if len(hits): pts=np.vstack((pts,hits))
    for t in (1.,1.1,1.2):
        returns=grid.update(pts,POS,t,occluders=shadow)
    return grid,returns


class GuardTest(unittest.TestCase):
    def test_rejected_edge_can_change_viewpoint(self):
        g,h=scene()
        g.unknown[43,29]=True
        g.planning_blocked[43,29]=True
        guard=clearance(g,h,POS,0.,np.array([.12,0.]),SIDE)
        self.assertEqual(guard.reason,'UNKNOWN')
        before=g.planning_blocked.copy()
        waypoint=side_waypoint(g,~before,h,POS,0.,POS+[1.,0],guard,SIDE)
        np.testing.assert_allclose(waypoint,POS+[0.,-.40])
        np.testing.assert_array_equal(g.planning_blocked,before)
        self.assertTrue(g.unknown[43,29])
        self.assertIsNone(side_waypoint(g,~before,h,POS,0.,POS+[.25,0],guard,SIDE))

    def test_no_side_step_into_uncertainty_or_near_hits(self):
        g,h=scene()
        g.unknown[[43,35,45],[29,25,25]]=True
        guard=clearance(g,h,POS,0.,np.array([.12,0.]),SIDE)
        self.assertEqual(guard.reason,'UNKNOWN')
        self.assertIsNone(side_waypoint(g,~g.planning_blocked,h,POS,0.,POS+[1.,0],guard,SIDE))
        g,h=scene(hits=[[2.80,4.05,.34]])
        guard=clearance(g,h,POS,0.,LEFT,SIDE)
        self.assertIsNone(side_waypoint(g,~g.planning_blocked,h,POS,0.,POS+[1.,0],guard,SIDE))

    def test_clear(self):
        g,h=scene()
        self.assertEqual(clearance(g,h,POS,0.,LEFT,SIDE).reason,'CLEAR')
        self.assertTrue(np.allclose(next_target(~g.planning_blocked,g.planning_blocked,
                                               POS,POS+[0,2]),POS+[0,2]))

    def test_side_shadow_not_marked_free(self):
        g,h=scene(18)
        self.assertTrue(stop_window_blocked(g.blocked,POS))
        self.assertEqual(clearance(g,h,POS,0.,LEFT,SIDE).reason,'CLEAR')
        self.assertTrue(g.unknown[40,29] and g.planning_blocked[40,29])
        for yaw,vel in ((0.,[.12,0.]),(np.pi/4,LEFT)):
            r=clearance(g,h,POS,yaw,np.array(vel),SIDE)
            self.assertEqual(r.reason,'UNKNOWN')
            self.assertIn([29,40],r.cells.tolist())

    def test_under_body_and_cell_edge(self):
        g,h=scene(30)
        self.assertEqual(clearance(g,h,POS,0.,LEFT,SIDE).reason,'UNKNOWN')
        g,h=scene(18)
        # Cell centre clears the footprint, but its left edge overlaps.
        self.assertEqual(clearance(g,h,POS+[.02,0],0.,LEFT,SIDE).reason,'UNKNOWN')

    def test_near_hit_stops_and_blocks_planning(self):
        g,_=scene()
        guard,h=scene(hits=[[2.80,4.05,.34]])
        g.include_guard(guard)
        r=clearance(g,h,POS,0.,LEFT,SIDE)
        self.assertEqual(r.reason,'HIT')
        self.assertEqual(r.cells.tolist(),[[28,40]])
        self.assertTrue(g.planning_blocked[40,25])
        self.assertIsNone(next_target(~g.planning_blocked,g.planning_blocked,POS,POS+[0,2]))
        self.assertFalse(np.isfinite(g.hit).any())
        g.update(np.column_stack((POS+3*unit,np.zeros(len(unit)))),POS,2.)
        self.assertFalse(g.occupied.any())
        self.assertTrue(guard.occupied[40,28])

    def test_hit_window_prediction_and_body(self):
        g,h=scene()
        g.occupied[44,29]=True
        self.assertEqual(clearance(g,h,POS,0.,LEFT,SIDE).reason,'HIT')
        g.occupied[:]=False
        g.occupied[45,29]=True
        self.assertEqual(clearance(g,h,POS+[0,.04],0.,LEFT,SIDE).reason,'HIT')
        g.occupied[:]=False
        self.assertEqual(clearance(g,np.array([POS+[0,.48]]),POS,0.,LEFT,SIDE).reason,'HIT')
        self.assertEqual(clearance(g,h,np.array([.35,4.05]),0.,LEFT,SIDE).reason,'BOUNDS')

    def test_post_mask_is_opt_in_and_pose_relative(self):
        q=Rotation.from_euler('z',90,degrees=True).as_quat()
        raw=np.array([[1,2.2,.31],[1,2.23,.31],[1,2.2,.6]])
        config=validate_posts([[.2,0,.015,-.1,.1]],SIDE)
        points,shadow=split_posts(raw,[1,2,0],q,[])
        self.assertEqual((len(points),len(shadow)),(3,0))
        points,shadow=split_posts(raw,[1,2,0],q,config)
        np.testing.assert_allclose(points,raw[1:])
        np.testing.assert_allclose(shadow,raw[:1])
        for bad in ([[.15,0,.50,-.1,.1]],[[.29,0,.02,-.1,.1]],[[0,0,.01,1,0]]):
            with self.assertRaises(ValueError): validate_posts(bad,SIDE)

    def test_post_does_not_clear_shadow(self):
        rays=unit[np.abs(theta)<np.deg2rad(9)]
        shadow=np.column_stack((POS+.20*rays,np.full(len(rays),.34)))
        g,h=scene(shadow=shadow)
        self.assertTrue(g.unknown[40,29])
        self.assertFalse(g.occupied.any())
        self.assertEqual(clearance(g,h,POS,0.,np.array([.12,0]),SIDE).reason,'UNKNOWN')


if __name__=='__main__':
    unittest.main(verbosity=2)
