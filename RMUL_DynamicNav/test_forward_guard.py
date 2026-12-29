"""Offline regression for forward5 live grid and stopping decisions."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from forward_grid import LocalGrid, unit, theta, stop_window_blocked, next_target, scan_target
from forward_guard import clearance, nearby_start, side_waypoint, split_posts, validate_posts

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
    def test_endpoint_relief_is_local_and_reversible(self):
        g,h=scene()
        goal=POS+[0.,2.]
        g.occupied[[36,64],[25,25]]=True
        g.rebuild()
        original=g.inflated.copy()
        self.assertTrue(original[40,25] and original[60,25])
        g.prepare_plan(POS,goal,SIDE,0.,POS)
        self.assertTrue(g.relaxed[40,25] and g.relaxed[60,25])
        self.assertTrue(g.planning_blocked[39,25] and g.planning_blocked[61,25])
        self.assertTrue(g.planning_blocked[g.occupied].all())
        self.assertTrue(g.occupied[36,25] and g.occupied[64,25])
        self.assertTrue(g.planning_blocked[35,29])
        np.testing.assert_array_equal(g.inflated,original)
        np.testing.assert_array_equal(scan_target(~g.planning_blocked,g,POS,goal),goal)
        self.assertEqual(clearance(g,h,POS,0.,LEFT,SIDE).reason,'CLEAR')
        self.assertEqual(clearance(g,h,POS,0.,-LEFT,SIDE).reason,'HIT')
        self.assertEqual(clearance(g,h,goal-[0,.04],0.,LEFT,SIDE,goal).reason,'CLEAR')
        self.assertEqual(clearance(g,h,goal-[0,.04],0.,4*LEFT,SIDE,goal).reason,'HIT')
        g.prepare_plan(None,POS+[1.,0.],SIDE,0.,POS+[.8,0.])
        np.testing.assert_array_equal(g.planning_blocked,original)
        self.assertFalse(g.relaxed.any())

    def test_no_relief_on_real_hit_bad_angle_offcentre_or_map_boundary(self):
        g,h=scene()
        goal=POS+[0.,2.]
        g.occupied[[36,60],[25,25]]=True
        g.rebuild()
        for start,yaw in [(POS,np.pi/4),(POS-[0,.03],0.),(np.array([.35,4.05]),0.)]:
            g.prepare_plan(start,goal,SIDE,yaw,start)
            self.assertFalse(g.relaxed.any())
            self.assertIsNone(scan_target(~g.planning_blocked,g,start,goal))
        self.assertTrue(g.planning_blocked[40,3])
        self.assertTrue(g.occupied[60,25])

    def test_exit_uses_first_connected_ring_and_checks_the_connector(self):
        g,h=scene()
        goal=POS+[0.,2.]
        g.occupied[36,:]=True
        g.rebuild()
        g.prepare_plan(POS,goal,SIDE,0.,POS)
        free=~g.planning_blocked
        def choose():
            return nearby_start(g,free,h,POS,0.,goal,SIDE)
        np.testing.assert_allclose(choose(),POS+[0,.1])
        free[41,:]=False
        self.assertIsNone(choose())
        free[41,:]=True
        g.unknown[44,:]=True
        self.assertIsNone(choose())
        g.unknown[44,:]=False
        h=np.array([POS+[0,.43]])
        self.assertIsNone(choose())

    def test_lost_view_does_not_erase_a_return(self):
        g,h=scene(hits=[[2.55,4.65,.4]])
        away=unit[unit[:,1]<0]
        rays=np.column_stack([POS+away*3,np.zeros(len(away))])
        for t in (2.,4.): g.update(rays,POS,t)
        self.assertTrue(g.occupied[46,25])
        floor=np.column_stack([POS+unit*3,np.zeros(len(unit))])
        g.update(floor,POS,4.1)
        self.assertTrue(g.occupied[46,25])
        g.update(floor,POS,4.2)
        self.assertFalse(g.occupied[46,25])

    def test_raw_visibility_survives_dense_filter_but_stops_at_the_wall(self):
        dense=LocalGrid()
        raw=LocalGrid()
        pts=np.column_stack((POS+.4*unit,np.full(len(unit),.3)))
        for t in (1.,1.1):
            raw.update(pts,POS,t)
            dense.update(np.empty((0,3)),POS,t)
            dense.include_guard(raw)
        self.assertFalse(dense.unknown[40,27])
        self.assertTrue(dense.occupied[40,29])
        self.assertTrue(dense.unknown[40,31])
        self.assertFalse(np.isfinite(dense.hit).any())

    def test_three_blind_sectors_allow_search_but_do_not_certify_a_manoeuvre(self):
        for width in (18,30):
            blind=np.zeros(len(unit),bool)
            for center in (0,-120,120):
                blind |= abs((np.degrees(theta)-center+180)%360-180)<width/2
            rays=unit[~blind]
            pts=np.column_stack((POS+3*rays,np.zeros(len(rays))))
            g=LocalGrid()
            for t in (1.,1.1): h=g.update(pts,POS,t)
            goal=POS+[0.,2.]
            g.prepare_plan(POS,goal,SIDE,0.,POS)
            free=~g.planning_blocked
            np.testing.assert_array_equal(scan_target(free,g,POS,goal),goal)
            self.assertEqual(clearance(g,h,POS,0.,np.zeros(2),SIDE).reason,'CLEAR')
            rejection=clearance(g,h,POS,0.,LEFT,SIDE)
            self.assertEqual(rejection.reason,'UNKNOWN')
            view=side_waypoint(g,free,h,POS,0.,goal,rejection,SIDE)
            self.assertIsNotNone(view)
            self.assertEqual(clearance(g,h,POS,0.,(view-POS)*.3,SIDE).reason,'CLEAR')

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

    def test_side_shadow_searchable_but_not_observed(self):
        g,h=scene(18)
        self.assertTrue(stop_window_blocked(g.blocked,POS))
        self.assertEqual(clearance(g,h,POS,0.,LEFT,SIDE).reason,'CLEAR')
        self.assertTrue(g.unknown[40,29] and not g.planning_blocked[40,29])
        for yaw,vel in ((0.,[.12,0.]),(np.pi/4,LEFT)):
            r=clearance(g,h,POS,yaw,np.array(vel),SIDE)
            self.assertEqual(r.reason,'UNKNOWN')
            self.assertIn([29,40],r.cells.tolist())

    def test_under_body_and_cell_edge(self):
        g,h=scene(30)
        self.assertEqual(clearance(g,h,POS,0.,LEFT,SIDE).reason,'CLEAR')
        self.assertEqual(clearance(g,h,POS,0.,np.array([.12,0.]),SIDE).reason,'UNKNOWN')
        g,h=scene(18)
        # Cell centre clears the footprint, but its left edge overlaps.
        self.assertEqual(clearance(g,h,POS+[.02,0],0.,np.array([.12,0.]),SIDE).reason,'UNKNOWN')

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
