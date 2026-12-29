"""Regressions for observed-space navigation. No ROS or hardware needed."""
import unittest

import numpy as np

from forward_grid import LocalGrid, planning_mask, scan_target, stop_window_blocked
from forward_guard import clearance
from left_scene import gap, scan


class LeftTests(unittest.TestCase):
    def setUp(self):
        self.grid=LocalGrid()
        self.pos=np.array([2.55,4.05])
        self.goal=self.pos+[0.,2.]

    def sense(self,scene,t,now,sight=3.3):
        points=scan(scene,np.zeros(2),t,sight)
        points[:,:2]+=self.pos
        self.grid.update(points,self.pos,now)

    def pick(self,rejected=False,free=None):
        if free is None:
            free=~self.grid.planning_blocked
        return scan_target(free,self.grid,self.pos,self.goal,rejected)

    def test_search_immediately_motion_after_confirmation(self):
        self.sense('blocked',0,0.)
        np.testing.assert_array_equal(self.pick(),self.goal)
        self.assertEqual(clearance(self.grid,[],self.pos,0.,np.array([0.,.12]),.598).reason,'UNKNOWN')
        self.sense('blocked',0,.1)
        np.testing.assert_array_equal(self.pick(),self.goal)
        self.assertEqual(clearance(self.grid,[],self.pos,0.,np.array([0.,.12]),.598).reason,'CLEAR')

    def test_blocking_return_hides_goal_then_opens_flank(self):
        self.sense('blocked',0,0.)
        self.sense('blocked',0,.1)
        self.sense('cross',2.,.2)
        self.assertFalse(self.grid.unknown[60,25])
        self.assertIsNone(self.pick(rejected=True))
        for i in range(3,24):
            self.sense('cross',2.,i*.1)
        self.assertTrue(self.grid.unknown[60,25])
        choice=self.pick(rejected=True)
        self.assertIsNotNone(choice)
        self.assertGreater(abs(choice[0]-self.pos[0]),.75)
        self.assertGreater(choice[1]-self.pos[1],.85)
        self.assertFalse(stop_window_blocked(self.grid.blocked,choice))
        # No crossing if the asynchronous planner still has a closed row.
        free=~self.grid.planning_blocked
        free[47]=False
        self.assertIsNone(self.pick(rejected=True,free=free))

    def test_no_creep_at_wall_or_occupied_destination(self):
        for scene in ('blocked','release'):
            with self.subTest(scene=scene):
                self.grid=LocalGrid()
                for i in range(5):
                    self.sense(scene,2.,i*.1)
                self.assertIsNone(self.pick())
                self.assertIsNone(self.pick(rejected=True))
                self.sense(scene,5.,.5)
                self.assertTrue(self.grid.occupied.any())
                for i in range(6,12):
                    self.sense(scene,5.,i*.1)
                np.testing.assert_array_equal(self.pick(),self.goal)

    def test_unseen_flanks_are_not_routes(self):
        for i in range(4):
            self.sense('standing',0.,i*.1)
        self.grid.unknown[:,:22]=True
        self.grid.unknown[:,29:]=True
        self.grid.planning_blocked=planning_mask(self.grid.occupied)
        self.assertIsNone(self.pick(rejected=True))

    def test_short_range_prefers_a_measured_frontier_without_closing_blind_cells(self):
        for i in range(3):
            self.sense('blocked',0.,i*.1,1.4)
        choice=self.pick()
        self.assertTrue(1.1<np.linalg.norm(choice-self.pos)<1.5)
        self.assertFalse(self.grid.planning_blocked[60,25])
        self.assertTrue(self.grid.unknown[60,25])
        self.assertIsNone(self.pick(rejected=True))

    def test_diagonal_braking_contacts_between_windows(self):
        self.grid.unknown[:]=False
        self.grid.occupied[26,30]=True
        result=clearance(self.grid,np.empty((0,2)),np.array([2.59,3.08]),0.,
                         np.array([.08,.08]),.598)
        self.assertEqual(result.reason,'HIT')
        self.assertIn([30,26],result.cells.tolist())

    def test_obstacle_stays_and_shadows_farther_returns(self):
        pts=scan('cross',np.zeros(2),45.,3.3)
        axis=(abs(pts[:,0])<.01)&(pts[:,1]>0)
        self.assertTrue(axis.any())
        np.testing.assert_allclose(pts[axis,1],.8)
        self.assertTrue((pts[axis,2]>.08).all())
        self.assertAlmostEqual(gap('cross',np.array([0.,.5]),45.),.30)


if __name__=='__main__':
    unittest.main()
