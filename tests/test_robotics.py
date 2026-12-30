import math
import unittest
from ava_robotics.planner import plan_path
from ava_robotics.physics import Robot, PID, wrap, Controller
from ava_robotics.world import World, make_world
from ava_robotics.perception import Occupancy
from ava_robotics.simulation import Simulation

class PlannerTests(unittest.TestCase):
    def test_matching_cost(self):
        blocked={(2,0),(2,1),(2,2)}
        a=plan_path(6,6,(0,0),(5,0),blocked,"astar")
        d=plan_path(6,6,(0,0),(5,0),blocked,"dijkstra")
        self.assertEqual(a.cost,d.cost)
        self.assertEqual(a.cost,11)
        self.assertTrue(all(c not in blocked for c in a.path))
        self.assertTrue(all(abs(x-u)+abs(y-v)==1 for (x,y),(u,v) in zip(a.path,a.path[1:])))
    def test_no_path(self):
        self.assertFalse(plan_path(3,3,(0,0),(2,2),{(1,y) for y in range(3)}).found)

class PhysicsTests(unittest.TestCase):
    def test_straight(self):
        self.assertEqual(Robot(1,2).predict(1,1,2),(3,2,0))
    def test_turn(self):
        x,y,a=Robot(1,2).predict(-.2,.2,1)
        self.assertAlmostEqual(x,1); self.assertAlmostEqual(y,2); self.assertAlmostEqual(a,1)
    def test_arc(self):
        x,y,a=Robot(0,0).predict(0,0.4,math.pi/2)
        self.assertAlmostEqual(x,.2); self.assertAlmostEqual(y,.2); self.assertAlmostEqual(a,math.pi/2)
    def test_pid_limits_and_reset(self):
        p=PID()
        self.assertEqual(p.update(3,.05),3)
        p.reset(); self.assertEqual(p.update(0,.05),0)
        self.assertAlmostEqual(wrap(3*math.pi),-math.pi)
    def test_wheel_limits(self):
        r=Robot(0,0)
        self.assertTrue(all(abs(v)<=2.2 for v in Controller().command(r,(2,1),.05)))

class SensorTests(unittest.TestCase):
    def test_occlusion(self):
        w=World(8,8,{(3,2)},goal=(7,7))
        m=Occupancy(8,8); rays=m.scan(w,Robot(1.5,2.5),0,rays=4)
        self.assertEqual(rays[0].hit,"static")
        self.assertIn((3,2),m.static); self.assertIn((2,2),m.free)
        self.assertNotIn((4,2),m.free)
    def test_dynamic_observation_refresh(self):
        w=World(8,8,set(),(((3,2),(4,2)),),period=1,goal=(7,7))
        m=Occupancy(8,8); r=Robot(1.5,2.5)
        m.scan(w,r,0); self.assertIn((3,2),m.dynamic)
        m.scan(w,r,1); self.assertNotIn((3,2),m.dynamic); self.assertIn((4,2),m.dynamic)
    def test_collision_geometry(self):
        w=World(8,8,{(3,2)},goal=(7,7))
        self.assertTrue(w.overlaps(2.9,2.5,.22,0))
        self.assertFalse(w.overlaps(2.5,2.5,.22,0))
        self.assertTrue(w.overlaps(.1,.5,.22,0))
    def test_seed_world(self):
        self.assertEqual(make_world(42).static,make_world(42).static)
        self.assertNotEqual(make_world(42).static,make_world(43).static)

class IntegrationTests(unittest.TestCase):
    def test_open_mission(self):
        for a in ("astar","dijkstra"):
            r=Simulation(42,"open",a).run()
            self.assertEqual(r["outcome"],"success"); self.assertEqual(r["collision_events"],0)
    def test_dynamic_replan(self):
        r=Simulation(42,"dynamic","astar").run()
        self.assertEqual(r["outcome"],"success")
        self.assertGreater(r["dynamic_replans"],0)
    def test_blocked_timeout(self):
        s=Simulation(world=World(5,3,{(2,y) for y in range(3)},start=(0,1),goal=(4,1)))
        s.max_seconds=2
        self.assertEqual(s.run()["outcome"],"timeout")
    def test_reproducible_non_timing_metrics(self):
        rows=[Simulation(43,"static").run() for _ in range(2)]
        for r in rows: r.pop("planning_ms")
        self.assertEqual(rows[0],rows[1])

if __name__=="__main__": unittest.main()
