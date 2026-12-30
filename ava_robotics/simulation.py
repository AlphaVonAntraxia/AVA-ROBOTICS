"""Sense → plan → control → move, using a fixed simulation timestep."""
from math import hypot
from .world import cell, center, make_world
from .planner import plan_path
from .physics import Robot, Controller
from .perception import Occupancy

class Simulation:
    dt = 0.05
    scan_every = 4
    max_seconds = 100.0

    def __init__(self, seed=42, scenario="dynamic", algorithm="astar", world=None):
        self.world = world or make_world(seed, scenario)
        self.seed, self.scenario, self.algorithm = seed, scenario, algorithm
        self.robot = Robot(*center(self.world.start))
        self.controller = Controller()
        self.map = Occupancy(self.world.width, self.world.height)
        self.path, self.rays = [], []
        self.trajectory = [(self.robot.x,self.robot.y)]
        self.tick = 0
        self.dynamic_replans = 0
        self.segment_origin = (self.robot.x,self.robot.y)
        self.plans = self.expanded = self.collisions = self.path_cost = 0
        self.planning_ms = self.distance = self.tracking_error_sum = 0.0
        self.tracking_samples = 0
        self.state = "running"
        self.last_plan = -100
        self.initial_cost = None

    @property
    def time(self):
        return self.tick*self.dt

    def replan(self):
        start = cell(self.robot.x,self.robot.y)
        blocked = self.map.blocked - {start}
        self.segment_origin = (self.robot.x,self.robot.y)
        self.plans += 1
        self.last_plan = self.tick
        self.controller.pid.reset()
        if self.world.goal in blocked:
            self.path = []
            return
        result = plan_path(self.world.width,self.world.height,start,self.world.goal,blocked,self.algorithm)
        self.expanded += len(result.explored)
        self.planning_ms += result.elapsed_ms
        if self.plans == 1:
            self.initial_cost = result.cost
        # Recentre in the current cell after replanning to prevent corner cutting.
        self.path = result.path.copy()
        if self.path and hypot(self.robot.x-center(start)[0], self.robot.y-center(start)[1]) < 0.075:
            self.path.pop(0)
        if result.cost is not None:
            self.path_cost = result.cost

    def step(self):
        if self.state != "running":
            return
        r, w = self.robot, self.world
        if w.overlaps(r.x,r.y,r.radius,self.time):
            self.collisions += 1
            self.state = "collision"
            return
        if self.tick % self.scan_every == 0:
            self.rays = self.map.scan(w,r,self.time)
            if any(c in self.map.blocked for c in self.path) or (not self.path and self.tick-self.last_plan >= 10):
                if any(c in self.map.dynamic for c in self.path):
                    self.dynamic_replans += 1
                self.replan()
        while self.path and hypot(r.x-center(self.path[0])[0],r.y-center(self.path[0])[1]) < 0.075:
            self.segment_origin = center(self.path.pop(0))
            self.controller.pid.reset()
        if hypot(r.x-center(w.goal)[0],r.y-center(w.goal)[1]) < 0.075:
            self.state = "success"
            return
        if self.path:
            target = center(self.path[0])
            # Cross-track displacement from the previous waypoint-to-target segment.
            current = self.segment_origin
            if current != target:
                dx,dy = target[0]-current[0], target[1]-current[1]
                self.tracking_error_sum += abs(dx*(current[1]-r.y)-dy*(current[0]-r.x))/hypot(dx,dy)
                self.tracking_samples += 1
            left,right = self.controller.command(r,target,self.dt)
            x,y,a = r.predict(left,right,self.dt)
            # Collision checker is a physics evaluator, not planner input.
            if w.overlaps(x,y,r.radius,self.time+self.dt):
                self.collisions += 1
                self.state = "collision"
                return
            self.distance += hypot(x-r.x,y-r.y)
            r.x,r.y,r.theta = x,y,a
            self.trajectory.append((x,y))
        self.tick += 1
        if self.time >= self.max_seconds:
            self.state = "timeout"

    def run(self):
        while self.state == "running":
            self.step()
        return self.metrics()

    def metrics(self):
        return dict(seed=self.seed,scenario=self.scenario,algorithm=self.algorithm,
                    outcome=self.state,success=int(self.state=="success"),sim_seconds=round(self.time,3),
                    distance_m=round(self.distance,4),plans=self.plans,replans=max(0,self.plans-1),
                    dynamic_replans=self.dynamic_replans,expanded=self.expanded,planning_ms=round(self.planning_ms,4),
                    initial_cost=self.initial_cost,collision_events=self.collisions,
                    coverage_pct=round(self.map.coverage*100,2),
                    mean_tracking_error_m=round(self.tracking_error_sum/max(1,self.tracking_samples),4))
