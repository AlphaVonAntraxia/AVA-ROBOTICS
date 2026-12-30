"""Ideal ray-cast LiDAR and incremental occupancy map."""
from dataclasses import dataclass
from math import cos, sin, pi
from .world import cell

@dataclass
class Ray:
    end: tuple
    hit: str
    cells: tuple

class Occupancy:
    def __init__(self, width, height):
        self.width, self.height = width, height
        self.free = set()
        self.static = set()
        self.dynamic = set()

    def scan(self, world, robot, t, rays=96, range_m=5.0):
        readings = []
        moving = world.movers(t)
        dynamic = set()
        free = set()
        static = set()
        for i in range(rays):
            a = robot.theta + 2*pi*i/rays
            dx, dy = cos(a), sin(a)
            traced = []
            hit = "none"
            steps = int(range_m/0.075)
            for j in range(1, steps+2):
                d = min(j*0.075, range_m)
                x,y = robot.x+d*dx, robot.y+d*dy
                c = cell(x,y)
                if not world.inside(c):
                    hit = "boundary"
                    break
                if c in world.static:
                    static.add(c)
                    hit = "static"
                    break
                if c in moving:
                    dynamic.add(c)
                    hit = "dynamic"
                    break
                if not traced or traced[-1] != c:
                    traced.append(c)
            free.update(traced)
            readings.append(Ray((x,y),hit,tuple(traced)))
        self.static.update(static)
        self.dynamic = dynamic
        self.free.update(free)
        self.free.difference_update(self.static)
        return readings

    @property
    def blocked(self):
        return self.static | self.dynamic

    @property
    def coverage(self):
        return len(self.free | self.blocked)/(self.width*self.height)
