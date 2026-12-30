"""Seeded grid environments (one grid cell = one metre)."""
from dataclasses import dataclass
from math import floor, hypot
import random

def cell(x, y):
    return floor(x), floor(y)

def center(c):
    return c[0]+0.5, c[1]+0.5

@dataclass
class World:
    width: int
    height: int
    static: set
    routes: tuple = ()
    period: float = 1.6
    start: tuple = (1, 1)
    goal: tuple = (20, 14)

    def movers(self, t):
        # Grid-cell obstacles shuttle along predetermined routes.
        result = set()
        for i, route in enumerate(self.routes):
            if len(route) == 1:
                result.add(route[0])
                continue
            cycle = 2*(len(route)-1)
            index = (int(t/self.period)+i*3) % cycle
            result.add(route[min(index, cycle-index)])
        return result

    def inside(self, c):
        return 0 <= c[0] < self.width and 0 <= c[1] < self.height

    def overlaps(self, x, y, radius, t):
        if x-radius < 0 or y-radius < 0 or x+radius > self.width or y+radius > self.height:
            return True
        blocked = self.static | self.movers(t)
        for i in range(floor(x-radius), floor(x+radius)+1):
            for j in range(floor(y-radius), floor(y+radius)+1):
                if (i,j) in blocked:
                    dx = x - max(i, min(x, i+1))
                    dy = y - max(j, min(y, j+1))
                    if hypot(dx, dy) < radius:
                        return True
        return False

def make_world(seed=42, scenario="dynamic"):
    if scenario not in {"open", "static", "dynamic", "blocked"}:
        raise ValueError("Unknown scenario")
    rng = random.Random(seed)
    w, h = 22, 16
    obstacles = set()
    if scenario != "open":
        # Wall gaps create alternative corridors, plus seeded scattered blocks.
        for x in (7, 14):
            gaps = {rng.randint(2,5), rng.randint(9,13)}
            obstacles |= {(x,y) for y in range(h) if all(abs(y-g)>1 for g in gaps)}
        candidates = [(x,y) for x in range(3,19) for y in range(2,14)
                      if x not in (6,7,8,13,14,15)]
        obstacles |= set(rng.sample(candidates, 12))
    routes = ()
    if scenario == "dynamic":
        # Movers stay in cleared lanes and away from start/goal.
        routes = (((5,2),(5,1),(5,0)), tuple((x,3) for x in range(3,7)), tuple((10,y) for y in range(6,12)),
                  tuple((x,12) for x in range(16,20)))
        obstacles -= set().union(*map(set,routes))
    if scenario == "blocked":
        obstacles |= {(11,y) for y in range(h)}
    return World(w,h,obstacles,routes)
