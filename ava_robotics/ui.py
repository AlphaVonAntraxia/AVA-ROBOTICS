"""Pygame visualization; simulation time is independent of rendering."""
import argparse
import math
import os
import pygame
from .simulation import Simulation
from .world import center

CELL = 35
W, H = 22*CELL, 16*CELL
PANEL = 350
TOP = 66
SIZE = (W+PANEL, H+TOP+62)
BG = (13,21,32)
GRID = (37,49,65)
TEXT = (226,235,244)
MUTED = (145,165,185)
CYAN = (59,201,223)
GREEN = (89,220,153)
RED = (250,109,106)
GOLD = (242,193,83)

def point(p):
    return round(p[0]*CELL), round(p[1]*CELL)+TOP

def tile(c):
    return pygame.Rect(c[0]*CELL,TOP+c[1]*CELL,CELL,CELL)

class Viewer:
    def __init__(self, seed=42, scenario="dynamic", algorithm="astar"):
        pygame.init()
        self.screen = pygame.display.set_mode(SIZE)
        pygame.display.set_caption("AVA-ROBOTICS v0.6")
        self.font = pygame.font.SysFont("consolas",16)
        self.big = pygame.font.SysFont("consolas",25,bold=True)
        self.seed,self.scenario,self.algorithm = seed,scenario,algorithm
        self.paused = False
        self.show_truth = False
        self.show_rays = True
        self.speed = 1
        self.reset()

    def reset(self):
        self.sim = Simulation(self.seed,self.scenario,self.algorithm)

    def label(self, text, x, y, color=TEXT, big=False):
        self.screen.blit((self.big if big else self.font).render(str(text),True,color),(x,y))

    def render(self):
        s = self.sim
        self.screen.fill(BG)
        pygame.draw.rect(self.screen,(19,30,44),(W,0,PANEL,SIZE[1]))
        self.label("AVA-ROBOTICS",18,12,big=True)
        self.label("v0.6  /  perception · planning · control",18,43,MUTED)
        for c in s.map.free:
            pygame.draw.rect(self.screen,(24,45,57),tile(c))
        for c in s.map.static:
            pygame.draw.rect(self.screen,(104,126,144),tile(c).inflate(-2,-2),border_radius=3)
        if self.show_truth:
            for c in s.world.static-s.map.static:
                pygame.draw.rect(self.screen,(74,85,100),tile(c).inflate(-4,-4),2,border_radius=3)
        for x in range(23):
            pygame.draw.line(self.screen,GRID,(x*CELL,TOP),(x*CELL,TOP+H))
        for y in range(17):
            pygame.draw.line(self.screen,GRID,(0,TOP+y*CELL),(W,TOP+y*CELL))
        for c in s.world.movers(s.time):
            pygame.draw.rect(self.screen,RED,tile(c).inflate(-5,-5),border_radius=5)
        for c in s.map.dynamic:
            pygame.draw.rect(self.screen,GOLD,tile(c).inflate(-2,-2),2)
        if self.show_rays:
            layer=pygame.Surface(SIZE,pygame.SRCALPHA)
            for ray in s.rays:
                pygame.draw.line(layer,(*GOLD,32 if ray.hit=="none" else 80),point((s.robot.x,s.robot.y)),point(ray.end))
            self.screen.blit(layer,(0,0))
        if len(s.trajectory)>1:
            pygame.draw.lines(self.screen,CYAN,False,[point(p) for p in s.trajectory],2)
        if s.path:
            pygame.draw.lines(self.screen,GREEN,False,[point((s.robot.x,s.robot.y))]+[point(center(c)) for c in s.path],3)
        start = point(center(s.world.start))
        pygame.draw.circle(self.screen, CYAN, start, 12, 2)
        self.label("START", start[0]-22, start[1]+13, CYAN)
        p=point(center(s.world.goal))
        self.label("GOAL", p[0]-48, p[1]-25, GREEN)
        pygame.draw.circle(self.screen,GREEN,p,11,2)
        pygame.draw.circle(self.screen,GREEN,p,4)
        r=s.robot
        p=point((r.x,r.y))
        pygame.draw.circle(self.screen,CYAN,p,round(r.radius*CELL)+3)
        pygame.draw.line(self.screen,BG,p,point((r.x+0.34*math.cos(r.theta),r.y+0.34*math.sin(r.theta))),3)
        x=W+18
        self.label("MISSION TELEMETRY",x,24,big=False)
        stats=[("Scenario",s.scenario),("Planner",s.algorithm.upper()),("Seed",s.seed),
               ("State","PAUSED" if self.paused else s.state.upper()),("Sim time",f"{s.time:.1f} s"),
               ("Distance",f"{s.distance:.2f} m"),("Replans",max(0,s.plans-1)),("Moving-triggered",s.dynamic_replans),
               ("Expanded",s.expanded),("Mapped",f"{s.map.coverage*100:.1f}%"),("Collisions",s.collisions)]
        for i,(k,v) in enumerate(stats):
            self.label(k,x,66+i*27,MUTED)
            color = TEXT
            if k == "State":
                color = {"SUCCESS": GREEN, "COLLISION": RED,
                         "TIMEOUT": RED, "PAUSED": GOLD,
                         "RUNNING": CYAN}.get(str(v), TEXT)
            rendered=self.font.render(str(v),True,color)
            self.screen.blit(rendered,(W+PANEL-17-rendered.get_width(),66+i*27))
        pygame.draw.rect(self.screen, GRID,
                         (x, 366, PANEL-36, 6), border_radius=3)
        pygame.draw.rect(self.screen, CYAN,
                         (x, 366, int((PANEL-36)*s.map.coverage), 6),
                         border_radius=3)
        for i,(c,t) in enumerate([(GREEN,"Planned path"),(CYAN,"Robot trajectory"),(GOLD,"LiDAR / sensed mover"),(RED,"Mover (world truth)"),((104,126,144),"Mapped wall")]):
            pygame.draw.circle(self.screen,c,(x+6,392+i*23),5)
            self.label(t,x+18,384+i*23,MUTED)
        self.label("CONTROLS",x,515)
        for i,t in enumerate(["SPACE  pause / resume","R      reset   N  next seed","A      A* / Dijkstra","1/2/3  open/static/dynamic","L      rays   M  truth overlay","F      speed (1/2/4x)"]):
            self.label(t,x,542+i*21,MUTED)
        self.label(f"{self.speed}x speed  |  ESC quit  |  Unknown cells: optimistic planning",18,H+TOP+20,MUTED)
        pygame.display.flip()

    def event(self,event):
        if event.type == pygame.QUIT: return False
        if event.type != pygame.KEYDOWN: return True
        k=event.key
        if k==pygame.K_ESCAPE: return False
        if k==pygame.K_SPACE: self.paused=not self.paused
        elif k==pygame.K_r: self.reset()
        elif k==pygame.K_n: self.seed+=1; self.reset()
        elif k==pygame.K_a:
            self.algorithm="dijkstra" if self.algorithm=="astar" else "astar"; self.reset()
        elif k in (pygame.K_1,pygame.K_2,pygame.K_3):
            self.scenario={pygame.K_1:"open",pygame.K_2:"static",pygame.K_3:"dynamic"}[k]; self.reset()
        elif k==pygame.K_l: self.show_rays=not self.show_rays
        elif k==pygame.K_m: self.show_truth=not self.show_truth
        elif k==pygame.K_f: self.speed={1:2,2:4,4:1}[self.speed]
        return True

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--seed",type=int,default=42)
    p.add_argument("--scenario",choices=["open","static","dynamic","blocked"],default="dynamic")
    p.add_argument("--algorithm",choices=["astar","dijkstra"],default="astar")
    p.add_argument("--smoke",action="store_true",help="Render 100 simulation steps and exit")
    p.add_argument("--screenshot",help="Save final frame in smoke mode")
    a=p.parse_args()
    view=Viewer(a.seed,a.scenario,a.algorithm)
    clock=pygame.time.Clock()
    if a.smoke:
        for _ in range(100): view.sim.step()
        view.render()
        if a.screenshot: pygame.image.save(view.screen,a.screenshot)
        print("Pygame smoke OK:",view.sim.metrics())
    else:
        active=True
        while active:
            for e in pygame.event.get():
                if not view.event(e): active=False
            if not view.paused:
                for _ in range(view.speed): view.sim.step()
            view.render()
            clock.tick(20)
    pygame.quit()

if __name__=="__main__":
    main()
