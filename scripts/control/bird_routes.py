"""Flock paths in metres along, left of, and above the field line."""
import math
from dataclasses import dataclass

import numpy as np

FOREGROUND = ("walk", "peck", "flap", "walk", "flap", "flap", "flap")
EXTRA_GROUND = ("walk", "walk", "walk", "walk", "peck", "peck", "peck")
OUTER_FLOCK = ("walk", "peck", "flap", "flap", "flap", "walk", "peck", "walk", "walk", "peck")
BIRD_VARIANTS = FOREGROUND + EXTRA_GROUND + OUTER_FLOCK
BIRD_IDS = tuple(f"field_bird_{index}" for index in range(len(BIRD_VARIANTS)))
BIRD_ASSETS = tuple("lapwing.usdz" if i in (0,2) else "lapwing_flock.usdz" for i in range(len(BIRD_IDS)))
ASSET_DIR = "bin/gearbox/assets/animals/lapwing"
FLYING_BIRDS = tuple(i for i, variant in enumerate(BIRD_VARIANTS) if variant == "flap")
WALKING_BIRDS = tuple(i for i, variant in enumerate(BIRD_VARIANTS) if variant == "walk")
SECOND_NEST_ID = "bird_nest_next_row"
DEMO_OBJECT_IDS = frozenset(("kubota", "harrow", "bird_nest", SECOND_NEST_ID, *BIRD_IDS))
YIELD_BIRD = 0
STOP_HOLD_S = .8

OUTER_ROUTES = (
    (12.,7.8,3.2,1.02,.16,.2),
    (19.,-7.3),
    (26.,12.8,8.,3.7,.19,-1.3,3.6,1.4),
    (28.,-8.2,7.5,1.5,-.43,.6,4.4,1.5),
    (44.,13.4,10.,4.1,.18,1.7,4.1,1.35),
    (18.,9.3,3.4,.94,-.16,2.2),
    (35.,8.2),
    (31.,-8.7,3.8,1.1,.17,1.8),
    (27.,7.6,3.1,.95,-.17,1.3),
    (41.,9.6),
)


def orbit(t, x, y, rx, ry, rate, phase, z):
    a = phase + rate*t
    c,s = math.cos(a),math.sin(a)
    return np.array([x+rx*c,y+ry*s,z]), math.atan2(ry*c*rate,-rx*s*rate)


def bird_motion(index, seconds):
    t = max(0.,seconds)
    if index == YIELD_BIRD:
        return orbit(t,12.,1.2,.40,1.15,.27,.6,0.)
    if index == 1:
        return np.array([28.,5.5,0.]), .35
    if index == 2:
        join = 20./.85
        climb = min(1.,max(0.,(t-15.)/12.))
        height = .8 + .12*math.sin(1.8*t) + 3.1*climb**2*(3.-2.*climb)
        if t < join:
            return np.array([19.,-8.+.85*t,height]), math.pi/2
        return orbit(t-join,30.,12.,11.,5.,-.17,math.pi,height)
    if index == 3:
        return orbit(t,32.,-8.2,4.,1.5,.15,.5,0.)
    if index == 4:
        return orbit(t,27.,12.,13.,4.,.25,-.8,3.6+1.4*math.sin(.46*t))
    if index == 5:
        return orbit(t,39.,16.4,13.,4.3,-.21,2.2,5.2+1.8*math.cos(.32*t))
    if index == 6:
        return orbit(t,62.,10.8,12.,3.1,.22,.5,3.2+1.2*math.sin(.35*t+.4))
    if index == 7:
        return orbit(t,18.,6.9,3.5,1.3,.20,.4,0.)
    if index == 8:
        return orbit(t,24.,-7.8,4.4,1.5,-.17,1.2,0.)
    if index == 9:
        return orbit(t,34.,6.8,3.3,1.4,.18,2.1,0.)
    if index == 10:
        return orbit(t,30.,-8.2,4.4,1.5,-.15,-.5,0.)
    if index == 11:
        return np.array([15.,-5.3,0.]), 1.1
    if index == 12:
        return np.array([26.,8.8,0.]), -.7
    if index == 13:
        return np.array([45.,5.8,0.]), 2.5
    if 14 <= index < len(BIRD_IDS):
        route = OUTER_ROUTES[index-14]
        if len(route) == 2:
            return np.array([*route,0.]), .4*math.sin(index)
        if len(route) == 6:
            return orbit(t,*route,0.)
        center,amplitude = route[6:]
        return orbit(t,*route[:6],center+amplitude*math.sin(.38*t+index))
    raise IndexError(index)


@dataclass
class Escape:
    start: float
    position: np.ndarray
    velocity: np.ndarray
    side: float
    airborne: bool

    def at(self, now):
        elapsed = max(0.,now-self.start)
        target = self.position + [2.0,self.side*8.-self.position[1],2.4 if self.airborne else 0.]
        duration = 1.65
        rx,ry,rate = (9.,3.,.27) if self.airborne else (4.,1.4,.20)
        if elapsed >= duration:
            t = elapsed-duration
            z = target[2]+(.33*(1.-math.cos(t*1.4)) if self.airborne else 0.)
            return orbit(t,target[0],target[1]+self.side*ry,rx,ry,self.side*rate,-self.side*math.pi/2,z)
        u = elapsed/duration
        end_velocity = np.array([rx*rate,0.,0.])
        p = (1-3*u*u+2*u**3)*self.position + (3*u*u-2*u**3)*target
        p += duration*((u-2*u*u+u**3)*self.velocity + (u**3-u*u)*end_velocity)
        v = (6*u-6*u*u)*(target-self.position)/duration
        v += (1-4*u+3*u*u)*self.velocity+(3*u*u-2*u)*end_velocity
        return p,math.atan2(v[1],v[0])


class FlockRoutes:
    def __init__(self):
        self.escapes = {}
        self.stopped_since = None
        self.stop_hold_s = 0.

    def react(self, now, tractor_xy, speed, bounds, stationary_yield=False):
        back,front,half = bounds
        reach = front+4.+speed+speed**2/2.
        for index in (YIELD_BIRD,2):
            if index in self.escapes:
                continue
            point,_ = bird_motion(index,now)
            x,y = point[:2]-tractor_xy
            nearby = back < x < reach and abs(y) < half+2.4
            if index == YIELD_BIRD:
                if not nearby or not stationary_yield:
                    self.stopped_since = None
                    continue
                if self.stopped_since is None:
                    self.stopped_since = now
                self.stop_hold_s = now-self.stopped_since
                if self.stop_hold_s < STOP_HOLD_S:
                    continue
            if nearby:
                velocity = (bird_motion(index,now+.02)[0]-point)/.02
                self.escapes[index] = Escape(now,point,velocity,1. if point[1] >= 0. else -1.,index in FLYING_BIRDS)

    def at(self, index, now):
        route = self.escapes.get(index)
        return route.at(now) if route and now >= route.start else bird_motion(index,now)
