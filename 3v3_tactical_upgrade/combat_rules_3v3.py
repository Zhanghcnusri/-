"""Deterministic virtual referee; poses may come from Gazebo or isolated tests.

All projectiles move on fixed straight rays. No target locking or homing.
All bodies block shots, including allies and disabled robots.
"""
from dataclasses import dataclass
import math

def wrap(a): return math.atan2(math.sin(a), math.cos(a))
def clamp(x, lo, hi): return max(lo, min(hi, x))
def team(name): return 'red' if name.startswith('red') else 'blue'

@dataclass
class Rules3v3:
    hp: int = 2
    cooldown: float = 1.0
    speed: float = 8.0
    range: float = 6.0
    radius: float = .46
    muzzle: float = .72
    rear_half: float = math.pi / 4
    wall: float = 7.9
    duration: float = 90.0

def segment_circle(a, b, r):
    dx, dy = b[0]-a[0], b[1]-a[1]
    aa = dx*dx+dy*dy
    cc = a[0]*a[0]+a[1]*a[1]-r*r
    if cc <= 0: return 0.0
    if aa < 1e-14: return None
    bb = 2*(a[0]*dx+a[1]*dy)
    disc = bb*bb-4*aa*cc
    if disc < 0: return None
    f = (-bb-math.sqrt(disc))/(2*aa)
    return f if 0 <= f <= 1 else None

class Combat3v3:
    def __init__(self, rules=None, size=3):
        self.cfg = rules or Rules3v3()
        self.red = ['red'+str(i+1) for i in range(size)]
        self.blue = ['blue'+str(i+1) for i in range(size)]
        self.names = self.red+self.blue
        self.hp = dict.fromkeys(self.names, self.cfg.hp)
        self.last = dict.fromkeys(self.names, -99.)
        self.count = dict.fromkeys(self.names, 0)
        self.bullets, self.events = [], []
        self.done, self.winner, self.serial = False, None, 0

    def event(self, t, kind, **kw):
        e = {'time': round(t, 4), 'event': kind, **kw}
        self.events.append(e)
        return e

    def fire(self, name, pose, t, target=None):
        if self.done or self.hp[name] <= 0 or t-self.last[name] < self.cfg.cooldown-1e-8:
            return False
        x, y, yaw = pose
        if not all(math.isfinite(v) for v in pose): raise ValueError('Nonfinite pose')
        self.last[name] = t
        self.count[name] += 1
        self.serial += 1
        self.bullets.append(dict(owner=name, intended_target=target, id=self.serial,
            x=x+self.cfg.muzzle*math.cos(yaw), y=y+self.cfg.muzzle*math.sin(yaw),
            yaw=yaw, travel=0.))
        self.event(t, 'shot', shooter=name, target=target, shot=self.count[name])
        return True

    def advance(self, old, poses, dt, t):
        if self.done: return
        if dt <= 0: raise ValueError('dt must be positive')
        if any(n not in old or n not in poses for n in self.names):
            raise ValueError('A measured pose is required for every body, including wrecks')
        keep, pending = [], dict.fromkeys(self.names, 0)
        for b in self.bullets:
            travel = min(self.cfg.speed*dt, self.cfg.range-b['travel'])
            frac = travel/(self.cfg.speed*dt)
            a = (b['x'], b['y'])
            end = (a[0]+travel*math.cos(b['yaw']), a[1]+travel*math.sin(b['yaw']))
            contacts = []
            for n in self.names:
                if n == b['owner']: continue
                p, q = old[n], poses[n]
                ra = (a[0]-p[0], a[1]-p[1])
                rb = (end[0]-(p[0]+frac*(q[0]-p[0])), end[1]-(p[1]+frac*(q[1]-p[1])))
                hit = segment_circle(ra, rb, self.cfg.radius)
                if hit is not None: contacts.append((hit, n, ra, rb))
            wall_hit = None
            for k in (0, 1):
                if abs(a[k]) >= self.cfg.wall: wall_hit = 0.; break
                if abs(end[k]) >= self.cfg.wall and end[k] != a[k]:
                    f = ((self.cfg.wall if end[k] > 0 else -self.cfg.wall)-a[k])/(end[k]-a[k])
                    wall_hit = f if wall_hit is None else min(wall_hit, f)
            contact = min(contacts, default=None, key=lambda c:(c[0],c[1]))
            if wall_hit is not None and (contact is None or wall_hit <= contact[0]):
                self.event(t-dt+dt*frac*wall_hit, 'wall_block', shooter=b['owner'])
                continue
            if contact is not None:
                hit, n, ra, rb = contact
                hit_t = t-dt+dt*frac*hit
                rx, ry = ra[0]+hit*(rb[0]-ra[0]), ra[1]+hit*(rb[1]-ra[1])
                yaw = old[n][2]+hit*frac*wrap(poses[n][2]-old[n][2])
                angle = abs(wrap(math.atan2(ry,rx)-yaw-math.pi))
                kind = 'wreck_block' if self.hp[n] <= 0 else 'ally_block' if team(n)==team(b['owner']) else 'rear_hit' if angle <= self.cfg.rear_half+1e-9 else 'armor_block'
                if kind == 'rear_hit': pending[n] += 1
                self.event(hit_t, kind, shooter=b['owner'], target=n, contact_angle_deg=round(math.degrees(angle),2))
                continue
            b.update(x=end[0], y=end[1], travel=b['travel']+travel)
            if b['travel'] < self.cfg.range-1e-8: keep.append(b)
        self.bullets = keep
        for n, dmg in pending.items():
            if dmg:
                self.hp[n] = max(0, self.hp[n]-dmg)
                self.event(t, 'health', robot=n, hp=self.hp[n])
                if self.hp[n] == 0: self.event(t, 'disabled', robot=n)
        r, b = sum(self.hp[n] for n in self.red), sum(self.hp[n] for n in self.blue)
        if not r or not b or t >= self.cfg.duration:
            self.done = True
            self.winner = 'red' if r>b else 'blue' if b>r else 'draw'
            self.event(t, 'time_limit' if r and b else 'knockout', winner=self.winner, health=self.hp.copy())
