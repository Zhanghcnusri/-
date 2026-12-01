"""Centralized, deterministic tactical baseline. This is not a trained JES/MARL model.

Target assignment -> risk/role state -> lead aim -> sampled unicycle control.
The same code and parameters control both teams. Supports size=1 and size=3.
"""
import itertools
import math
from combat_rules_3v3 import wrap, clamp, team, segment_circle
from safety import MIN_CENTER_DISTANCE, CAUTION_DISTANCE, safe_joint_commands

def distance(a, b): return math.hypot(a[0]-b[0], a[1]-b[1])

def intercept(p, q, velocity, speed=8., muzzle=.72):
    # Solve |q + v*t - p| = muzzle + speed*t for a positive intercept.
    rx, ry = q[0]-p[0], q[1]-p[1]
    vx, vy = velocity
    a = vx*vx+vy*vy-speed*speed
    b = 2*(rx*vx+ry*vy-speed*muzzle)
    c = rx*rx+ry*ry-muzzle*muzzle
    disc = b*b-4*a*c
    roots = []
    if abs(a) < 1e-9:
        if abs(b)>1e-9: roots=[-c/b]
    elif disc >= 0:
        roots=[(-b-math.sqrt(disc))/(2*a),(-b+math.sqrt(disc))/(2*a)]
    valid=[t for t in roots if t>=0]
    flight=min(valid) if valid else max(0.,(math.hypot(rx,ry)-muzzle)/speed)
    flight=clamp(flight,0.,.9)
    return q[0]+vx*flight, q[1]+vy*flight

class TacticalController:
    def __init__(self, rules, size=3):
        self.cfg=rules
        self.red=['red'+str(i+1) for i in range(size)]
        self.blue=['blue'+str(i+1) for i in range(size)]
        self.names=self.red+self.blue
        self.targets={}; self.roles={}; self.modes={}; self.goals={}
        self.velocity=dict.fromkeys(self.names,(0.,0.))
        self.previous=None; self.assignment_time=-99.; self.window={}
        self.commands=dict.fromkeys(self.names,(0.,0.))
        self.recover_until={};self.last_t=None

    def assign(self, poses, hp):
        for allies,enemies in [(self.red,self.blue),(self.blue,self.red)]:
            a=[n for n in allies if hp[n]>0]; e=[n for n in enemies if hp[n]>0]
            if not a or not e: continue
            # At most 3^3 combinations. Shared costs discourage pileups yet allow focus fire.
            def cost(plan):
                value=0.
                for n,target in zip(a,plan):
                    p,q=poses[n],poses[target]
                    rear=abs(wrap(math.atan2(p[1]-q[1],p[0]-q[0])-q[2]-math.pi))
                    value+=distance(p,q)+.7*rear+.9*(hp[target]-1)
                    if self.targets.get(n)!=target: value+=.65  # hysteresis
                value+=sum(2.1*max(0,plan.count(x)-1)**2 for x in e)
                return value
            best=min(itertools.product(e,repeat=len(a)),key=cost)
            for n,target in zip(a,best): self.targets[n]=target
            # Reallocate roles after losses; flanks alternate about each target.
            for i,n in enumerate(a): self.roles[n]=['PRESSURE','FLANK LEFT','FLANK RIGHT'][i]
        for n in self.names:
            if hp[n]<=0: self.targets.pop(n,None);self.roles[n]='DISABLED'

    def clear_shot(self,n,target,poses,aim):
        p=poses[n];yaw=math.atan2(aim[1]-p[1],aim[0]-p[0])
        a=(p[0]+self.cfg.muzzle*math.cos(yaw),p[1]+self.cfg.muzzle*math.sin(yaw))
        flight=max(0.,(distance(p,aim)-self.cfg.muzzle)/self.cfg.speed)
        for other,q in poses.items():
            if other in (n,target): continue
            vx,vy=self.velocity[other]
            # Relative motion check, slightly conservative about body radius.
            ra=(a[0]-q[0],a[1]-q[1]);rb=(aim[0]-q[0]-vx*flight,aim[1]-q[1]-vy*flight)
            if segment_circle(ra,rb,self.cfg.radius+.12) is not None: return False
        return True

    def choose_goal(self,n,target,poses,hp,t):
        p,q=poses[n],poses[target]
        enemies=[x for x in self.names if team(x)!=team(n) and hp[x]>0]
        threat=min(enemies,key=lambda x:distance(p,poses[x]))
        z=poses[threat];d=distance(p,z)
        behind=abs(wrap(math.atan2(z[1]-p[1],z[0]-p[0])-p[2]-math.pi))<1.12
        # A threatened robot faces the attacker and reverses behind its frontal armor.
        if d<2.8 and (behind or hp[n]==1):
            return (p[0]-.9*(z[0]-p[0])/max(d,.1),p[1]-.9*(z[1]-p[1])/max(d,.1)), 'DEFEND', z[:2]
        rear=abs(wrap(math.atan2(p[1]-q[1],p[0]-q[0])-q[2]-math.pi))
        aim=intercept(p,q,self.velocity[target],self.cfg.speed,self.cfg.muzzle)
        if rear<.62 and 1.25<distance(p,q)<5.6 and self.clear_shot(n,target,poses,aim):
            return p[:2], 'AIM', aim
        role=self.roles[n]
        side=1 if role=='FLANK LEFT' else -1 if role=='FLANK RIGHT' else (1 if int(n[-1])%2 else -1)
        # Stay on an outer arc until the target's rear sector becomes accessible.
        offset=side*(1.55 if rear>1.15 else .65)
        lead=self.velocity[target]
        goal=(q[0]-1.8*math.cos(q[2])-offset*math.sin(q[2])+.3*lead[0],
              q[1]-1.8*math.sin(q[2])+offset*math.cos(q[2])+.3*lead[1])
        return goal, 'APPROACH' if distance(p,q)>5.5 else 'FLANK', aim

    def local_control(self,n,p,goal,mode,aim,poses,hp):
        preferred_yaw=math.atan2(aim[1]-p[1],aim[0]-p[0])
        old_v,old_w=self.commands[n]
        # Candidate rollout: differential drive, 0.8 s horizon, all bodies and arena walls.
        best=(float('inf'),(0.,0.)); dt=.16
        for v in (-.45,0.,.35,.65,.9):
            for w in (-2.4,-1.6,-.8,0.,.8,1.6,2.4):
                x,y,yaw=p; clearance=0.; feasible=True
                for k in range(1,6):
                    if abs(w)>1e-8:
                        x+=v/w*(math.sin(yaw+w*dt)-math.sin(yaw));y+=v/w*(-math.cos(yaw+w*dt)+math.cos(yaw))
                    else: x+=v*math.cos(yaw)*dt;y+=v*math.sin(yaw)*dt
                    yaw=wrap(yaw+w*dt)
                    if max(abs(x),abs(y))>7.22: feasible=False;break
                    for other,q in poses.items():
                        if other==n: continue
                        vx,vy=self.velocity[other] if hp[other]>0 else (0.,0.)
                        sep=math.hypot(x-q[0]-vx*k*dt,y-q[1]-vy*k*dt)
                        # A circular proxy is conservative; collision filtering is predictive,
                        # not a formal safety proof. Gazebo remains the contact authority.
                        initial=distance(p,q)
                        if sep<MIN_CENTER_DISTANCE and sep<initial-.015: feasible=False;break
                        clearance+=max(0.,CAUTION_DISTANCE-sep)**2
                    if not feasible: break
                if not feasible: continue
                heading=abs(wrap(preferred_yaw-yaw))
                score=2.5*math.hypot(x-goal[0],y-goal[1])+.65*clearance+.04*abs(w-old_w)+.08*abs(v-old_v)
                if mode=='AIM': score+=2.8*heading+1.5*abs(v)
                elif mode=='DEFEND': score+=3.2*heading
                elif mode=='RECOVER': score+=.15*heading-.3*abs(v)
                else:
                    goal_yaw=math.atan2(goal[1]-y,goal[0]-x)
                    score+=.6*abs(wrap(goal_yaw-yaw))+.10*heading
                if score<best[0]: best=(score,(v,w))
        return best[1]

    def step(self,poses,hp,t):
        if set(poses)!=set(self.names): raise ValueError('Need all robot poses')
        if self.last_t is not None and t<=self.last_t: raise ValueError('Time must increase')
        if self.previous is not None:
            dt=t-self.last_t
            for n,p in poses.items():
                raw=((p[0]-self.previous[n][0])/dt,(p[1]-self.previous[n][1])/dt)
                self.velocity[n]=tuple(.65*self.velocity[n][k]+.35*clamp(raw[k],-1.5,1.5) for k in (0,1))
        invalid=any(hp[n]>0 and hp.get(self.targets.get(n),0)<=0 for n in self.names)
        if t-self.assignment_time>=.8 or invalid:
            self.assign(poses,hp);self.assignment_time=t
        fire={}
        for n,p in poses.items():
            if hp[n]<=0 or n not in self.targets:
                self.commands[n]=(0.,0.);self.modes[n]='DISABLED' if hp[n]<=0 else 'HOLD';continue
            target=self.targets[n]
            goal,mode,aim=self.choose_goal(n,target,poses,hp,t)
            # Stuck recovery requires commanded translation without measured progress.
            anchor=self.window.get(n)
            if anchor is None: self.window[n]=(t,p)
            elif t-anchor[0]>2.5:
                if distance(p,anchor[1])<.18 and abs(self.commands[n][0])>.3:
                    self.recover_until[n]=t+1.2
                self.window[n]=(t,p)
            if t<self.recover_until.get(n,-1):
                mode='RECOVER';sgn=1 if int(n[-1])%2 else -1
                goal=(p[0]-1.2*math.cos(p[2])-sgn*math.sin(p[2]),p[1]-1.2*math.sin(p[2])+sgn*math.cos(p[2]))
            goal=(clamp(goal[0],-6.9,6.9),clamp(goal[1],-6.9,6.9))
            self.commands[n]=self.local_control(n,p,goal,mode,aim,poses,hp)
            self.modes[n]=mode;self.goals[n]=goal
            q=poses[target];aim_error=abs(wrap(math.atan2(aim[1]-p[1],aim[0]-p[0])-p[2]))
            # Narrow gate scaled to apparent target radius, front muzzle only.
            tol=min(math.radians(9),math.atan2(.27,max(distance(p,aim),.5)))
            if self.cfg.muzzle+.5<distance(p,q)<self.cfg.range+self.cfg.muzzle-.2 and aim_error<tol and self.clear_shot(n,target,poses,aim):
                fire[n]=target
        self.commands,safety=safe_joint_commands(poses,self.commands,hp,t)
        for n in safety['yielding']:
            if self.modes.get(n)!='DISABLED':self.modes[n]='YIELD'
        self.previous=poses.copy();self.last_t=t
        return self.commands.copy(),fire,dict(targets=self.targets.copy(),roles=self.roles.copy(),modes=self.modes.copy(),goals=self.goals.copy(),safety=safety)
