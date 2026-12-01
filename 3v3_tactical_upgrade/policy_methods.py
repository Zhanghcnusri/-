"""JES joint evolutionary search and shared-parameter independent Q learning.

Both choose tactical macro actions. The common TacticalController applies the
same local collision-aware velocity planner and firing gate to each team.
"""
import itertools
import json
import math
import random
from pathlib import Path
from combat_rules_3v3 import wrap, clamp, team
from tactics import TacticalController, distance, intercept
from safety import MIN_CENTER_DISTANCE, CAUTION_DISTANCE
from jes_search import evolve

ACTIONS=('PRESS','FLANK_LEFT','FLANK_RIGHT','DEFEND','AIM')
POLICY_PATH=Path(__file__).with_name('marl_q_policy.json')

def macro_goal(n,target,action,poses,velocity,hp,rules):
    p,q=poses[n],poses[target]
    vx,vy=velocity.get(target,(0.,0.))
    lead=intercept(p,q,(vx,vy),rules.speed,rules.muzzle)
    rear=(q[0]-3.0*math.cos(q[2])+.28*vx,q[1]-3.0*math.sin(q[2])+.28*vy)
    bearing=abs(wrap(math.atan2(p[1]-q[1],p[0]-q[0])-q[2]-math.pi))
    if action in ('FLANK_LEFT','FLANK_RIGHT'):
        side=1 if action=='FLANK_LEFT' else -1
        lateral=3.2 if bearing>1.05 else 1.0
        return (rear[0]-side*lateral*math.sin(q[2]),rear[1]+side*lateral*math.cos(q[2])),'FLANK',lead
    if action=='DEFEND':
        threats=[x for x in poses if team(x)!=team(n) and hp[x]>0]
        z=poses[min(threats,key=lambda x:distance(p,poses[x]))] if threats else q
        d=max(.1,distance(p,z))
        return (p[0]-.9*(z[0]-p[0])/d,p[1]-.9*(z[1]-p[1])/d),'DEFEND',z[:2]
    if action=='AIM': return p[:2],'AIM',lead
    # PRESS enters through a separate lane rather than driving into the
    # opponent's front. The lane is based on the stable robot number.
    side=1 if int(n[-1])%2 else -1
    lateral=2.8 if bearing>1.05 else .75
    return (rear[0]-side*lateral*math.sin(q[2]),rear[1]+side*lateral*math.cos(q[2])),'APPROACH',lead

def state_key(n,target,poses,hp):
    p,q=poses[n],poses[target]
    d=distance(p,q)
    rear=abs(wrap(math.atan2(p[1]-q[1],p[0]-q[0])-q[2]-math.pi))
    enemies=[x for x in poses if team(x)!=team(n) and hp[x]>0]
    behind=any(distance(p,poses[x])<3.2 and abs(wrap(math.atan2(poses[x][1]-p[1],poses[x][0]-p[0])-p[2]-math.pi))<.95 for x in enemies)
    crowded=any(x!=n and distance(p,poses[x])<CAUTION_DISTANCE for x in poses)
    return f'{0 if d<3.0 else 1 if d<5.2 else 2}|{int(rear<.78)}|{int(behind)}|{int(hp[n]==1)}|{int(crowded)}'

def q_values(table,key): return table.get(key,[0.]*len(ACTIONS))

def sample_action(table,key,rng,epsilon=0.):
    if rng.random()<epsilon:return rng.randrange(len(ACTIONS))
    values=q_values(table,key);m=max(values)
    return rng.choice([i for i,v in enumerate(values) if v>=m-1e-10])

def joint_value(allies,enemies,plan,poses,hp,velocity,rules):
    """Short joint surrogate rollout plus team-level geometry and crossfire value."""
    predicted={n:list(poses[n]) for n in poses}
    goals={n:macro_goal(n,min(enemies,key=lambda x:distance(poses[n],poses[x])),ACTIONS[a],poses,velocity,hp,rules)[0] for n,a in zip(allies,plan)}
    for _ in range(5):
        for n in allies:
            x,y,yaw=predicted[n];g=goals[n]
            e=wrap(math.atan2(g[1]-y,g[0]-x)-yaw)
            w=clamp(2.2*e,-2.4,2.4);v=.75*max(0.,math.cos(e))
            predicted[n]=[clamp(x+.22*v*math.cos(yaw),-7.1,7.1),clamp(y+.22*v*math.sin(yaw),-7.1,7.1),wrap(yaw+.22*w)]
    value=0.
    for n,a in zip(allies,plan):
        p=predicted[n];target=min(enemies,key=lambda x:distance(p,poses[x]));q=poses[target]
        d=distance(p,q);rear=abs(wrap(math.atan2(p[1]-q[1],p[0]-q[0])-q[2]-math.pi))
        aim=abs(wrap(math.atan2(q[1]-p[1],q[0]-p[0])-p[2]))
        value+=-1.1*d-1.25*rear+.9*int(rear<.78)+.5*int(aim<.35 and d<6)
        if ACTIONS[a]=='DEFEND' and hp[n]==1:value+=2.0
        if ACTIONS[a]=='AIM' and (d>6 or rear>1):value-=2.
        if max(abs(p[0]),abs(p[1]))>6.7:value-=1.5
    for n in allies:
        for m in poses:
            if n==m:continue
            d=distance(predicted[n],predicted[m])
            if d<MIN_CENTER_DISTANCE:value-=25.*(MIN_CENTER_DISTANCE-d)**2+3.
            elif d<CAUTION_DISTANCE:value-=1.5*(CAUTION_DISTANCE-d)**2
    value+=.35*len(set(plan))
    return value

def evolve_joint(allies,enemies,poses,hp,velocity,rules,rng,population=16,generations=5):
    if not allies or not enemies:return {},0.
    def score(genes):
        return joint_value(allies,enemies,genes,poses,hp,velocity,rules)

    value, genes = evolve(score,len(allies),len(ACTIONS),rng,population,generations)
    return dict(zip(allies,genes)),round(value,3)

class MethodController(TacticalController):
    def __init__(self,rules,size=3,red_method='JES',blue_method='MARL',policy_path=POLICY_PATH,seed=17):
        super().__init__(rules,size)
        self.method={'red':red_method.upper(),'blue':blue_method.upper()}
        if any(x not in ('JES','MARL','BASELINE') for x in self.method.values()):raise ValueError('Unknown method')
        self.rng=random.Random(seed)
        self.qtable=json.loads(Path(policy_path).read_text())['q'] if 'MARL' in self.method.values() else {}
        self.macro={};self.value={};self.method_time=-99.
        self.stall_anchor={};self.breakout_until={};self.breakout_lane={}

    def choose_goal(self,n,target,poses,hp,t):
        if self.method[team(n)]=='BASELINE':return super().choose_goal(n,target,poses,hp,t)
        p=poses[n]
        if t<self.breakout_until.get(n,-1):
            # Only one selected car takes the open outer lane while teammates
            # yield. Its goal is far enough to create a new attack angle.
            x=self.breakout_lane[n]
            y=clamp(p[1]+(2.5 if team(n)=='red' else -2.5),-6.2,6.2)
            return (x,y),'BREAKOUT',(x,y)
        if max(abs(p[0]),abs(p[1]))>6.25:
            # Re-enter the field before resuming the selected macro action.
            return (-.5*p[0],-.5*p[1]),'RECOVER',(-.5*p[0],-.5*p[1])
        a=self.macro.get(n,0)
        goal,mode,aim=macro_goal(n,target,ACTIONS[a],poses,self.velocity,hp,self.cfg)
        if mode=='AIM' and not self.clear_shot(n,target,poses,aim):
            goal,mode,aim=macro_goal(n,target,'FLANK_LEFT',poses,self.velocity,hp,self.cfg)
        return goal,mode,aim

    def step(self,poses,hp,t):
        for n,p in poses.items():
            if hp[n]<=0:continue
            anchor=self.stall_anchor.get(n)
            if anchor is None:self.stall_anchor[n]=(t,p)
            elif t-anchor[0]>=2.0:
                if distance(p,anchor[1])<.32 and t>=self.breakout_until.get(n,-1):
                    # Stable lane priorities rotate every two seconds, so a
                    # stalemate does not permanently sacrifice one robot.
                    flank=(-1 if int(n[-1])%2 else 1)
                    self.breakout_lane[n]=clamp(p[0]+flank*3.2,-6.2,6.2)
                    self.breakout_until[n]=t+3.5
                self.stall_anchor[n]=(t,p)
        if t-self.method_time>=.8 or any(hp[n]>0 and hp.get(self.targets.get(n),0)<=0 for n in self.names):
            self.assign(poses,hp)
            for allies,enemies in ((self.red,self.blue),(self.blue,self.red)):
                alive=[n for n in allies if hp[n]>0];opp=[n for n in enemies if hp[n]>0]
                method=self.method[team(allies[0])]
                if not alive or not opp:continue
                if method=='JES':
                    genes,val=evolve_joint(alive,opp,poses,hp,self.velocity,self.cfg,self.rng)
                    self.macro.update(genes);self.value[team(allies[0])]=val
                elif method=='MARL':
                    for n in alive:
                        key=state_key(n,self.targets[n],poses,hp)
                        self.macro[n]=sample_action(self.qtable,key,self.rng)
            self.method_time=t
        commands,fire,info=super().step(poses,hp,t)
        info['methods']=self.method.copy()
        info['macro_actions']={n:ACTIONS[a] for n,a in self.macro.items()}
        info['joint_values']=self.value.copy()
        info['breakout']=[n for n in self.names if t<self.breakout_until.get(n,-1) and hp[n]>0]
        info['lanes']={n:round(self.breakout_lane[n],2) for n in info['breakout']}
        return commands,fire,info
