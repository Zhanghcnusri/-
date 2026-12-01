"""Train shared independent Q agents for the 3V3 tactical macro-action layer.

Uses the same projectile referee as Gazebo. Training motion is deliberately
simple kinematics. Independent Q learning is a MARL baseline, not MAPPO/QMIX.
"""
import argparse
import json
import math
import random
from pathlib import Path
from combat_rules_3v3 import Combat3v3,wrap,clamp
from tactics import distance
from policy_methods import ACTIONS,macro_goal,state_key,POLICY_PATH
from safety import MIN_CENTER_DISTANCE,minimum_pair,safe_joint_commands

def initial(seed):
    rng=random.Random(seed)
    pose={}
    for i in range(3):
        x=(i-1)*3.5+rng.uniform(-.35,.35)
        pose[f'red{i+1}']=(x,-4.3+rng.uniform(-.3,.3),math.pi/2+rng.uniform(-.25,.25))
        pose[f'blue{i+1}']=(x,4.3+rng.uniform(-.3,.3),-math.pi/2+rng.uniform(-.25,.25))
    return pose

def targets_for(poses,hp,own):
    other='blue' if own=='red' else 'red'
    enemies=[n for n in poses if n.startswith(other) and hp[n]>0]
    return {n:min(enemies,key=lambda x:distance(poses[n],poses[x])) for n in poses if n.startswith(own) and hp[n]>0} if enemies else {}

def update_kinematics(p,u,dt):
    x,y,a=p;v,w=u
    if abs(w)>1e-8:
        x+=v/w*(math.sin(a+w*dt)-math.sin(a));y+=v/w*(-math.cos(a+w*dt)+math.cos(a))
    else:x+=v*dt*math.cos(a);y+=v*dt*math.sin(a)
    return clamp(x,-7.2,7.2),clamp(y,-7.2,7.2),wrap(a+w*dt)

def action_control(n,target,action,poses,hp,cfg):
    p=poses[n];goal,mode,aim=macro_goal(n,target,ACTIONS[action],poses,{},hp,cfg)
    if mode=='AIM':
        desired=math.atan2(aim[1]-p[1],aim[0]-p[0]);return 0.,clamp(2.8*wrap(desired-p[2]),-2.4,2.4)
    if mode=='DEFEND':
        desired=math.atan2(aim[1]-p[1],aim[0]-p[0]);return -.25,clamp(2.6*wrap(desired-p[2]),-2.4,2.4)
    desired=math.atan2(goal[1]-p[1],goal[0]-p[0]);err=wrap(desired-p[2]);return .85*max(0.,math.cos(err)),clamp(2.7*err,-2.4,2.4)

def run_episode(table,seed,epsilon=0.,learn=False,alpha=.14,gamma=.96,steps=34):
    rng=random.Random(seed);g=Combat3v3();p=initial(seed);delta=.1;score=0.;transitions=0
    for k in range(steps):
        if g.done:break
        red=targets_for(p,g.hp,'red');blue=targets_for(p,g.hp,'blue')
        if not red or not blue:break
        keys={n:state_key(n,target,p,g.hp) for n,target in red.items()}
        acts={n:(rng.randrange(len(ACTIONS)) if rng.random()<epsilon else rng.choice([i for i,v in enumerate(table.setdefault(keys[n],[0.]*len(ACTIONS))) if v==max(table[keys[n]])])) for n in red}
        # Opponent curriculum: fixed pursuit, flank, and mixed stochastic opponents.
        opponent={n:(0 if seed%3==0 else 1+(int(n[-1])%2) if seed%3==1 else rng.randrange(len(ACTIONS))) for n in blue}
        before=g.hp.copy();rear_before=sum(e['event']=='rear_hit' and e.get('shooter','').startswith('red') for e in g.events)
        startp=p.copy();safety_penalty=0.;motion=0.
        for j in range(8):
            t=(k*8+j)*delta
            u={n:action_control(n,target,acts[n],p,g.hp,g.cfg) for n,target in red.items() if g.hp[n]>0}
            u.update({n:action_control(n,target,opponent[n],p,g.hp,g.cfg) for n,target in blue.items() if g.hp[n]>0})
            u,_=safe_joint_commands(p,u,g.hp,t)
            for n,target in list(red.items())+list(blue.items()):
                if g.hp[n]<=0 or g.hp[target]<=0:continue
                q=p[target];a=p[n];err=abs(wrap(math.atan2(q[1]-a[1],q[0]-a[0])-a[2]))
                if err<math.radians(8) and 1.3<distance(a,q)<6.5:g.fire(n,a,t,target)
            new={n:update_kinematics(p[n],u.get(n,(0.,0.)),delta) for n in p}
            for n in p:
                if g.hp[n]<=0:new[n]=p[n]
            for _ in range(6):
                bad=[(n,other) for i,n in enumerate(g.names) for other in g.names[i+1:] if distance(new[n],new[other])<MIN_CENTER_DISTANCE-1e-8]
                if not bad:break
                for n,other in bad:
                    moving=n if distance(new[n],p[n])>=distance(new[other],p[other]) else other
                    new[moving]=p[moving]
            if minimum_pair(new)[0]<MIN_CENTER_DISTANCE-1e-8:safety_penalty+=1.
            motion+=sum(distance(p[n],new[n]) for n in red)
            g.advance(p,new,delta,t+delta);p=new
            if g.done:break
        red_after=targets_for(p,g.hp,'red')
        rear_after=sum(e['event']=='rear_hit' and e.get('shooter','').startswith('red') for e in g.events)
        team_reward=4.*sum(before[n]-g.hp[n] for n in g.blue)-4.*sum(before[n]-g.hp[n] for n in g.red)+.35*(rear_after-rear_before)
        for n,target in red.items():
            if n not in keys:continue
            oldq=table.setdefault(keys[n],[0.]*len(ACTIONS))
            live=g.hp[n]>0 and n in red_after
            nextv=max(table.setdefault(state_key(n,red_after[n],p,g.hp),[0.]*len(ACTIONS))) if live else 0.
            q=p[target];a=p[n];rear=abs(wrap(math.atan2(a[1]-q[1],a[0]-q[0])-q[2]-math.pi))
            reward=team_reward-.012*distance(a,q)-.018*rear+.03*(g.hp[n]>0)
            reward+=.08*distance(startp[n],a)-.08*int(distance(startp[n],a)<.18)
            reward-=.2*safety_penalty
            if learn:oldq[acts[n]]+=alpha*(reward+gamma*nextv-oldq[acts[n]])
            score+=reward;transitions+=1
    return dict(score=round(score/max(1,transitions),4),red_hp=sum(g.hp[n] for n in g.red),blue_hp=sum(g.hp[n] for n in g.blue),steps=k+1)

def train(episodes=350,seed=421):
    q={};curve=[];start=__import__('time').monotonic()
    for ep in range(episodes):
        eps=max(.04,.45*(1-ep/max(1,episodes)))
        result=run_episode(q,seed+ep,epsilon=eps,learn=True)
        curve.append(result['score'])
    evals=[run_episode(q,90000+i,steps=34) for i in range(24)]
    payload=dict(algorithm='shared-parameter independent tabular Q-learning',version=2,actions=list(ACTIONS),episodes=episodes,seed=seed,training_environment='simplified 2D kinematics + same projectile referee; not Gazebo physics',observation='distance bin, rear-sector bit, threat-from-behind bit, own-low-HP bit, crowding bit',reward='shared team HP delta, rear-position shaping, movement bonus, stall and distance penalties',eval=dict(seeds='90000..90023',mean_red_hp=round(sum(x['red_hp'] for x in evals)/len(evals),3),mean_blue_hp=round(sum(x['blue_hp'] for x in evals)/len(evals),3)),nonempty_states=len(q),q=q)
    POLICY_PATH.write_text(json.dumps(payload,indent=2),encoding='utf-8')
    Path(__file__).with_name('marl_training.json').write_text(json.dumps(dict(episodes=episodes,curve=curve,eval=evals,compute_seconds=round(__import__('time').monotonic()-start,2)),indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in payload.items() if k!='q'},indent=2))

if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--episodes',type=int,default=350);a.add_argument('--seed',type=int,default=421);x=a.parse_args();train(x.episodes,x.seed)
