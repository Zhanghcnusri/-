"""Matched offline JES–MARL replays with team swap. Not Gazebo physics."""
import argparse
import json
import math
import time
from pathlib import Path
from combat_rules_3v3 import Combat3v3,Rules3v3,wrap,clamp
from tactics import distance
from policy_methods import MethodController
from safety import MIN_CENTER_DISTANCE,minimum_pair,safe_joint_commands

ROOT=Path(__file__).parent
def starts():
    return {n:((i%3-1)*4,-4 if i<3 else 4,math.pi/2 if i<3 else -math.pi/2)
            for i,n in enumerate(['red1','red2','red3','blue1','blue2','blue3'])}

def move(p,u,dt):
    x,y,a=p;v,w=u
    if abs(w)>1e-8:x+=v/w*(math.sin(a+w*dt)-math.sin(a));y+=v/w*(-math.cos(a+w*dt)+math.cos(a))
    else:x+=v*math.cos(a)*dt;y+=v*math.sin(a)*dt
    return clamp(x,-7.2,7.2),clamp(y,-7.2,7.2),wrap(a+w*dt)

def replay(red,blue,seed=17,duration=90,step=.1):
    g=Combat3v3(Rules3v3(duration=duration));c=MethodController(g.cfg,red_method=red,blue_method=blue,seed=seed)
    p=starts();states=[];tic=time.monotonic();min_sep=minimum_pair(p)[0];violations=0;moving_steps=0;breakout_steps=0
    for k in range(int(duration/step)+1):
        t=round(k*step,4);u,f,m=c.step(p,g.hp,t)
        states.append(dict(t=t,pose=p.copy(),hp=g.hp.copy(),tactics=m,bullets=[b.copy() for b in g.bullets]))
        moving_steps+=int(any(abs(v)>.05 for v,w in u.values()))
        breakout_steps+=int(bool(m.get('breakout')))
        if g.done:break
        for n,target in f.items():g.fire(n,p[n],t,target)
        q={n:move(p[n],u[n] if g.hp[n]>0 else (0.,0.),step) for n in g.names}
        # A final discrete-step guard makes the offline preview honor the
        # same measured distance threshold used by the Gazebo controller.
        for _ in range(6):
            bad=[(n,other) for i,n in enumerate(g.names) for other in g.names[i+1:] if distance(q[n],q[other])<MIN_CENTER_DISTANCE-1e-8]
            if not bad:break
            for n,other in bad:
                dn=distance(q[n],p[n]);dm=distance(q[other],p[other])
                moving=n if dn>=dm else other
                q[moving]=p[moving]
        dmin=minimum_pair(q)[0];min_sep=min(min_sep,dmin)
        violations+=int(dmin<MIN_CENTER_DISTANCE-1e-8)
        g.advance(p,q,step,t+step);p=q
    data=dict(engine='OFFLINE KINEMATIC PREVIEW; NOT GAZEBO',red_method=red,blue_method=blue,seed=seed,
              winner=g.winner,hp=g.hp,completed=g.done,states=states,events=g.events,
              compute_seconds=round(time.monotonic()-tic,2),min_center_distance=round(min_sep,4),
              distance_violations=violations,moving_fraction=round(moving_steps/max(1,len(states)),3),
              breakout_steps=breakout_steps)
    return data

def main():
    a=argparse.ArgumentParser();a.add_argument('--duration',type=float,default=90);x=a.parse_args()
    cases=[('JES','MARL'),('MARL','JES')];data={}
    for red,blue in cases:
        name=red.lower()+'_vs_'+blue.lower()
        data[name]=replay(red,blue,duration=x.duration)
        d=data[name];print(name,'winner',d['winner'],'hp',d['hp'],'rear hits',sum(e['event']=='rear_hit' for e in d['events']),'seconds',d['compute_seconds'],flush=True)
    (ROOT/'comparison_data.js').write_text('window.COMPARISON_DATA='+json.dumps(data,separators=(',',':'))+';',encoding='utf-8')
    (ROOT/'comparison_metrics.json').write_text(json.dumps({name:{key:d[key] for key in ('engine','red_method','blue_method','winner','hp','completed','compute_seconds','min_center_distance','distance_violations','moving_fraction','breakout_steps')}|{'rear_hits':sum(e['event']=='rear_hit' for e in d['events']),'shots':sum(e['event']=='shot' for e in d['events'])} for name,d in data.items()},indent=2),encoding='utf-8')
if __name__=='__main__':main()
