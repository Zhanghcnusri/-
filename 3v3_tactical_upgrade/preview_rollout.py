"""Offline algorithm preview only. Kinematics are NOT Gazebo physics."""
import json,math,time
from pathlib import Path
from combat_rules_3v3 import Combat3v3,wrap
from tactics import TacticalController,distance

def main():
    g=Combat3v3();c=TacticalController(g.cfg)
    p={n:((i%3-1)*4,-4 if i<3 else 4,math.pi/2 if i<3 else -math.pi/2) for i,n in enumerate(g.names)}
    states=[];dt=.1;start=time.monotonic()
    for k in range(901):
        t=k*dt;u,f,m=c.step(p,g.hp,t)
        states.append(dict(t=round(t,2),pose=p.copy(),hp=g.hp.copy(),tactics=m,bullets=[b.copy() for b in g.bullets]))
        if g.done:break
        for n,target in f.items():g.fire(n,p[n],t,target)
        q={}
        for n,(x,y,a) in p.items():
            v,w=u[n] if g.hp[n]>0 else (0,0)
            if abs(w)>1e-8:x+=v/w*(math.sin(a+w*dt)-math.sin(a));y+=v/w*(-math.cos(a+w*dt)+math.cos(a))
            else:x+=v*math.cos(a)*dt;y+=v*math.sin(a)*dt
            q[n]=(max(-7.2,min(7.2,x)),max(-7.2,min(7.2,y)),wrap(a+w*dt))
        # Simple reject-overlap for preview, without Gazebo contact/friction dynamics.
        for i,n in enumerate(g.names):
            for other in g.names[i+1:]:
                if distance(q[n],q[other])<.96:q[n]=p[n];q[other]=p[other]
        g.advance(p,q,dt,t+dt);p=q
    out=Path(__file__).parent/'preview_data.js'
    data=dict(engine='OFFLINE KINEMATIC ALGORITHM PREVIEW — NOT GAZEBO',winner=g.winner,completed=g.done,states=states,events=g.events,rules=vars(g.cfg))
    out.write_text('window.PREVIEW_DATA='+json.dumps(data,separators=(',',':'))+';',encoding='utf-8')
    (out.parent/'preview_metrics.json').write_text(json.dumps(dict(engine=data['engine'],duration=states[-1]['t'],winner=g.winner,hp=g.hp,events=len(g.events),states=len(states),compute_seconds=round(time.monotonic()-start,2)),indent=2))
    print((out.parent/'preview_metrics.json').read_text())
if __name__=='__main__':main()
