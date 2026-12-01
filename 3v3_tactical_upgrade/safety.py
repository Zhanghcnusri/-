"""Shared robot separation layer for JES, MARL and offline replay.

One grid cell is 1 m. The car's conservative planar bounding radius is
sqrt(0.41**2 + 0.415**2) = 0.583 m, including wheels. Therefore the
required centre spacing is 2*radius + 1.0 m = 2.17 m (rounded upward).
"""
import itertools
import math
from combat_rules_3v3 import wrap

GRID_CELL = 1.0
BODY_RADIUS = math.hypot(.41, .415)
MIN_CENTER_DISTANCE = 2.18
CAUTION_DISTANCE = 2.65

def center_distance(a, b): return math.hypot(a[0]-b[0], a[1]-b[1])
def minimum_pair(poses):
    return min(((center_distance(poses[a],poses[b]),a,b) for a,b in itertools.combinations(poses,2)),default=(math.inf,None,None))

def step_pose(p,u,dt):
    x,y,yaw=p;v,w=u
    if abs(w)>1e-9:
        x+=v/w*(math.sin(yaw+w*dt)-math.sin(yaw))
        y+=v/w*(math.cos(yaw)-math.cos(yaw+w*dt))
    else:
        x+=v*dt*math.cos(yaw);y+=v*dt*math.sin(yaw)
    return x,y,wrap(yaw+w*dt)

def pair_min_during(p,q,u,v,horizon=.32):
    """Sample relative unicycle paths, including both endpoints."""
    return min(center_distance(step_pose(p,u,horizon*k/8),step_pose(q,v,horizon*k/8)) for k in range(9))

def safe_joint_commands(poses, commands, hp, t, horizon=.32):
    """Brake lower priority car first, then brake both if necessary.

    The filter prevents a newly commanded closure below MIN_CENTER_DISTANCE
    in its kinematic prediction. Actual Gazebo dynamics must still be measured.
    """
    out={n:commands.get(n,(0.,0.)) if hp.get(n,0)>0 else (0.,0.) for n in poses}
    yielded=[]; pairs=[]
    order=sorted(poses)
    phase=int(t/2)%len(order) if order else 0
    rank={n:(i-phase)%len(order) for i,n in enumerate(order)}
    for _ in range(len(order)*2):
        changed=False
        for a,b in itertools.combinations(order,2):
            d=center_distance(poses[a],poses[b])
            pred=pair_min_during(poses[a],poses[b],out[a],out[b],horizon)
            threshold=MIN_CENTER_DISTANCE if d>=MIN_CENTER_DISTANCE else d-.005
            if pred>=threshold-1e-9:continue
            priority=a if rank[a]<rank[b] else b
            low=b if priority==a else a
            candidates=[low,priority]
            for n in candidates:
                if abs(out[n][0])<1e-9:continue
                old=out[n]
                out[n]=(0.,old[1] if abs(old[1])>.35 else (1 if int(n[-1])%2 else -1)*1.4)
                other=b if n==a else a
                if pair_min_during(poses[a],poses[b],out[a],out[b],horizon)>=threshold-1e-9:
                    yielded.append(n);pairs.append((a,b));changed=True;break
                # Keep brake and check the other car on the next iteration.
                yielded.append(n);pairs.append((a,b));changed=True
                break
        if not changed:break
    # A pair can begin inside the required envelope (e.g. after a physics
    # contact). In that case rotation-only commands prevent further closing.
    for a,b in itertools.combinations(order,2):
        d=center_distance(poses[a],poses[b]);limit=MIN_CENTER_DISTANCE if d>=MIN_CENTER_DISTANCE else d-.005
        if pair_min_during(poses[a],poses[b],out[a],out[b],horizon)<limit-1e-9:
            for n in (a,b):out[n]=(0.,out[n][1])
            yielded.extend((a,b));pairs.append((a,b))
    return out,dict(yielding=sorted(set(yielded)),yield_pairs=sorted(set(pairs)),measured_min=round(minimum_pair(poses)[0],3),required_center=MIN_CENTER_DISTANCE,required_edge=GRID_CELL)
