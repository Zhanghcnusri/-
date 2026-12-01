"""Read-only JES proposals from a shared XingYing frame."""

from functools import lru_cache
import importlib.util
from itertools import permutations
import math
import random
import time

import jes_course
from field_route import wrap


@lru_cache(maxsize=1)
def load_search(source):
    spec = importlib.util.spec_from_file_location('jes_search', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.evolve


def course_config(field, heading_b1):
    return {
        'pair_protocol': 2,
        'duel_protocol': 1,
        'bounds': field['bounds'], 'origin': field['origin'], 'matrix': field['matrix'],
        'azimuth': field['azimuth'], 'speed': jes_course.SPEED,
        'duel': {
            'zone_names': list(jes_course.DUEL_ZONE_NAMES),
            'rounds': len(jes_course.DUEL_ZONE_NAMES),
            'score': {'capture': 2, 'defend': 2, 'contested': 1},
        },
        'cars': {
            str(body): {
                'lane': lane, 'checkpoints': jes_course.checkpoints(body),
                'start': [.88 if body == 13 else 3.50, .45],
                'name': '31212' if body == 13 else '31181',
                'heading': field['heading'] if body == 13 else heading_b1,
            }
            for body, lane in jes_course.LANES.items()
        }
    }


def read_poses(payload, config, request_seconds):
    age = payload.get('frame_age_seconds')
    if (payload.get('fresh') is not True or type(payload.get('frame_number')) is not int
            or type(age) not in (int, float) or not 0 <= age <= .22
            or age + request_seconds > .30):
        raise ValueError('请等待新的动捕帧')
    origin, matrix = config['origin'], config['matrix']
    poses = {}
    for body, car in config['cars'].items():
        row = next((row for row in payload['rigid_bodies']
                    if row.get('id') == int(body) and row.get('name') == car['name']), {})
        xyz, quat = row.get('position_m'), row.get('quaternion_xyzw')
        if (row.get('fresh_pose_valid') is not True or car['heading'] is None
                or not isinstance(xyz,list) or len(xyz) != 3
                or not isinstance(quat,list) or len(quat) != 4
                or not all(type(v) in (int, float) and math.isfinite(v) for v in xyz+quat)
                or not .95 <= math.hypot(*quat) <= 1.05):
            raise ValueError(f"{car['name']} 位姿或车头标定待确认")
        dx, dy = xyz[0]-origin[0], xyz[1]-origin[1]
        xy = tuple(a*dx+b*dy for a,b in matrix)
        qx, qy, qz, qw = quat
        yaw = math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
        poses[int(body)] = (*xy,wrap(yaw+car['heading']-config['azimuth']))
    return poses


def _arrival_estimate(pose, target):
    """Estimate arrival time used only to select a duel station.

    The car-side planner remains authoritative for the actual route and stop
    time.  This estimate gives the attacker and defender a common, explainable
    decision signal before either vehicle is started.
    """
    distance = math.dist(pose[:2], target)
    if distance <= .05:
        return 0.0
    bearing = math.atan2(target[1]-pose[1], target[0]-pose[0])
    turn = min(abs(wrap(bearing-pose[2])), abs(wrap(bearing+math.pi-pose[2])))
    return distance/max(jes_course.SPEED, .01) + .35*turn


def recommend_duel(attacker, available, poses, source):
    """Choose one attack zone and the matching defensive intercept station.

    Both vehicles stay in their calibrated lanes.  The attacker claims a zone
    in its lane while the defender drives to the mirrored station in its own
    lane.  This creates a real shared objective without sending either car
    across the other's safety corridor, and the same zone/role model scales to
    team assignments later.
    """
    if attacker not in jes_course.PEER_BODY:
        raise ValueError('进攻方车辆无效')
    defender = jes_course.PEER_BODY[attacker]
    if not available:
        raise ValueError('没有剩余攻防区域')
    own, guard = poses[attacker], poses[defender]
    own_points = jes_course.duel_zones(attacker)
    guard_points = jes_course.duel_zones(defender)
    started = time.perf_counter()
    candidates = []
    for zone in available:
        attack_eta = _arrival_estimate(own, own_points[zone])
        defend_eta = _arrival_estimate(guard, guard_points[zone])
        # Prefer a zone the attacker can reach before the defender, while
        # retaining a small distance term so ties do not oscillate.
        margin = defend_eta - attack_eta
        value = margin - .08*attack_eta
        candidates.append((value, zone, attack_eta, defend_eta))
    _, zone, attack_eta, defend_eta = max(candidates)
    return {
        'attacker': attacker,
        'defender': defender,
        'zone': zone,
        'zone_name': jes_course.DUEL_ZONE_NAMES[zone],
        'attack': {'order': [zone], 'target': list(own_points[zone]),
                   'eta_s': round(attack_eta, 3)},
        'defense': {'order': [zone], 'target': list(guard_points[zone]),
                    'eta_s': round(defend_eta, 3)},
        'capture_margin_s': round(defend_eta-attack_eta, 3),
        'score': round(max(candidates)[0], 3),
        'elapsed_ms': round((time.perf_counter()-started)*1000, 1),
    }


def recommend(body, available, poses, source):
    own = poses[body]
    peer = jes_course.PEER_BODY[body]
    jes_course.validate_positions(body,own[:2],{peer: poses[peer][:2]})
    course = jes_course.checkpoints(body)
    points = [course[i] for i in available]
    rival_course = jes_course.checkpoints(peer)
    rival_distances = [math.dist(poses[peer][:2],rival_course[i]) for i in available]

    def arrival_cost(xy, yaw, point):
        distance = math.dist(xy,point)
        if distance <= .05:
            return 0.,yaw
        bearing = math.atan2(point[1]-xy[1],point[0]-xy[0])
        forward = .35*abs(wrap(bearing-yaw))
        reverse = .35*abs(wrap(bearing+math.pi-yaw))+.15*distance
        if reverse < forward:
            return distance+reverse,wrap(bearing+math.pi)
        return distance+forward,bearing

    def score(genes):
        xy, yaw = own[:2], own[2]
        cost = 12*(len(genes)-len(set(genes)))
        first = genes[0]
        # Discount the advantage of an easy point if the rival is already closer
        # to the equivalent station in the mirrored lane.
        cost += .25*max(0.,math.dist(xy,points[first])-rival_distances[first])
        for gene in genes:
            next_xy = points[gene]
            segment_cost,yaw = arrival_cost(xy,yaw,next_xy)
            cost += segment_cost
            xy = next_xy
        return -cost

    started = time.perf_counter()
    if len(points) == 1:
        genes = (0,)
        value = score(genes)
    else:
        value, genes = load_search(source)(score,len(points),len(points),random.Random(17))
    order = [available[gene] for gene in genes]
    # The first action must remain usable when the finite search misses a permutation.
    if len(set(order)) != len(order):
        value, genes = max((score(genes),genes) for genes in permutations(range(len(points))))
        order = [available[gene] for gene in genes]
    return dict(order=order, target=course[order[0]], score=round(value,3),
                elapsed_ms=round((time.perf_counter()-started)*1000,1))
