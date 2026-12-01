"""Plan bounded forward, reverse and in-place rotation segments for the R550."""

from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
import math
import time

TURN_RADIUS = .78
STEP = .26
POINT_SPACING = .035
MIN_PEER_SEPARATION = .30
POSITION_BRAKE = .065
PIVOT_TOL = math.radians(6)
YAW_RATE = .30
REVERSE_SPEED_LIMIT = .32


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def within(bounds, point):
    return all(a-1e-8 <= v <= b+1e-8 for a,b,v in zip(*bounds,point))


def containing_bounds(bounds, points):
    low,high = map(list,bounds)
    for x,y in points:
        low[0],low[1] = min(low[0],x),min(low[1],y)
        high[0],high[1] = max(high[0],x),max(high[1],y)
    return low,high


@dataclass
class Leg:
    direction: int  # -1 for reverse, 0 for in-place rotation, 1 for forward.
    points: list
    exit_yaw: float


@dataclass
class Node:
    x: float
    y: float
    yaw: float
    direction: int
    cost: float
    length: float
    parent: object = None
    points: tuple = ()


def cubic(start, first, second, finish, samples):
    points = []
    for i in range(samples+1):
        t = i/samples
        u = 1-t
        points.append(tuple(u**3*a+3*u*u*t*b+3*u*t*t*c+t**3*d
                            for a,b,c,d in zip(start,first,second,finish)))
    return points


def connector(start, yaw, goal, goal_yaw, direction, bounds, curvature_limit,
              thorough=False, keepouts=()):
    distance = math.dist(start, goal)
    if distance < .05:
        return None
    flip = 0. if direction == 1 else math.pi
    bearing = math.atan2(goal[1]-start[1], goal[0]-start[0])
    entry_yaw = wrap(yaw+flip)
    exit_yaw = bearing if goal_yaw is None else wrap(goal_yaw+flip)
    if max(abs(wrap(entry_yaw-bearing)),abs(wrap(exit_yaw-bearing))) > math.radians(75):
        return None
    lengths = ((.24,.33,.42),(.24,.33,.42)) if thorough else ((.33,.45),(.30,.40))
    choices = []
    for entry in lengths[0]:
        for exit in lengths[1]:
            first = tuple(a+distance*entry*f(entry_yaw) for a,f in zip(start,(math.cos,math.sin)))
            second = tuple(a-distance*exit*f(exit_yaw) for a,f in zip(goal,(math.cos,math.sin)))
            points = cubic(start,first,second,goal,max(10,math.ceil(distance/.032)))
            if route_score(bounds,points,0.,direction,keepouts)[0] != 0.:
                continue
            headings = []
            spans = []
            for a,b in zip(points,points[1:]):
                headings.append(math.atan2(b[1]-a[1],b[0]-a[0]))
                spans.append(math.dist(a,b))
            if max(abs(wrap(b-a))/max(s,.001) for a,b,s in zip(headings,headings[1:],spans)) <= curvature_limit:
                choices.append((sum(spans),Leg(direction,points,exit_yaw)))
    return min(choices,key=lambda choice:choice[0]) if choices else None


def arc_sweep(start, finish, turn):
    rotation = (turn*(finish-start))%math.tau
    return 0. if rotation > math.tau-1e-8 else rotation


def arc_points(center, start, rotation, turn):
    if rotation <= 1e-8:
        return []
    count = math.ceil(TURN_RADIUS*rotation/POINT_SPACING)
    points = []
    for i in range(1,count+1):
        angle = start+turn*rotation*i/count
        points.append((center[0]+TURN_RADIUS*math.cos(angle),center[1]+TURN_RADIUS*math.sin(angle)))
    return points


def line_points(start, finish):
    count = max(1,math.ceil(math.dist(start,finish)/POINT_SPACING))
    return [tuple(a+(b-a)*i/count for a,b in zip(start,finish)) for i in range(1,count)]+[tuple(finish)]


def outside_distance(bounds, point):
    return max(max(lo-v,v-hi,0.) for lo,hi,v in zip(*bounds,point))


def point_segment_distance(point, start, finish):
    dx,dy = finish[0]-start[0],finish[1]-start[1]
    length_squared = dx*dx+dy*dy
    if length_squared <= 1e-12:
        return math.dist(point,start)
    fraction = max(0.,min(1.,((point[0]-start[0])*dx+(point[1]-start[1])*dy)/length_squared))
    projection = (start[0]+fraction*dx,start[1]+fraction*dy)
    return math.dist(point,projection)


def peer_clearance_excess(points, keepouts):
    if not keepouts or not points:
        return 0.
    segments = list(zip(points,points[1:])) or [(points[0],points[0])]
    return max(max(radius-min(point_segment_distance((center_x,center_y),start,finish)
                             for start,finish in segments),0.)
               for center_x,center_y,radius in keepouts)


def route_score(bounds, points, length, direction, keepouts=()):
    outside = max(outside_distance(bounds,p) for p in points)
    excess = max(round(outside,8),peer_clearance_excess(points,keepouts))
    return excess,length*(1.15 if direction == -1 else 1.)


def pivot_line(start, yaw, goal, direction):
    bearing = math.atan2(goal[1]-start[1],goal[0]-start[0])
    heading = wrap(bearing+math.pi) if direction == -1 else bearing
    legs = []
    if abs(wrap(heading-yaw)) > PIVOT_TOL:
        legs.append(Leg(0,[start],heading))
    legs.append(Leg(direction,[start,*line_points(start,goal)],bearing))
    return legs


def estimated_seconds(route, yaw, cruise_speed):
    seconds = 0.
    for index, leg in enumerate(route):
        if leg.direction == 0:
            turn = abs(wrap(leg.exit_yaw-yaw))
            if turn > PIVOT_TOL:
                seconds += turn/YAW_RATE+(.18 if index else 0.)
            yaw = leg.exit_yaw
            continue
        if index:
            seconds += .18
        speed = min(REVERSE_SPEED_LIMIT,cruise_speed) if leg.direction == -1 else cruise_speed
        previous_bearing = None
        for first, second in zip(leg.points,leg.points[1:]):
            distance = math.dist(first,second)
            if distance < 1e-8:
                continue
            bearing = math.atan2(second[1]-first[1],second[0]-first[0])
            turn = abs(wrap(bearing-previous_bearing)) if previous_bearing is not None else 0.
            seconds += max(distance/speed,turn/YAW_RATE)
            previous_bearing = bearing
        yaw = wrap(leg.exit_yaw+(math.pi if leg.direction == -1 else 0.))
    return seconds


def tangent_route(start, yaw, goal, bounds, keepouts=()):
    """Connect a point by a minimum-radius turn and a tangent straight."""
    radius = TURN_RADIUS
    best = None
    for direction in (1,-1):
        travel_yaw = wrap(yaw+(math.pi if direction == -1 else 0.))
        for turn in (1,-1):
            cx = start[0]-turn*radius*math.sin(travel_yaw)
            cy = start[1]+turn*radius*math.cos(travel_yaw)
            dx,dy = goal[0]-cx,goal[1]-cy
            distance = math.hypot(dx,dy)
            # The two turning circles touch at the starting point. Every
            # distinct goal lies on or outside at least one of them.
            if distance < radius-1e-9:
                continue
            radial = travel_yaw-turn*math.pi/2
            tangent_offset = math.acos(min(1.,radius/max(distance,1e-12)))
            bearing = math.atan2(dy,dx)
            for angle in (bearing-tangent_offset,bearing+tangent_offset):
                tx,ty = cx+radius*math.cos(angle),cy+radius*math.sin(angle)
                exit_yaw = wrap(angle+turn*math.pi/2)
                if (goal[0]-tx)*math.cos(exit_yaw)+(goal[1]-ty)*math.sin(exit_yaw) < -1e-8:
                    continue
                rotation = arc_sweep(radial,angle,turn)
                arc_length = radius*rotation
                line_length = math.hypot(goal[0]-tx,goal[1]-ty)
                points = [start,*arc_points((cx,cy),radial,rotation,turn),
                          *line_points((tx,ty),goal)]
                points[-1] = tuple(goal)
                length = arc_length+line_length
                score = route_score(bounds,points,length,direction,keepouts)
                if best is None or score < best[0]:
                    best = (score,length,Leg(direction,points,exit_yaw))
    return best


def tangent_pose_route(start, yaw, goal, exit_yaw, direction, bounds, keepouts=()):
    """Connect two oriented poses using two arcs and their common tangent."""
    radius = TURN_RADIUS
    travel_yaw = wrap(yaw+(math.pi if direction == -1 else 0.))
    best = None
    for first_turn in (1,-1):
        c1 = (start[0]-first_turn*radius*math.sin(travel_yaw),
              start[1]+first_turn*radius*math.cos(travel_yaw))
        for last_turn in (1,-1):
            c2 = (goal[0]-last_turn*radius*math.sin(exit_yaw),
                  goal[1]+last_turn*radius*math.cos(exit_yaw))
            dx,dy = c2[0]-c1[0],c2[1]-c1[1]
            distance = math.hypot(dx,dy)
            offset = radius*(last_turn-first_turn)
            if distance < abs(offset):
                continue
            heading = (travel_yaw if distance < 1e-8 else
                       math.atan2(dy,dx)-math.asin(offset/distance))
            a1,b1 = travel_yaw-first_turn*math.pi/2,heading-first_turn*math.pi/2
            a2,b2 = heading-last_turn*math.pi/2,exit_yaw-last_turn*math.pi/2
            sweep1,sweep2 = arc_sweep(a1,b1,first_turn),arc_sweep(a2,b2,last_turn)
            tangent1 = (c1[0]+radius*math.cos(b1),c1[1]+radius*math.sin(b1))
            tangent2 = (c2[0]+radius*math.cos(a2),c2[1]+radius*math.sin(a2))
            length = radius*(sweep1+sweep2)+math.dist(tangent1,tangent2)
            points = [start,*arc_points(c1,a1,sweep1,first_turn),
                      *line_points(tangent1,tangent2),*arc_points(c2,a2,sweep2,last_turn)]
            points[-1] = tuple(goal)
            score = route_score(bounds,points,length,direction,keepouts)
            if best is None or score < best[0]:
                best = (score,length,Leg(direction,points,exit_yaw))
    return best


def boundary_approach(start, yaw, goal, bounds, search_bounds, keepouts=()):
    outward = tuple(-1. if v-lo < .04 else 1. if hi-v < .04 else 0.
                    for lo,hi,v in zip(*bounds,goal))
    if outward == (0.,0.):
        return None
    exit_yaw = math.atan2(outward[1],outward[0])
    retreat = .38
    staging = (goal[0]-retreat*math.cos(exit_yaw),goal[1]-retreat*math.sin(exit_yaw))
    if not within(bounds,staging):
        return None
    choices = []
    for direction in (1,-1):
        heading = exit_yaw+(math.pi if direction == -1 else 0.)
        smooth = connector(start,yaw,staging,heading,direction,search_bounds,1.18,
                           thorough=True,keepouts=keepouts)
        if smooth is not None:
            length,leg = smooth
            choices.append((route_score(search_bounds,leg.points,length,direction,keepouts),length,leg))
        else:
            candidate = tangent_pose_route(start,yaw,staging,exit_yaw,direction,search_bounds,keepouts)
            if candidate is not None:
                choices.append(candidate)
    if not choices:
        return None
    score,length,leg = min(choices,key=lambda option:option[0])
    if score[0] != 0.:
        return None
    leg.points.extend(line_points(staging,goal))
    if route_score(search_bounds,leg.points,length+retreat,leg.direction,keepouts)[0] != 0.:
        return None
    return [leg],length+retreat


def advance(node, direction, curvature, bounds, step, keepouts=()):
    x,y,yaw = node.x,node.y,node.yaw
    points = []
    previous = (x,y)
    for i in range(1,7):
        distance = direction*step*i/6
        angle = yaw+distance*curvature
        if curvature:
            point = (x+(math.sin(angle)-math.sin(yaw))/curvature,
                     y+(math.cos(yaw)-math.cos(angle))/curvature)
        else:
            point = (x+distance*math.cos(yaw),y+distance*math.sin(yaw))
        if (not within(bounds,point)
                or peer_clearance_excess((previous,point),keepouts) > 0.):
            return None
        points.append(point)
        previous = point
    switching = node.direction != 0 and node.direction != direction
    cost = node.cost+step+.36*switching+.025*(direction == -1)+.015*bool(curvature)
    return Node(*points[-1],wrap(angle),direction,cost,node.length+step,node,tuple(points))


def search_key(node):
    return (round(node.x/.12),round(node.y/.12),round(node.yaw/math.tau*24)%24,node.direction)


def collect_route(node, tail):
    legs = [tail]
    while node.parent is not None:
        heading = wrap(node.yaw+(math.pi if node.direction == -1 else 0))
        legs.append(Leg(node.direction,[(node.parent.x,node.parent.y),*node.points],heading))
        node = node.parent
    route = []
    for leg in reversed(legs):
        if route and route[-1].direction == leg.direction:
            route[-1].points.extend(leg.points[1:])
            route[-1].exit_yaw = leg.exit_yaw
        else:
            route.append(leg)
    return route


def plan_route(start, yaw, goal, goal_yaw, bounds, expired=None, keepouts=(), diagnostics=None,
               *, allow_pivot=False, cruise_speed=.50):
    started = time.perf_counter()
    expanded_nodes = 0
    terminal_yaw = goal_yaw if allow_pivot else None
    if allow_pivot:
        goal_yaw = None

    def record(method):
        if diagnostics is not None:
            diagnostics.update(method=method,expanded_nodes=expanded_nodes,
                               elapsed_ms=round((time.perf_counter()-started)*1000,1))

    def with_finish_heading(route):
        if terminal_yaw is not None and route[-1].direction != 0:
            return [*route,Leg(0,[route[-1].points[-1]],terminal_yaw)]
        return route

    def finish(route, length, method):
        route = with_finish_heading(route)
        record(method)
        if diagnostics is not None:
            diagnostics['estimated_motion_seconds'] = round(estimated_seconds(route,yaw,cruise_speed),2)
        return route,length

    def fail(message, method='no_path'):
        record(method)
        elapsed_ms = round((time.perf_counter()-started)*1000)
        raise ValueError(f'{message}（规划 {elapsed_ms} ms，搜索 {expanded_nodes} 个节点）')

    if not within(bounds,goal):
        fail('目标须位于场地矩形内或边线上')
    if peer_clearance_excess((start,),keepouts) > 0. or peer_clearance_excess((goal,),keepouts) > 0.:
        fail(f'起点或目标进入其他车辆 {MIN_PEER_SEPARATION:.2f} m 规划安全区','peer_clearance')
    search_bounds = containing_bounds(bounds,(start,))
    distance = math.dist(start,goal)
    if (distance <= POSITION_BRAKE and within(bounds,start)
            and (goal_yaw is None or abs(wrap(yaw-goal_yaw)) <= math.radians(14))):
        if terminal_yaw is not None:
            return finish([Leg(0,[start],terminal_yaw)],0.,'in_place_heading')
        return finish([Leg(1,[start],yaw)],0.,'already_at_goal')

    if allow_pivot and within(bounds,start):
        candidates = []
        if peer_clearance_excess((start,goal),keepouts) == 0.:
            for direction in (1,-1):
                route = pivot_line(start,yaw,goal,direction)
                candidates.append((route,distance,'pivot_line'))
        for direction, curvature_limit in ((1,.95),(-1,1.18)):
            if expired is not None and expired():
                break
            smooth = connector(start,yaw,goal,None,direction,bounds,curvature_limit,
                               keepouts=keepouts)
            if smooth is not None:
                length,leg = smooth
                candidates.append(([leg],length,'smooth_forward' if direction == 1 else 'smooth_reverse'))
        if candidates:
            route,length,method = min(candidates,key=lambda c:
                                      estimated_seconds(with_finish_heading(c[0]),yaw,cruise_speed))
            return finish(route,length,method)

    if goal_yaw is None and distance > 6.:
        # Avoid evaluating nine dense cubic candidates for a long entry leg.
        (excess,_),length,leg = tangent_route(start,yaw,goal,search_bounds,keepouts)
        if excess == 0.:
            return finish([leg],length,'direct_tangent')
        fail('场地边界及其他车辆间距内未找到可行驶路线')

    if goal_yaw is None and distance >= .50:
        approach = boundary_approach(start,yaw,goal,bounds,search_bounds,keepouts)
        if approach is not None:
            return finish(approach[0],approach[1],'boundary_approach')

    forward = connector(start,yaw,goal,goal_yaw,1,search_bounds,.95,
                        thorough=True,keepouts=keepouts)
    if forward:
        length,leg = forward
        return finish([leg],length,'smooth_forward')
    reverse = connector(start,yaw,goal,goal_yaw,-1,search_bounds,1.18,
                        thorough=True,keepouts=keepouts)
    if reverse:
        length,leg = reverse
        return finish([leg],length,'smooth_reverse')

    tangent = tangent_route(start,yaw,goal,search_bounds,keepouts) if goal_yaw is None else None
    if tangent is not None:
        (excess,_),length,leg = tangent
        if excess == 0.:
            return finish([leg],length,'direct_tangent')

    pose_tangent = None
    if goal_yaw is not None:
        # Keep a complete fixed-curvature pose route as a fallback to sampled search.
        for direction in (1,-1):
            travel_yaw = wrap(goal_yaw+(math.pi if direction == -1 else 0.))
            candidate = tangent_pose_route(start,yaw,goal,travel_yaw,direction,search_bounds,keepouts)
            if (candidate is not None and candidate[0][0] == 0.
                    and (pose_tangent is None or candidate[0] < pose_tangent[0])):
                pose_tangent = candidate

    root = Node(*start,yaw,0,0.,0.)
    order = count()
    queue = [(0.,next(order),root)]
    best = {search_key(root):0.}
    search_limit = 5000 if goal_yaw is not None else 1800
    for _ in range(search_limit):
        if expired is not None and expired():
            fallback = tangent if tangent is not None else pose_tangent
            if fallback is not None and fallback[0][0] == 0.:
                return finish([fallback[2]],fallback[1],'timeout_geometric_fallback')
            fail('路径计算已超时，未启动','timeout')
        if not queue:
            break
        _,_,node = heappop(queue)
        if node.cost > best[search_key(node)]:
            continue
        expanded_nodes += 1
        remaining = math.dist((node.x,node.y),goal)
        if node.parent is not None and remaining <= 2.6:
            # Connect in the current gear first to avoid a stop just before the target.
            if remaining >= .10:
                tail = connector((node.x,node.y),node.yaw,goal,goal_yaw,node.direction,
                                 search_bounds,1.22,keepouts=keepouts)
                if tail and node.length+tail[0] <= 8.:
                    return finish(collect_route(node,tail[1]),node.length+tail[0],
                                  'search_with_smooth_tail')

            if goal_yaw is not None:
                tails = []
                for direction in (node.direction,-node.direction):
                    exit_yaw = wrap(goal_yaw+(math.pi if direction == -1 else 0.))
                    tail = tangent_pose_route((node.x,node.y),node.yaw,goal,exit_yaw,
                                              direction,search_bounds,keepouts)
                    if tail and tail[0][0] == 0. and node.length+tail[1] <= 8.:
                        gear_change = direction != node.direction
                        score = tail[0][1]+(.36 if gear_change else 0.)
                        tails.append((score,tail))
                if tails:
                    _,tail = min(tails,key=lambda candidate:candidate[0])
                    return finish(collect_route(node,tail[2]),node.length+tail[1],
                                  'search_with_pose_tail')
        if node.length >= 6.:
            continue
        for direction in (1,-1):
            for curvature in (0.,1/TURN_RADIUS,-1/TURN_RADIUS):
                next_node = advance(node,direction,curvature,search_bounds,STEP,keepouts)
                if next_node is None:
                    next_node = advance(node,direction,curvature,search_bounds,STEP/2,keepouts)
                if next_node is None:
                    continue
                key = search_key(next_node)
                if next_node.cost >= best.get(key,math.inf):
                    continue
                best[key] = next_node.cost
                remaining = math.dist((next_node.x,next_node.y),goal)
                bearing = math.atan2(goal[1]-next_node.y,goal[0]-next_node.x)
                angle = abs(wrap(bearing-next_node.yaw))
                orientation = min(angle,math.pi-angle)
                if goal_yaw is not None:
                    heading_error = abs(wrap(goal_yaw-next_node.yaw))
                    priority = (next_node.cost+1.65*remaining+.37*orientation
                                +TURN_RADIUS*heading_error)
                else:
                    priority = next_node.cost+1.65*remaining+.37*orientation
                heappush(queue,(priority,next(order),next_node))
    if tangent is not None and tangent[0][0] == 0.:
        return finish([tangent[2]],tangent[1],'search_tangent_fallback')
    if pose_tangent is not None and pose_tangent[0][0] == 0.:
        return finish([pose_tangent[2]],pose_tangent[1],'search_pose_fallback')
    if goal_yaw is not None:
        fail('场地边界及其他车辆间距约束内未找到满足指定终点航向的路线')
    fail('场地边界及其他车辆间距约束内未找到可行驶路线')
