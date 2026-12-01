"""Bounded pose tracking for the R550 field map."""
import json
import math

from r550_supervised_check import MAX_LINEAR_SPEED
from field_route import (MIN_PEER_SEPARATION, PIVOT_TOL, POSITION_BRAKE, REVERSE_SPEED_LIMIT, YAW_RATE,
                         peer_clearance_excess, plan_route, within, wrap)
import jes_course

MIN_SPEED = .05
MIN_CRUISE_SPEED = .20
DEFAULT_SPEED = .50
POSE_AGE = .43
POSITION_TOL = .10
HEADING_TOL = math.radians(14)
JES_BRAKE_LOOKAHEAD = .35
JES_BRAKE_MARGIN = .02
DIRECTION_NAMES = {-1:'reverse',0:'pivot',1:'forward'}

class PoseJumpError(ValueError):
    pass


class PeerPoseError(ValueError):
    pass


def finite(value):
    return type(value) in (int, float) and -1e12 <= value <= 1e12


def same_heading(a, b):
    return abs(wrap(a-b)) <= HEADING_TOL


def parse_peer_poses(records, expected_ids=None):
    if not isinstance(records,list):
        raise PeerPoseError('其他车辆位姿缺失，无法确保 30 cm 间距')
    peers = {}
    for record in records:
        if not isinstance(record,dict) or type(record.get('id')) is not int:
            raise PeerPoseError('其他车辆位姿格式无效，无法确保 30 cm 间距')
        peer_id = record['id']
        xy = record.get('xy')
        if (record.get('valid') is not True or not isinstance(xy,list) or len(xy)!=2
                or not all(finite(value) for value in xy) or peer_id in peers):
            raise PeerPoseError('其他车辆位姿无效或过期，无法确保 30 cm 间距')
        peers[peer_id] = tuple(xy)
    if expected_ids is not None and set(peers) != set(expected_ids):
        raise PeerPoseError('其他车辆位姿不完整，无法确保 30 cm 间距')
    return peers


def sample_pose(payload, now, calibration):
    if not isinstance(payload, dict):
        raise ValueError('缺少有效动捕位姿')
    origin, matrix, azimuth = calibration['transform']
    xyz, quat = payload.get('position'), payload.get('quaternion')
    frame, age, clock = (payload.get(key) for key in ('frame', 'age', 'clock'))
    if (not isinstance(xyz, list) or len(xyz) != 3 or not all(finite(v) and abs(v) <= 1000 for v in xyz)
            or not isinstance(quat, list) or len(quat) != 4 or not all(finite(v) for v in quat)
            or not .95 <= math.hypot(*quat) <= 1.05 or type(frame) is not int or frame < 0
            or payload.get('body') != calibration['body'] or not finite(age)
            or not finite(clock) or not 0 <= age <= .22 or not 0 <= now-clock <= .40
            or age+now-clock >= POSE_AGE):
        raise ValueError('动捕位姿或通信时效不足')
    dx, dy = xyz[0]-origin[0], xyz[1]-origin[1]
    x, y = (a*dx+b*dy for a,b in matrix)
    qx,qy,qz,qw = quat
    yaw = math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
    return frame, now-(age+now-clock), (x,y), wrap(yaw+calibration['heading']-azimuth)


def load_calibration(folder):
    data = json.loads((folder/'field_navigation.json').read_text(encoding='utf-8'))
    if 'heading' not in data or not finite(data['heading']) or abs(data['heading']) > math.pi:
        raise ValueError('车头航向尚未标定')
    return dict(transform=(data['origin'],data['matrix'],data['azimuth']), bounds=data['bounds'],
                heading=data['heading'], body=data['body'])


def path_to(start, yaw, goal, goal_yaw, bounds):
    route,length = plan_route(start,yaw,goal,goal_yaw,bounds)
    return [point for leg in route for point in leg.points],length,route[-1].exit_yaw


class Navigation:
    def __init__(self, data, now, calibration, expired=None):
        goal = data.get('target')
        angle = data.get('heading_deg')
        cruise_speed = data.get('speed', DEFAULT_SPEED)
        rotate_only = data.get('rotate_only') is True
        if ((not rotate_only and (not isinstance(goal,list) or len(goal)!=2 or not all(finite(v) for v in goal)))
                or (angle is not None and (not finite(angle) or not -180 <= angle <= 180))
                or data.get('supervised') is not True):
            raise ValueError('请填写有效场地坐标和可选航向，并确认现场准备')
        if not finite(cruise_speed) or not MIN_CRUISE_SPEED <= cruise_speed <= MAX_LINEAR_SPEED:
            raise ValueError(f'到点移速须在 {MIN_CRUISE_SPEED:.2f}～{MAX_LINEAR_SPEED:.2f} m/s 之间')
        self.cruise_speed = float(cruise_speed)
        self.heading = None if angle is None else math.radians(angle)
        self.bounds = calibration['bounds']
        self.pose = sample_pose(data.get('pose'),now,calibration)
        self.peer_positions = parse_peer_poses(data.get('peers'))
        self.peer_ids = tuple(sorted(self.peer_positions))
        self.jes_body = calibration['body'] if data.get('jes_trial') is True else None
        if rotate_only:
            if self.heading is None or self.jes_body is not None or not within(self.bounds,self.pose[2]):
                raise ValueError('原地转向须指定航向，并在场地矩形内启动')
            goal = list(self.pose[2])
        self.goal = goal
        if self.jes_body is not None:
            lane = jes_course.LANES.get(self.jes_body)
            if (lane is None or not all(within(self.bounds, p) for p in lane)
                    or tuple(goal) not in jes_course.checkpoints(self.jes_body)
                    or angle is not None or self.cruise_speed != jes_course.SPEED):
                raise ValueError('JES 检查点、赛道标定或速度参数无效')
            jes_course.validate_positions(self.jes_body,self.pose[2],self.peer_positions)
            self.bounds = lane
        keepouts = [(x,y,MIN_PEER_SEPARATION) for x,y in self.peer_positions.values()]
        self.planning_diagnostics = {}
        route_bounds = (jes_course.planning_bounds(self.jes_body,self.pose[2])
                        if self.jes_body is not None else self.bounds)
        self.route,self.length = plan_route(self.pose[2],self.pose[3],goal,self.heading,
                                            route_bounds,expired,keepouts,self.planning_diagnostics,
                                            allow_pivot=True,
                                            cruise_speed=self.cruise_speed)
        pivot_seconds = 0.
        entry_yaw = self.pose[3]
        for leg in self.route:
            exit_yaw = wrap(leg.exit_yaw+(math.pi if leg.direction == -1 else 0.))
            if leg.direction == 0:
                pivot_seconds += abs(wrap(exit_yaw-entry_yaw))/YAW_RATE+3.
            entry_yaw = exit_yaw
        self.duration = min(90.,self.length/.085+4.+2.*(len(self.route)-1)+pivot_seconds)
        if self.jes_body is not None:
            self.duration = min(30.,self.duration)
        self.preview_path = [point for leg in self.route
                             for point in leg.points[::max(4,math.ceil(len(leg.points)/100))]+leg.points[-1:]]
        self.preview_legs = []
        for leg in self.route:
            stride = max(1,math.ceil(len(leg.points)/100))
            points = leg.points[::stride]
            if points[-1] != leg.points[-1]:
                points.append(leg.points[-1])
            segment = dict(direction=DIRECTION_NAMES[leg.direction],points=points)
            if leg.direction == 0:
                segment['heading_rad'] = leg.exit_yaw
            self.preview_legs.append(segment)
        directions = [leg.direction for leg in self.route if leg.direction != 0]
        self.route_switches = sum(a!=b for a,b in zip(directions,directions[1:]))
        self.route_pivots = len(self.route)-len(directions)
        self.outside_legs = [any(not within(self.bounds,point) for point in leg.points) for leg in self.route]
        self.initial_frame = self.pose[0]
        self.wait_until = now+.65
        self.index = 0
        self.leg_index = 0
        self.switch_started = None
        self.switch_low_since = None
        self.phase = 'running'
        self.reason = ''
        self.arrival_claimed = False
        self.last_pose_received = now
        self.max_pose_gap = 0.
        self.pose_updates = 0
        self.rejected_poses = 0
        self.peak_command_speed = 0.

    def refresh_start(self, payload, now, calibration, peer_records=None):
        latest = sample_pose(payload,now,calibration)
        if (latest[0] <= self.initial_frame
                or math.dist(self.pose[2],latest[2]) > .04
                or abs(wrap(self.pose[3]-latest[3])) > math.radians(8)):
            raise ValueError('规划后起点位姿已变化，请重新开始到点')
        peer_positions = parse_peer_poses(peer_records,self.peer_ids)
        if self.jes_body is not None:
            jes_course.validate_positions(self.jes_body,latest[2],peer_positions)
        if not self.outside_legs[0] and not within(self.bounds,latest[2]):
            raise ValueError('规划后起点已超出场地边界，请重新开始到点')
        keepouts = [(x,y,MIN_PEER_SEPARATION) for x,y in peer_positions.values()]
        route_points = self.remaining_route_points(0,0,latest[2])
        if peer_clearance_excess(route_points,keepouts) > 0.:
            raise ValueError('规划后其他车辆进入路线安全区，请重新开始到点')
        self.pose = latest
        self.initial_frame = latest[0]
        self.last_pose_received = now
        self.peer_positions = peer_positions

    def update(self, payload, now, calibration):
        candidate = sample_pose(payload, now, calibration)
        peer_positions = parse_peer_poses(payload.get('peers'),self.peer_ids)
        if candidate[0] <= self.pose[0] or candidate[1] <= self.pose[1]:
            return
        dt = candidate[1]-self.pose[1]
        if (math.dist(self.pose[2],candidate[2]) > .08+max(DEFAULT_SPEED,self.cruise_speed)*dt or
                abs(wrap(candidate[3]-self.pose[3])) > .35+.6*dt):
            raise PoseJumpError('动捕位置跳变')
        if self.pose_updates:
            self.max_pose_gap = max(self.max_pose_gap,now-self.last_pose_received)
        self.last_pose_received = now
        self.pose_updates += 1
        self.pose = candidate
        self.peer_positions = peer_positions

    def remaining_route_points(self, first_leg_index, first_point_index, position):
        points = [position]
        for leg_index in range(first_leg_index,len(self.route)):
            leg_points = self.route[leg_index].points
            start_index = first_point_index if leg_index == first_leg_index else 0
            points.extend(leg_points[start_index:])
        return points

    def command(self, now, stationary=None):
        frame,stamp,position,yaw = self.pose
        if frame <= self.initial_frame and now < self.wait_until:
            return (0.,0.),None,False
        if now-stamp >= POSE_AGE or frame <= self.initial_frame:
            return (0.,0.),'动捕位姿过期，已请求停车',False
        if self.jes_body is not None:
            try:
                jes_course.validate_positions(self.jes_body,position,self.peer_positions)
            except ValueError as exc:
                return (0.,0.),str(exc)+'，已请求停车',False
        leg = self.route[self.leg_index]
        path = leg.points
        endpoint = path[-1]
        distance = math.dist(position,endpoint)
        final_leg = self.leg_index == len(self.route)-1
        # Limit nearest-point search to the upcoming portion so a loop cannot skip a turn.
        nearest = min(range(self.index,min(self.index+14,len(path))),key=lambda i:math.dist(position,path[i]))
        self.index = nearest
        cross_track = math.dist(position,path[nearest])
        remaining_path = self.remaining_route_points(self.leg_index,nearest,position)
        peer_keepouts = [(x,y,MIN_PEER_SEPARATION) for x,y in self.peer_positions.values()]
        if peer_clearance_excess(remaining_path,peer_keepouts) > 0.:
            return (0.,0.),'其他车辆进入路线规划安全区，已请求停车',False
        inside = within(self.bounds,position)
        if not inside:
            nearby = path[max(0,nearest-4):nearest+5]
            if (not self.outside_legs[self.leg_index] or cross_track > .12
                    or all(within(self.bounds,point) for point in nearby)):
                return (0.,0.),'车辆偏离规划的场外路段，已请求停车',False
        pivot_error = None
        if leg.direction == 0:
            if distance > POSITION_TOL or (final_leg and math.dist(position,self.goal) > POSITION_TOL):
                return (0.,0.),'原地转向时定位点偏离，已请求停车',False
            pivot_error = wrap(leg.exit_yaw-yaw)
        if self.switch_started is not None:
            if now-self.switch_started > 2.5:
                return (0.,0.),'切换路线段前未确认停稳，已请求停车',False
            self.switch_low_since = (self.switch_low_since or now) if stationary else None
            if self.switch_low_since is not None and now-self.switch_low_since >= .18:
                if pivot_error is None or abs(pivot_error) <= PIVOT_TOL:
                    self.leg_index += 1
                    self.index = 0
                self.switch_started = self.switch_low_since = None
            return (0.,0.),None,False
        if pivot_error is not None:
            if abs(pivot_error) <= PIVOT_TOL:
                if final_leg:
                    return (0.,0.),'已对准目标航向，正在停车',True
                self.switch_started = now
                return (0.,0.),None,False
            angular = max(-YAW_RATE,min(YAW_RATE,1.45*pivot_error))
            return (0.,angular),None,False

        arrives_position = final_leg or (
            self.leg_index == len(self.route)-2 and self.route[-1].direction == 0)
        at_end = nearest >= len(path)-4
        brake_at = POSITION_BRAKE if arrives_position else .048
        if distance <= brake_at and at_end and (inside or not arrives_position):
            if final_leg:
                reached = self.heading is None or same_heading(yaw,self.heading)
                return (0.,0.),('进入目标容差，正在停车' if reached else '已接近目标，航向未达容差'),reached
            if arrives_position and abs(wrap(self.route[-1].exit_yaw-yaw)) <= PIVOT_TOL:
                return (0.,0.),'位置和航向均已进入容差，正在停车',True
            self.switch_started = now
            return (0.,0.),None,False
        if cross_track > .16:
            return (0.,0.),'偏离规划曲线，已请求停车',False
        lookahead = .22
        aim = next((p for p in path[nearest:] if math.dist(position,p) >= lookahead),None)
        if aim is None:
            extend = max(.04,lookahead-distance)
            aim = (endpoint[0]+extend*math.cos(leg.exit_yaw),endpoint[1]+extend*math.sin(leg.exit_yaw))
        travel_yaw = yaw if leg.direction == 1 else wrap(yaw+math.pi)
        error = wrap(math.atan2(aim[1]-position[1],aim[0]-position[0])-travel_yaw)
        entering_at_target = arrives_position and not inside and distance <= POSITION_TOL
        if abs(error) > math.radians(64) or (nearest == len(path)-1 and not entering_at_target):
            if not final_leg and (inside or not arrives_position) and distance <= .09:
                self.switch_started = now
                return (0.,0.),None,False
            return (0.,0.),'实车偏离可跟踪路线，已请求停车',False
        curvature = 1.35*2*math.sin(error)/max(.17,math.dist(position,aim))
        remaining = max(distance, math.dist(position,path[min(nearest+1,len(path)-1)]))
        clearance = min(min(v-low,high-v) for low,high,v in zip(*self.bounds,position))
        boundary_speed = .15+.70*max(0.,clearance) if clearance < .50 else DEFAULT_SPEED+clearance-.50
        peer_distance = min((math.dist(position,xy) for xy in self.peer_positions.values()),default=math.inf)
        peer_clearance = peer_distance-MIN_PEER_SEPARATION
        peer_speed = (.15+.70*max(0.,peer_clearance) if peer_clearance < .50
                      else DEFAULT_SPEED+peer_clearance-.50)
        peer_speed = min(peer_speed,max(MIN_SPEED,1.4*peer_clearance))
        cruise = self.cruise_speed if leg.direction == 1 else min(self.cruise_speed,REVERSE_SPEED_LIMIT)
        speed = min(cruise,boundary_speed,peer_speed,max(.14,1.05*(remaining-.05)),
                    YAW_RATE/max(abs(curvature),1e-6))
        if self.jes_body is not None:
            # Use the outward component along each axis and account for the age
            # of the last measured pose in the distance needed to stop.
            horizon = JES_BRAKE_LOOKAHEAD + max(0.,now-stamp)
            for value, component, low, high in zip(
                    position, (math.cos(travel_yaw),math.sin(travel_yaw)), *self.bounds):
                clearance = high-value if component > 0 else value-low
                if abs(component) > .05:
                    speed = min(speed,(clearance-JES_BRAKE_MARGIN)/(horizon*abs(component)))
            if speed < MIN_SPEED:
                return (0.,0.),'接近 JES 赛道边界，已提前停车',False
        self.peak_command_speed = max(self.peak_command_speed,speed)
        steering = speed*curvature
        return (leg.direction*speed,max(-YAW_RATE,min(YAW_RATE,steering))),None,False

    def stopping(self, reason, arrived=False):
        if self.phase == 'running':
            self.phase = 'stopping'
            self.reason = reason
            self.arrival_claimed = arrived

    def settled(self, now):
        if self.phase != 'stopping':
            return
        _,stamp,position,yaw = self.pose
        if self.arrival_claimed and now-stamp < POSE_AGE and math.dist(position,self.goal) <= POSITION_TOL and (
                self.heading is None or same_heading(yaw,self.heading)) and within(self.bounds,position) and all(
                math.dist(position,xy) >= MIN_PEER_SEPARATION for xy in self.peer_positions.values()):
            self.phase,self.reason = 'reached','已到达目标并确认停稳'
        else:
            self.phase = 'stopped'
            if self.arrival_claimed:
                self.reason = '已停稳，最终动捕位姿未通过到点复核'

    def status(self, now):
        peer_distances = [math.dist(self.pose[2],xy) for xy in self.peer_positions.values()]
        minimum_peer_distance = min(peer_distances) if peer_distances else None
        return dict(phase=self.phase,reason=self.reason,target=self.goal,
                    direction=DIRECTION_NAMES[self.route[self.leg_index].direction],
                    route_legs=len(self.route),route_leg=self.leg_index+1,
                    route_length_m=round(self.length,2),
                    route_switches=self.route_switches,route_pivots=self.route_pivots,
                    peer_clearance_m=MIN_PEER_SEPARATION,
                    planning=self.planning_diagnostics,
                    route_includes_outside=any(self.outside_legs),
                    switching=self.switch_started is not None,
                    cruise_speed_m_s=self.cruise_speed,
                    target_heading_rad=self.heading,
                    pose_age_ms=round((now-self.pose[1])*1000),
                    pose_updates=self.pose_updates,rejected_poses=self.rejected_poses,
                    max_pose_gap_ms=round(self.max_pose_gap*1000),
                    peak_command_speed=self.peak_command_speed,
                    goal_error_m=round(math.dist(self.pose[2],self.goal),4),
                    goal_heading_error_deg=None if self.heading is None else
                    round(abs(math.degrees(wrap(self.pose[3]-self.heading))),1),
                    peer_positions=[dict(id=peer_id,xy=list(xy))
                                    for peer_id,xy in sorted(self.peer_positions.items())],
                    minimum_peer_distance_m=(None if minimum_peer_distance is None
                                             else round(minimum_peer_distance,3)),
                    path=self.preview_path,path_legs=self.preview_legs)
