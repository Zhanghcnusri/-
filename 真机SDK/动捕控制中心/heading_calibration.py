"""Estimate the body-to-nose yaw from signed straight-line XingYing tracks."""
from collections import deque
import json
import math
from pathlib import Path
import statistics
import threading
import time
from uuid import uuid4


B1_FILE = Path(__file__).with_name('heading_31181.json')
B1_BODY = 17
B1_IP = '192.168.31.181'
MOCAP_URL = 'http://127.0.0.1:18877/api/status'


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def circular_mean(angles):
    return math.atan2(sum(map(math.sin, angles)), sum(map(math.cos, angles)))


def read_b1_record():
    try:
        record = json.loads(B1_FILE.read_text(encoding='utf-8'))
        if record['body'] == B1_BODY and record['robot'] == B1_IP and isinstance(record['tracks'], dict):
            return record
    except (OSError, ValueError, TypeError, KeyError):
        pass
    return dict(robot=B1_IP, body=B1_BODY, rigid_body_name='31181', tracks={})


def read_b1_heading():
    angle = read_b1_record().get('heading')
    return angle if type(angle) in (float, int) and math.isfinite(angle) and abs(angle) <= math.pi else None


def store(record):
    temp = B1_FILE.with_name(f'.heading_{uuid4().hex}.tmp')
    try:
        temp.write_text(json.dumps(record, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        temp.replace(B1_FILE)
    finally:
        temp.unlink(missing_ok=True)


def stationary(status):
    guard = status.get('guard') or {}
    velocity = status.get('velocity')
    return (status.get('robot') == B1_IP and status.get('phase') == 'IDLE'
            and status.get('guard_fresh') and guard.get('state') == 'DISARMED'
            and status.get('odom_fresh') and velocity
            and all(math.isfinite(v) and abs(v)<=.015 for v in velocity))


def read_sample(request, url, headers=None, timeout=.24):
    with request(url, headers=headers, timeout=timeout) as response:
        return json.load(response)


def sample_pose(payload):
    body = next((b for b in payload['rigid_bodies']
                 if b['id'] == B1_BODY and b['name'] == '31181' and b.get('fresh_pose_valid')), None)
    if not payload.get('fresh') or not body or not 0 <= payload['frame_age_seconds'] <= .12:
        raise ValueError('31181 动捕无有效位姿或帧已过期')
    x, y, z, w = body['quaternion_xyzw']
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return payload['frame_number'], tuple(body['position_m'][:2]), yaw


def estimate(direction, start, end, motion):
    if len(start) < 3 or len(end) < 3 or len(motion) < 3:
        raise ValueError('完整的动捕或里程计样本不足，请重新采集')
    initial = tuple(statistics.median(p[0][i] for p in start) for i in range(2))
    final = tuple(statistics.median(p[0][i] for p in end) for i in range(2))
    dx, dy = (b-a for a,b in zip(initial, final))
    length = math.hypot(dx, dy)
    if not .045 <= length <= .50:
        raise ValueError('有效位移须在 4.5–50 cm 之间，请检查点动与动捕')
    yaw = circular_mean([row[1] for row in motion])
    all_samples = start+motion+end
    yaw_spread = max(abs(wrap(row[1]-yaw)) for row in all_samples)
    cross_error = max(abs(dx*(pt[0][1]-initial[1])-dy*(pt[0][0]-initial[0]))/length for pt in all_samples)
    if yaw_spread > math.radians(6) or cross_error > max(.020, .15*length):
        raise ValueError('轨迹存在转向或横移，请只使用直线前进或后退')
    nose = math.atan2(dy,dx)+(math.pi if direction=='reverse' else 0)
    return dict(offset=wrap(nose-yaw), distance_m=length, motion_samples=len(motion),
                start_xy_m=initial, end_xy_m=final, raw_yaw_deg=math.degrees(yaw),
                yaw_deviation_deg=math.degrees(yaw_spread), cross_error_m=cross_error,
                captured_unix_s=time.time())


def capture(request, status_url, headers, direction, on_ready=lambda value: None):
    if direction not in ('forward','reverse'):
        raise ValueError('请选择前进或后退采样')
    sign = 1 if direction=='forward' else -1
    end_at = time.monotonic()+20
    poses = deque(maxlen=350)
    finish = threading.Event()

    def watch_poses():
        last_frame = -1
        while not finish.is_set():
            try:
                sequence, position, yaw = sample_pose(read_sample(request,MOCAP_URL))
                if sequence > last_frame:
                    poses.append((time.monotonic(),position,yaw))
                    last_frame = sequence
            except (OSError, ValueError):
                pass
            finish.wait(.035)

    thread = threading.Thread(target=watch_poses,daemon=True)
    thread.start()
    baseline = []
    confirmed_motion = False
    initial_action = None
    observed_action = None
    stationary_since = None
    try:
        while time.monotonic() < end_at:
            try:
                status = read_sample(request,status_url,headers,.80)
            except (OSError, ValueError):
                finish.wait(.035)
                continue
            now = time.monotonic()
            if status.get('robot') != B1_IP:
                raise ValueError('车端身份与 31181 不匹配')
            if status.get('moving'):
                stationary_since = None
                if not baseline:
                    raise ValueError('请等静止基线采齐后再点动')
                action_id = status.get('action_id')
                if observed_action is not None and action_id != observed_action:
                    raise ValueError('一次采样只接受一次点动')
                observed_action = action_id
                velocity = status.get('velocity')
                if not status.get('odom_fresh') or not velocity:
                    continue
                if abs(velocity[1])>.035 or abs(velocity[2])>.13:
                    raise ValueError('里程计反馈包含横移或转向，请重新直线采样')
                if sign*velocity[0]<-.025:
                    raise ValueError('里程计方向与选择的采样方向相反')
                if sign*velocity[0]>=.035:
                    confirmed_motion = True
            elif stationary(status):
                samples = poses.copy()
                jog = status.get('jog_odometry') or {}
                action = jog.get('action_id')
                if baseline and type(action) is int and action > initial_action:
                    if observed_action is not None and action != observed_action:
                        raise ValueError('一次采样只接受一次点动')
                    observed_action = action
                    expected = 'forward' if direction=='forward' else 'backward'
                    count_key, wrong_key = ('positive','negative') if sign==1 else ('negative','positive')
                    if (jog.get('direction')!=expected or jog.get(wrong_key,0)
                            or jog.get('lateral_max',0)>.035 or jog.get('yaw_max',0)>.13):
                        raise ValueError('车端里程计摘要与采集方向不符或出现转向')
                    confirmed_motion = confirmed_motion or jog.get(count_key,0)>=2
                if baseline and observed_action is not None:
                    if stationary_since is None:
                        stationary_since = now
                    if now-stationary_since >= .20:
                        end = [p for p in samples if p[0]>=stationary_since]
                        if len(end)>=4:
                            if not confirmed_motion:
                                raise ValueError('点动期间未读到对应方向的里程计，暂无法保存')
                            trajectory = [p for p in samples if baseline[-1][0]<p[0]<stationary_since]
                            timed = [baseline[-1],*trajectory,end[0]]
                            if any(b[0]-a[0]>.22 for a,b in zip(timed,timed[1:])):
                                raise ValueError('点动期间动捕样本中断，请重新采集')
                            strip = lambda rows: [(p,yaw) for _,p,yaw in rows]
                            return estimate(direction,strip(baseline),strip(end),strip(trajectory))
                elif not baseline:
                    recent = [p for p in samples if now-.35 <= p[0] <= now]
                    if len(recent)>=5 and math.dist(recent[0][1],recent[-1][1])<.012:
                        baseline = recent[-7:]
                        initial_action = status.get('action_id',-1)
                        on_ready(True)
            finish.wait(.045)
    finally:
        finish.set()
        thread.join(timeout=.35)
    raise ValueError('20 秒内未采到完整的静止、直行、再停稳过程')


def combine(record, direction, track):
    tracks = {**record['tracks'], direction: track}
    if set(tracks) >= {'forward','reverse'}:
        angles = [tracks[key]['offset'] for key in ('forward','reverse')]
        disagreement = abs(wrap(angles[0]-angles[1]))
        if disagreement > math.radians(12):
            raise ValueError('前进、后退偏置相差超过 12°，请重新采集这一方向')
        return dict(record, tracks=tracks, heading=circular_mean(angles),
                    forward_reverse_difference_deg=math.degrees(disagreement),
                    source='星影直行轨迹与里程计方向')
    return dict(record, tracks=tracks)
