"""Bounded, supervised R550 checks. Requires ROS 2 Humble on the vehicle.

The independent guard process must remain alive to stop on upstream loss.
This is NOT a firmware watchdog or protection against guard/driver/MCU failure.
No changes are made to the vendor driver, launch files, or system services.
"""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

INPUT = '/r550_supervised_check/input'
STATUS = '/r550_supervised_check/status'
ARM = '/r550_supervised_check/arm'
STOP = '/r550_supervised_check/stop'
GUARD_NAME = 'r550_supervised_check_guard'


class Guard:
    def __init__(self):
        self.state = 'DISARMED'
        self.reason = 'startup'
        self.command = (0., 0.)
        self.received = None
        self.armed_at = None

    def stop(self, reason):
        self.state, self.reason = 'DISARMED', reason
        self.command = (0., 0.)

    def arm(self, now):
        self.state, self.reason = 'ARMED', 'armed'
        self.received = None
        self.armed_at = now
        self.command = (0., 0.)

    def accept(self, vx, wz, now):
        if self.state != 'ARMED':
            return
        if not all(math.isfinite(x) for x in (vx, wz)) or not (0 <= vx <= .2) or abs(wz) > .3:
            self.stop('invalid_or_excess_command')
            return
        self.received = now
        self.command = (vx, wz)

    def output(self, now, feedback_fresh):
        if self.state == 'ARMED':
            if not feedback_fresh:
                self.stop('odom_stale')
            elif now - self.armed_at > 2.:
                self.stop('maximum_active_duration')
            elif now - (self.received if self.received is not None else self.armed_at) > .25:
                self.stop('command_timeout')
        return self.command if self.state == 'ARMED' else (0., 0.)


def guard_main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    # Keep the ROS context valid until the final zero publications finish.
    # rclpy's default SIGINT handler shuts it down before Python's finally.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(GUARD_NAME)
    core = Guard()
    last_odom = [None]
    velocities = [None]

    def odom(msg):
        velocities[0] = (msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                         msg.twist.twist.angular.z)
        if not all(math.isfinite(x) for x in velocities[0]):
            core.stop('invalid_odom')
            last_odom[0] = None
            return
        last_odom[0] = time.monotonic()

    node.create_subscription(Odometry, '/odom', odom, 10)
    def command(msg):
        other = (msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y)
        if any(not math.isfinite(x) or x != 0 for x in other):
            core.stop('unsupported_command_component')
        else:
            core.accept(msg.linear.x, msg.angular.z, time.monotonic())
    node.create_subscription(Twist, INPUT, command, 1)
    end = time.monotonic() + 4
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    existing = node.get_publishers_info_by_topic('/cmd_vel')
    subs = node.get_subscriptions_info_by_topic('/cmd_vel')
    if existing or len(subs) != 1 or subs[0].node_name != 'wheeltec_robot':
        raise RuntimeError('Unexpected control topology before guard startup')
    pub = node.create_publisher(Twist, '/cmd_vel', 2)
    status_pub = node.create_publisher(String, STATUS, 10)

    def arm(req, res):
        now = time.monotonic()
        fresh = last_odom[0] is not None and now-last_odom[0] < .3
        stationary = velocities[0] is not None and all(math.isfinite(x) and abs(x) <= .015 for x in velocities[0])
        others = [x for x in node.get_publishers_info_by_topic('/cmd_vel') if x.node_name != GUARD_NAME]
        res.success = bool(fresh and stationary and not others)
        if res.success:
            core.arm(now)
        res.message = 'armed' if res.success else 'No fresh stationary odometry or conflicting publisher'
        return res

    def stop(req, res):
        core.stop('software_stop')
        pub.publish(Twist())
        res.success, res.message = True, 'zero requested and latched'
        return res

    node.create_service(Trigger, ARM, arm)
    node.create_service(Trigger, STOP, stop)
    last_topology = [0.]

    def tick():
        now = time.monotonic()
        if now-last_topology[0] > .2:
            last_topology[0] = now
            others = [x for x in node.get_publishers_info_by_topic('/cmd_vel') if x.node_name != GUARD_NAME]
            subs = node.get_subscriptions_info_by_topic('/cmd_vel')
            if others or len(subs) != 1 or subs[0].node_name != 'wheeltec_robot':
                core.stop('control_topology_changed')
        fresh = last_odom[0] is not None and now-last_odom[0] < .3
        vx, wz = core.output(now, fresh)
        msg = Twist()
        msg.linear.x, msg.angular.z = vx, wz
        pub.publish(msg)
        status = String()
        status.data = json.dumps(dict(state=core.state, reason=core.reason,
                                      t=now, output=[vx, wz], odom_fresh=fresh))
        status_pub.publish(status)

    node.create_timer(.05, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        core.stop('shutdown')
        for _ in range(20):
            pub.publish(Twist())
            time.sleep(.05)
        node.destroy_node()
        rclpy.shutdown()


def run_checks(outdir, suite='full'):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    out = Path(outdir)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('r550_supervised_check_runner')
    samples, statuses, results = [], [], []
    phase = ['preflight']
    def odom(msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        row = dict(t=time.monotonic(), phase=phase[0], x=p.x, y=p.y,
                   yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),
                   vx=v.linear.x, vy=v.linear.y, wz=v.angular.z)
        if not all(math.isfinite(row[k]) for k in ('x','y','yaw','vx','vy','wz')):
            raise RuntimeError('Nonfinite odometry')
        samples.append(row)
    def status(msg):
        row = json.loads(msg.data)
        row['received_t'] = time.monotonic()
        row['phase'] = phase[0]
        statuses.append(row)
    node.create_subscription(Odometry, '/odom', odom, 10)
    node.create_subscription(String, STATUS, status, 10)
    pub = node.create_publisher(Twist, INPUT, 1)
    arm_client = node.create_client(Trigger, ARM)
    stop_client = node.create_client(Trigger, STOP)
    guard_log = open(out/'guard.log', 'w')
    child = subprocess.Popen([sys.executable, '-u', str(Path(__file__).resolve()), '--guard'],
                             stdout=guard_log, stderr=subprocess.STDOUT)

    def spin(seconds, monitor=False):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)
            if monitor and (child.poll() is not None or not statuses or
                            time.monotonic()-statuses[-1]['received_t'] > .4):
                raise RuntimeError('Guard process or status lost')

    def call(client):
        if not client.wait_for_service(timeout_sec=1):
            raise RuntimeError('Guard service unavailable')
        future = client.call_async(Trigger.Request())
        end = time.monotonic()+2
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)
        if not future.done() or future.result() is None or not future.result().success:
            raise RuntimeError('Guard request failed: '+str(future.result() if future.done() else 'timeout'))

    def send(vx, wz, seconds):
        msg = Twist()
        msg.linear.x, msg.angular.z = vx, wz
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            if not samples or time.monotonic()-samples[-1]['t'] > .3:
                raise RuntimeError('Odometry stale')
            pub.publish(msg)
            spin(min(.04, max(0, end-time.monotonic())), monitor=True)
            if statuses[-1]['state'] != 'ARMED':
                raise RuntimeError('Guard disarmed during active command: '+statuses[-1]['reason'])

    def check(name, vx, wz, duration, ending):
        phase[0] = name
        spin(.5, monitor=True)
        call(arm_client)
        spin(.07, monitor=True)
        start = time.monotonic()
        print('TEST_BEGIN '+json.dumps(dict(name=name,vx=vx,wz=wz,duration=duration,ending=ending)), flush=True)
        send(vx,wz,duration)
        stopped_input = time.monotonic()
        if ending == 'normal_zero':
            pub.publish(Twist())
            call(stop_client)
        elif ending == 'software_stop':
            call(stop_client)
        # command_timeout deliberately stops only this input stream. The local
        # guard and robot network/driver remain alive throughout the test.
        spin(2., monitor=True)
        stopped = time.monotonic()
        recent = [s for s in samples if stopped-.5 <= s['t'] <= stopped]
        stationary = bool(recent) and all(abs(s[k]) <= .015 for s in recent for k in ('vx','vy','wz'))
        segment = [s for s in samples if start <= s['t'] <= stopped]
        active = [s for s in segment if s['t'] <= stopped_input]
        delta_yaw = sum(math.atan2(math.sin(b['yaw']-a['yaw']),math.cos(b['yaw']-a['yaw'])) for a,b in zip(segment,segment[1:]))
        output_zeros = [s for s in statuses if s['received_t'] >= stopped_input and s['output'] == [0.,0.]]
        observed_zero = output_zeros[0]['received_t'] if output_zeros else None
        # Find the beginning of the final uninterrupted stationary tail.
        stop_tail = []
        for s in reversed(segment):
            if s['t'] < stopped_input or any(abs(s[k]) > .015 for k in ('vx','vy','wz')):
                break
            stop_tail.append(s)
        settling = stop_tail[-1]['t'] if stop_tail else None
        post = [s for s in samples if stopped_input <= s['t'] <= (settling if settling is not None else stopped)]
        feedback_path = sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(post,post[1:]))
        result = dict(name=name,command=[vx,wz],duration_s=duration,ending=ending,
                      stationary_final_half_second=stationary,
                      max_abs_vx=max((abs(s['vx']) for s in segment), default=0),
                      min_wz=min((s['wz'] for s in active),default=0),max_wz=max((s['wz'] for s in active),default=0),
                      delta_odom_yaw_rad=delta_yaw,
                      observed_guard_zero_delay_s=None if observed_zero is None else observed_zero-stopped_input,
                      odom_settling_delay_s=None if settling is None else settling-stopped_input,
                      odom_post_input_path_m=feedback_path,
                      final_guard_reason=statuses[-1]['reason'],
                      status='recorded_pending_validation')
        results.append(result)
        if not stationary:
            result['status'] = 'failed_to_settle'
            raise RuntimeError('Not stationary after stop request')
        if ending == 'command_timeout' and statuses[-1]['reason'] != 'command_timeout':
            result['status'] = 'timeout_latch_failed'
            raise RuntimeError('Expected command timeout latch was not observed')
        if wz and (delta_yaw*wz <= .005 or abs(delta_yaw) > .8):
            result['status'] = 'turn_response_failed'
            print('TEST_RESULT '+json.dumps(result), flush=True)
            raise RuntimeError('Turn feedback absent, reversed, or unexpectedly large; do not raise speed automatically')
        if vx and result['max_abs_vx'] < .03:
            result['status'] = 'forward_response_failed'
            print('TEST_RESULT '+json.dumps(result), flush=True)
            raise RuntimeError('No useful forward feedback; do not repeat or raise speed automatically')
        result['status'] = 'feedback_passed_physical_observation_pending'
        print('TEST_RESULT '+json.dumps(result), flush=True)

    outcome = 'aborted'
    try:
        spin(7)
        if child.poll() is not None or not statuses:
            raise RuntimeError('Guard startup failed; inspect guard.log')
        if not samples or time.monotonic()-samples[-1]['t'] > .3:
            raise RuntimeError('No fresh odometry')
        if suite == 'full':
            check('left_turn',0.,.3,1.,'normal_zero')
            check('right_turn',0.,-.3,1.,'normal_zero')
        if suite == 'arcs':
            check('left_arc',.2,.3,1.,'normal_zero')
            check('right_arc',.2,-.3,1.,'normal_zero')
            outcome = 'completed_feedback_checks'
            return 0
        check('forward_repeat',.2,0.,1.,'normal_zero')
        check('input_timeout',.2,0.,.7,'command_timeout')
        # Stale input must remain latched even when upstream starts publishing.
        phase[0] = 'no_auto_resume'
        before = len(statuses)
        msg = Twist(); msg.linear.x = .2
        for _ in range(10):
            pub.publish(msg)
            spin(.05,monitor=True)
        latched = statuses[before:]
        if not latched or any(s['state'] != 'DISARMED' or s['output'] != [0.,0.] for s in latched):
            raise RuntimeError('Unexpected automatic resume')
        print('NO_AUTO_RESUME_PASS', flush=True)
        if suite == 'full':
            check('software_stop_turn',0.,.3,.7,'software_stop')
        else:
            check('software_stop_forward',.2,0.,.7,'software_stop')
        outcome = 'completed_feedback_checks'
    except BaseException as exc:
        print('CHECK_ERROR '+repr(exc),flush=True)
        results.append(dict(error=repr(exc)))
    finally:
        phase[0] = 'final_stop'
        try:
            call(stop_client)
            spin(2.)
        except BaseException as exc:
            print('FINAL_STOP_ERROR '+repr(exc),flush=True)
        report = dict(outcome=outcome,suite=suite,robot='192.168.31.212',ros_domain=4,
                      guard_limits=dict(vx_m_s=.2,wz_rad_s=.3,input_timeout_s=.25,odom_timeout_s=.3,max_active_s=2.),
                      evidence_limit='wheel odometry and software telemetry; not independently measured physical stopping distance; no MCU or driver failure test',
                      tests=results,samples=samples,statuses=statuses)
        (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        child.send_signal(__import__('signal').SIGINT)
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            print('GUARD_REMAINS_RUNNING_DISARMED: manual inspection needed',flush=True)
        guard_log.close()
        print('CHECK_COMPLETE '+outcome+' REPORT='+str(out/'report.json'),flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if outcome == 'completed_feedback_checks' else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--guard',action='store_true')
    parser.add_argument('--out',default='/home/wheeltec/r550_checks_20261120')
    parser.add_argument('--suite',choices=['full','forward-protection','arcs'],default='full')
    args = parser.parse_args()
    if args.guard:
        guard_main()
    else:
        sys.exit(run_checks(args.out,args.suite))
