#!/usr/bin/env python3
"""One bounded R550 command, through the separate on-robot guard.

Edit only VX, WZ and DURATION below. Run on the robot with ROS 2 sourced.
This is a software control aid, not an independent emergency stop.
"""
import math
import sys
import time
import json

# ===== Change only these three values =====
VX = 0.20       # m/s: forward, range 0.0 .. 0.20
WZ = 0.00       # rad/s: left positive, right negative, range -0.30 .. 0.30
DURATION = 0.70 # seconds: range 0.10 .. 1.00
# =========================================


def validate(vx, wz, duration):
    if not all(isinstance(x, (int, float)) and not isinstance(x, bool)
               and math.isfinite(x) for x in (vx, wz, duration)):
        raise ValueError('Parameters must be finite numbers.')
    if not 0 <= vx <= .20 or not -.30 <= wz <= .30:
        raise ValueError('Use 0 <= VX <= 0.20 and -0.30 <= WZ <= 0.30.')
    if not .10 <= duration <= 1.:
        raise ValueError('Use 0.10 <= DURATION <= 1.00 seconds.')
    if vx == 0 and wz != 0:
        raise ValueError('Pure rotation is not verified; use a forward arc.')


def main():
    args = sys.argv[1:]
    if args not in ([], ['--stop'], ['--check']):
        raise ValueError('Usage: python3 r550_move_once.py [--stop | --check]')
    # A software stop must remain available even after an invalid parameter edit.
    if args != ['--stop']:
        validate(VX, WZ, DURATION)
    if args == ['--check']:
        print(f'Parameters OK: VX={VX}, WZ={WZ}, DURATION={DURATION}. No ROS command sent.')
        return
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('r550_manual_once')
    pub = node.create_publisher(Twist, '/r550_supervised_check/input', 1)
    stop_client = node.create_client(Trigger, '/r550_supervised_check/stop')
    arm_client = node.create_client(Trigger, '/r550_supervised_check/arm')
    status, feedback = [None, 0.], [None, 0.]

    def on_status(msg):
        try:
            status[:] = [json.loads(msg.data), time.monotonic()]
        except (ValueError, TypeError):
            status[:] = [None, 0.]

    def on_odom(msg):
        v = msg.twist.twist
        feedback[:] = [(v.linear.x, v.linear.y, v.angular.z), time.monotonic()]

    node.create_subscription(String, '/r550_supervised_check/status', on_status, 10)
    node.create_subscription(Odometry, '/odom', on_odom, 10)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)

    def call(client):
        if not client.wait_for_service(timeout_sec=1.):
            raise RuntimeError('Guard service unavailable. Check guard.log and ROS_DOMAIN_ID=4.')
        future = client.call_async(Trigger.Request())
        end = time.monotonic() + 1.
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)
        if not future.done():
            raise RuntimeError('Guard service response timed out.')
        reply = future.result()
        if reply is None or not reply.success:
            raise RuntimeError('Guard rejected request: ' + (reply.message if reply else 'no response'))
        return reply

    def check_topology():
        inputs = node.get_publishers_info_by_topic('/r550_supervised_check/input')
        outputs = node.get_publishers_info_by_topic('/cmd_vel')
        subs = node.get_subscriptions_info_by_topic('/cmd_vel')
        if len(inputs) != 1 or inputs[0].node_name != node.get_name():
            raise RuntimeError('Another input controller exists. Close other movement programs.')
        if len(outputs) != 1 or outputs[0].node_name != 'r550_supervised_check_guard':
            raise RuntimeError('Expected one guard publisher on /cmd_vel. Check other controllers.')
        if len(subs) != 1 or subs[0].node_name != 'wheeltec_robot':
            raise RuntimeError('Vendor driver topology is unexpected.')

    def wait_stopped():
        end, since = time.monotonic() + 4., None
        while time.monotonic() < end:
            spin(.03)
            now = time.monotonic()
            v, received = feedback
            low = (v is not None and now-received < .3
                   and all(math.isfinite(x) and abs(x) <= .015 for x in v))
            since = (since if since is not None else now) if low else None
            latched = status[0] is not None and now-status[1] < .3 and status[0].get('state') == 'DISARMED'
            if since is not None and now-since >= .5 and latched:
                print('STOP CONFIRMED by fresh odometry; also check the vehicle visually.')
                return True
        print('STOP NOT CONFIRMED. Check the vehicle immediately; use the identified physical stop if needed.')
        return False

    attempted_arm = False
    try:
        if args == ['--stop'] or (VX == 0 and WZ == 0):
            print(call(stop_client).message)
            if not wait_stopped():
                raise RuntimeError('Stop feedback could not be confirmed.')
            return
        spin(2.)
        check_topology()
        if status[0] is None or time.monotonic()-status[1] > .3:
            raise RuntimeError('No fresh guard status. No movement requested.')
        if status[0].get('state') != 'DISARMED':
            raise RuntimeError('Guard is already armed. Stop it before starting another action.')
        print(f'One movement: VX={VX} m/s, WZ={WZ} rad/s, duration={DURATION} s.')
        if input('Check clear space and physical stop. Type MOVE, then Enter: ').strip() != 'MOVE':
            print('Cancelled. No movement requested.')
            return
        spin(.1)
        check_topology()
        attempted_arm = True
        call(arm_client)
        start, last_topology = time.monotonic(), 0.
        command = Twist()
        command.linear.x, command.angular.z = float(VX), float(WZ)
        while time.monotonic()-start < DURATION:
            now = time.monotonic()
            if now-last_topology > .2:
                check_topology()
                last_topology = now
            if status[0] is None or now-status[1] > .3:
                raise RuntimeError('Guard status lost.')
            if now-start > .12 and status[0].get('state') != 'ARMED':
                raise RuntimeError('Guard stopped: ' + status[0].get('reason', 'unknown'))
            pub.publish(command)
            spin(min(.05, max(0., DURATION-(time.monotonic()-start))))
    except KeyboardInterrupt:
        print('\nCtrl+C received; requesting zero speed and stop latch.')
    finally:
        try:
            if attempted_arm:
                # Keep the ROS context alive while sending the final zero commands.
                pub.publish(Twist())
                try:
                    print('STOP: ' + call(stop_client).message)
                except Exception as exc:
                    print('Stop service error:', exc)
                end = time.monotonic() + 1.
                while time.monotonic() < end:
                    pub.publish(Twist())
                    spin(.05)
                if not wait_stopped():
                    raise RuntimeError('Stop feedback could not be confirmed.')
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        print('ERROR:', exc, file=sys.stderr)
        sys.exit(1)
