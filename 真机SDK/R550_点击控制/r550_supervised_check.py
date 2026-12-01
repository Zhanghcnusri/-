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
import socket
import subprocess
import sys
import time

INPUT = '/r550_supervised_check/input'
STATUS = '/r550_supervised_check/status'
ARM = '/r550_supervised_check/arm'
STOP = '/r550_supervised_check/stop'
GUARD_NAME = 'r550_supervised_check_guard'
GUARD_PROFILE = 'click-v5'
GUARD_STATUS_SOCKET = 'guard_status.sock'
GUARD_STATUS_MAX_AGE = .30
MAX_LINEAR_SPEED = 1.0


def startup_topology_problem(existing, subscribers):
    """Return an actionable description without weakening endpoint checks."""
    publishers = [str(x.node_namespace).rstrip('/')+'/'+x.node_name for x in existing]
    subs = [str(x.node_namespace).rstrip('/')+'/'+x.node_name for x in subscribers]
    detail = f'/cmd_vel 发布者={publishers}；订阅者={subs}'
    if existing:
        return '发现其他速度发布者，请先关闭重复遥控或保护程序。'+detail
    if not subscribers:
        return '厂家底盘驱动未就绪（无速度订阅者）；重启后需启动原厂驱动。'+detail
    if len(subscribers) != 1 or subscribers[0].node_name != 'wheeltec_robot':
        return '底盘订阅关系异常，请检查重复驱动或其他订阅节点。'+detail
    return None


class Guard:
    def __init__(self):
        self.state = 'DISARMED'
        self.reason = 'startup'
        self.command = (0., 0.)
        self.received = None
        self.armed_at = None
        self.max_active_seconds = 6.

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
        if not all(math.isfinite(x) for x in (vx, wz)) or abs(vx) > MAX_LINEAR_SPEED or abs(wz) > .3:
            self.stop('invalid_or_excess_command')
            return
        self.received = now
        self.command = (vx, wz)

    def output(self, now, feedback_fresh):
        if self.state == 'ARMED':
            if not feedback_fresh:
                self.stop('odom_stale')
            elif now - self.armed_at > self.max_active_seconds:
                self.stop('maximum_active_duration')
            elif now - (self.received if self.received is not None else self.armed_at) > .25:
                self.stop('command_timeout')
        return self.command if self.state == 'ARMED' else (0., 0.)


def guard_main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_srvs.srv import Trigger
    from rcl_interfaces.msg import SetParametersResult
    from rclpy.parameter import Parameter as RosParameter
    # Keep the ROS context valid until the final zero publications finish.
    # rclpy's default SIGINT handler shuts it down before Python's finally.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(GUARD_NAME)
    core = Guard()
    node.declare_parameter('max_active_seconds', 6.0)
    def parameters(params):
        for param in params:
            if param.name != 'max_active_seconds' or param.type_ != RosParameter.Type.DOUBLE or not math.isfinite(param.value) or param.value <= 0 or core.state != 'DISARMED':
                return SetParametersResult(successful=False, reason='Timing can only change while disarmed; require finite positive double')
        for param in params:
            core.max_active_seconds = param.value
        return SetParametersResult(successful=True)
    node.add_on_set_parameters_callback(parameters)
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
    end = time.monotonic() + 10
    stable_since = None
    problem = '等待 DDS 发现底盘驱动'
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.03)
        for _ in range(8):
            rclpy.spin_once(node, timeout_sec=0.)
        existing = node.get_publishers_info_by_topic('/cmd_vel')
        subs = node.get_subscriptions_info_by_topic('/cmd_vel')
        problem = startup_topology_problem(existing, subs)
        now = time.monotonic()
        stable_since = (stable_since if stable_since is not None else now) if problem is None else None
        if stable_since is not None and now-stable_since >= .5:
            break
    if problem is not None or stable_since is None or time.monotonic()-stable_since < .5:
        node.destroy_node()
        rclpy.shutdown()
        raise RuntimeError(problem or '底盘发现状态尚未稳定，请重新检查')
    pub = node.create_publisher(Twist, '/cmd_vel', 2)
    status_socket = socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
    status_socket.setblocking(False)
    status_path = str(Path(__file__).resolve().with_name(GUARD_STATUS_SOCKET))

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
        status = dict(state=core.state, reason=core.reason,t=now,output=[vx,wz],
                      odom_fresh=fresh,profile=GUARD_PROFILE,max_speed=MAX_LINEAR_SPEED,
                      max_active_seconds=core.max_active_seconds)
        try:
            status_socket.sendto(json.dumps(status,separators=(',',':')).encode(),status_path)
        except OSError:
            pass  # The guard keeps enforcing zero/timeout without a panel listener.

    node.create_timer(.05, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        core.stop('shutdown')
        status_socket.close()
        for _ in range(20):
            pub.publish(Twist())
            time.sleep(.05)
        node.destroy_node()
        rclpy.shutdown()



if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--guard", action="store_true", required=True)
    parser.parse_args()
    guard_main()
