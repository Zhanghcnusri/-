#!/usr/bin/env python3
"""Check/start the known WHEELTEC driver after a vehicle reboot.

Never publishes velocity or arms the guard. Only starts the vendor launch if
the driver process and all velocity publishers/subscribers are absent.
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time


def startup_decision(publishers, subscribers, driver_processes, controller_exists):
    if len(subscribers) == 1 and subscribers[0] == 'wheeltec_robot':
        return 'ready'
    if subscribers:
        raise RuntimeError('底盘订阅关系异常，拒绝启动重复驱动：'+str(subscribers))
    if driver_processes:
        raise RuntimeError('底盘进程已存在，但当前 ROS_DOMAIN_ID='+str(os.environ.get('ROS_DOMAIN_ID', '0'))+
                           ' 看不到订阅；请检查驱动日志/通信域，不会再启动一份')
    if publishers:
        raise RuntimeError('底盘尚未启动，但已有 /cmd_vel 发布者；请关闭其他遥控/导航/保护程序后连接：'+str(publishers))
    if not controller_exists:
        raise RuntimeError('未发现底盘串口 /dev/wheeltec_controller，请检查底盘电源和 USB 连接')
    return 'start'


def driver_pids():
    result = []
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():
            continue
        try:
            args = (p/'cmdline').read_bytes().split(b'\x00')
            if args and args[0].endswith(b'/wheeltec_robot_node'):
                result.append(int(p.name))
        except OSError:
            pass
    return result


def ensure_chassis(node, spin_for, quit_event, folder, timeout=15.):
    from nav_msgs.msg import Odometry
    feedback = [None, 0.]
    def odom(msg):
        v = msg.twist.twist
        feedback[:] = [(v.linear.x, v.linear.y, v.angular.z), time.monotonic()]
    subscription = node.create_subscription(Odometry, '/odom', odom, 1)
    spawned = None
    log_path = folder/'chassis.log'
    try:
        # Let discovery stabilize before deciding that the driver is absent.
        spin_for(3.)
        if quit_event.is_set():
            raise RuntimeError('连接已取消')
        pubs = node.get_publishers_info_by_topic('/cmd_vel')
        subs = node.get_subscriptions_info_by_topic('/cmd_vel')
        found_pids = driver_pids()
        decision = startup_decision([p.node_name for p in pubs], [s.node_name for s in subs],
                                    found_pids, Path('/dev/wheeltec_controller').exists())
        if decision == 'start':
            print('底盘驱动未运行，正在启动原厂驱动（不发送速度）', flush=True)
            # Confirm the graph and process list again immediately before launch.
            decision = startup_decision(
                [p.node_name for p in node.get_publishers_info_by_topic('/cmd_vel')],
                [s.node_name for s in node.get_subscriptions_info_by_topic('/cmd_vel')],
                driver_pids(), Path('/dev/wheeltec_controller').exists())
            if decision == 'start':
                with open(log_path, 'w') as log:
                    spawned = subprocess.Popen(
                        ['ros2','launch','turn_on_wheeltec_robot','turn_on_wheeltec_robot.launch.py'],
                        stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        end, stable_since = time.monotonic()+timeout, None
        while time.monotonic() < end and not quit_event.is_set():
            spin_for(.03)
            now = time.monotonic()
            pubs = node.get_publishers_info_by_topic('/cmd_vel')
            subs = node.get_subscriptions_info_by_topic('/cmd_vel')
            if spawned is not None and pubs:
                raise RuntimeError('启动底盘时发现其他速度发布者；请先关闭冲突控制器：'+str([p.node_name for p in pubs]))
            if spawned is not None and spawned.poll() is not None:
                raise RuntimeError('原厂驱动启动退出：'+log_path.read_text(errors='replace')[-1200:])
            fresh = feedback[0] is not None and now-feedback[1] < .3
            stationary = fresh and all(math.isfinite(v) and abs(v) <= .015 for v in feedback[0])
            healthy = len(subs) == 1 and subs[0].node_name == 'wheeltec_robot' and stationary
            stable_since = (stable_since if stable_since is not None else now) if healthy else None
            if stable_since is not None and now-stable_since >= .5:
                print('底盘就绪：原厂订阅正常，里程计反馈已静止', flush=True)
                (folder/'chassis_status.json').write_text(json.dumps({
                    'driver_started_by_panel':spawned is not None, 'driver_pids':driver_pids(),
                    'velocity':feedback[0], 'domain':os.environ.get('ROS_DOMAIN_ID'),
                    'motion_requests_sent':0},ensure_ascii=False),encoding='utf-8')
                return
        detail = ''
        if spawned is not None and log_path.exists():
            detail = '；原厂日志：'+log_path.read_text(errors='replace')[-1000:]
        raise RuntimeError('底盘尚未就绪：需唯一 wheeltec_robot 订阅与持续静止反馈；当前订阅='+str([s.node_name for s in subs])+detail)
    finally:
        node.destroy_subscription(subscription)
        # A healthy vendor driver is intentionally left running, like manual launch.


if __name__ == '__main__':
    print('This module is used by robot_panel_server.py; do not run it directly.')
    sys.exit(0)
