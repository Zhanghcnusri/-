#!/usr/bin/env bash
# Start on the robot. Does not arm or request motion.
set -e
source /opt/ros/humble/setup.bash
source "$HOME/wheeltec_ros2/install/setup.bash"
export ROS_DOMAIN_ID=4
export ROS2CLI_NO_DAEMON=1
if pgrep -f '[r]550_supervised_check.py --guard' >/dev/null; then
    echo 'Guard already running. Inspect its status; do not start a second guard.'
    exit 1
fi
nohup python3 -u "$HOME/r550_manual/r550_supervised_check.py" --guard > "$HOME/r550_manual/guard.log" 2>&1 < /dev/null &
guard_pid=$!
echo "Guard starting, PID=$guard_pid. Wait about 5 seconds, then inspect its status."
