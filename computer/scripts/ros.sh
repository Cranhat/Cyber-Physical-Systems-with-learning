#!/bin/bash
# ROS 2 bridge natively on Linux (ROS 2 Jazzy/Humble installed). Same actions as ros.ps1.
#
#   ./computer/scripts/ros.sh              build + start the node and slam_toolbox (Ctrl+C stops)
#   ./computer/scripts/ros.sh bridge       the same without SLAM
#   ./computer/scripts/ros.sh rviz         start with RViz2 (bridge + SLAM + RViz2 in one launch)
#   ./computer/scripts/ros.sh move 0.2     move 0.2 m          (from a 2nd terminal)
#   ./computer/scripts/ros.sh rotate 90    rotate 90° counter-clockwise (left), -90 = right
#   ./computer/scripts/ros.sh status | result | odom | scan | clear
#   ./computer/scripts/ros.sh pose | velocity | heading   model inputs: SLAM pose, KF velocity / heading
#   ./computer/scripts/ros.sh map           /map_metadata
#   ./computer/scripts/ros.sh save_map room saves computer/maps/room.pgm/.yaml + room.posegraph/.data
#   ./computer/scripts/ros.sh view          RViz2 only, next to a running node ("view odom" without SLAM)
#
#   ./computer/scripts/ros.sh cancel | reboot | debug | settings
#   ./computer/scripts/ros.sh config       settings page on http://localhost:8000 (computer/Configurator/)
#
# SLAM needs: sudo apt install ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-nav2-map-server ros-$ROS_DISTRO-rviz2
#
# Workspace: $ROBOT_BRIDGE_WS (default ~/robot_bridge_ws), the package is symlinked into its src/.

set -e
computer="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ws="${ROBOT_BRIDGE_WS:-$HOME/robot_bridge_ws}"
distro="${ROS_DISTRO:-$(ls /opt/ros 2> /dev/null | head -1)}"
[ -f "/opt/ros/$distro/setup.bash" ] || { echo "FAIL  ROS 2 not found in /opt/ros"; exit 1; }
set +u; source "/opt/ros/$distro/setup.bash"

ros() {
    [ -f "$ws/install/setup.bash" ] || { echo "FAIL  not built yet, run: $0"; exit 1; }
    source "$ws/install/setup.bash"
    "$@"
}
maps="$computer/maps"
number() { [[ "$1" =~ ^-?[0-9]+([.,][0-9]+)?$ ]] || { echo "FAIL  needs a number, e.g. 0.5"; exit 1; }; echo "${1/,/.}"; }

case "${1:-start}" in
    move)   v=$(number "$2"); ros ros2 topic pub --once /robot_bridge/move std_msgs/msg/Float32 "{data: $v}" > /dev/null; echo "sent move $v m"; exit ;;
    rotate) v=$(number "$2"); ros ros2 topic pub --once /robot_bridge/rotate std_msgs/msg/Float32 "{data: $v}" > /dev/null; echo "sent rotate $v deg"; exit ;;
    status) ros ros2 topic echo --once /robot_bridge/status; exit ;;
    result) ros ros2 topic echo /robot_bridge/result; exit ;;
    odom)   ros ros2 topic echo --once /odom; exit ;;
    scan)   ros ros2 topic echo --once /scan; exit ;;
    pose)   ros ros2 topic echo --once /robot_bridge/pose; exit ;;
    velocity) ros ros2 topic echo --once /robot_bridge/velocity; exit ;;
    heading) ros ros2 topic echo --once /robot_bridge/heading; exit ;;
    clear)  ros ros2 service call /robot_bridge/clear_queue std_srvs/srv/Trigger; exit ;;
    map)    ros ros2 topic echo --once /map_metadata; exit ;;
    save_map)
        [[ "$2" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "FAIL  save_map needs a name, e.g. save_map room"; exit 1; }
        mkdir -p "$maps"
        ros ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '$maps/$2'}}"
        ros ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$maps/$2'}"
        echo "saved $maps/$2.*"; exit ;;
    view)   ros ros2 run rviz2 rviz2 -d "$ws/install/robot_bridge/share/robot_bridge/config/robot_bridge.rviz" -f "${2:-map}"; exit ;;
    cancel) ros ros2 service call /robot_bridge/cancel std_srvs/srv/Trigger; exit ;;
    reboot) ros ros2 service call /robot_bridge/reboot std_srvs/srv/Trigger; exit ;;
    debug)  ros ros2 service call /robot_bridge/enter_debug std_srvs/srv/Trigger; sleep 1; ros ros2 topic echo --once /robot_bridge/settings; exit ;;
    settings) ros ros2 topic echo --once /robot_bridge/settings; exit ;;
    config)
        python3 -c "import fastapi, uvicorn" 2> /dev/null || { echo "FAIL  needs FastAPI: sudo apt install python3-fastapi python3-uvicorn"; exit 1; }
        echo "== settings page: http://localhost:8000  (Ctrl+C stops it)"
        ros python3 "$computer/Configurator/main.py"; exit ;;
    start|bridge|rviz) ;;
    *)      echo "FAIL  unknown action '$1' (see the top of $0)"; exit 1 ;;
esac

mkdir -p "$ws/src"
[ -e "$ws/src/robot_bridge" ] || ln -s "$computer" "$ws/src/robot_bridge"
cd "$ws"
args=()
command -v ninja > /dev/null && args=(--cmake-args -G Ninja)
echo "== colcon build ${args[*]}"
colcon build --packages-select robot_bridge "${args[@]}"
source install/setup.bash

# server address the firmware connects to (robot/.env, or .env.example when there is no .env)
main="$computer/../robot/main/main.cpp"
env="$computer/../robot/.env"
[ -f "$env" ] || env="$computer/../robot/.env.example"
ip=$(grep -oP '^\s*SERVER_IP\s*=\s*"?\K[\d.]+' "$env" 2> /dev/null || true)
grep -q 'wifiEnabled\s*=\s*true' "$main" 2> /dev/null || echo "WARN  firmware has wifiEnabled = false: the robot will not connect"
if [ -n "$ip" ] && ! hostname -I | tr ' ' '\n' | grep -qx "$ip"; then
    echo "WARN  robot connects to $ip, this PC has: $(hostname -I)"
fi

slam=true
rviz=false
[ "${1:-start}" = bridge ] && slam=false
[ "${1:-start}" = rviz ] && rviz=true
if $slam && ! ros2 pkg prefix slam_toolbox > /dev/null 2>&1; then
    echo "FAIL  slam_toolbox not installed: sudo apt install ros-$distro-slam-toolbox ros-$distro-nav2-map-server"
    echo "      (or start without SLAM: $0 bridge)"
    exit 1
fi

echo "== node waiting for the robot (SLAM: $slam). Ctrl+C stops it."
exec ros2 launch robot_bridge robot_bridge.launch.xml slam:=$slam rviz:=$rviz
