#!/bin/bash

set -e

EVALUATE=false
LIDAR=false
case "${1:-}" in
    "") GUI=false ;;
    --gui) GUI=true ;;
    --evaluate-wheel) GUI=false; EVALUATE=true ;;
    --evaluate-lidar) GUI=false; EVALUATE=true; LIDAR=true ;;
    *) echo "Usage: $0 [--gui|--evaluate-wheel|--evaluate-lidar]" >&2; exit 2 ;;
esac

cd "$(dirname "$0")"

source /opt/ros/humble/setup.bash
source install/setup.bash

export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"

ROOT="$(pwd)"
if "$LIDAR"; then
    MAP="${PROI_LIDAR_MAP:-$ROOT/src/my_cool_project/maps/my_map_1cm_world.yaml}"
else
    MAP="$ROOT/src/my_cool_project/maps/my_map.yaml"
fi
RVIZ_CONFIG="$ROOT/config/tb3_navigation2.rviz"
TB3_PARAMS="$(ros2 pkg prefix --share turtlebot3_navigation2)/param/humble/${TURTLEBOT3_MODEL}.yaml"

mkdir -p log
LOG_DIR="$(mktemp -d log/m0-startup.XXXXXX)"

PIDS=()

cleanup() {
    echo "Stopping PROI processes..."
    for pid in "${PIDS[@]}"; do
        kill -INT -- "-$pid" 2>/dev/null || true
    done
    sleep 3
    for pid in "${PIDS[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
    done
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

start_process() {
    local name="$1"
    shift
    echo "Starting $name..."
    setsid "$@" > "$LOG_DIR/$name.log" 2>&1 &
    PIDS+=("$!")
}

wait_until() {
    local description="$1"
    shift
    local deadline=$((SECONDS + 90))

    echo "Waiting for $description..."

    until "$@" >/dev/null 2>&1; do
        if [[ -n "${wheel_pid:-}" ]] && ! kill -0 "$wheel_pid" 2>/dev/null; then
            echo "Wheel node exited. See $LOG_DIR/wheel.log" >&2
            exit 1
        fi
        if (( SECONDS >= deadline )); then
            echo "Timeout waiting for $description"
            echo "Check logs in $LOG_DIR"
            exit 1
        fi
        sleep 1
    done

    echo "$description ready."
}

lifecycle_active() {
    timeout 5s ros2 lifecycle get "$1" 2>/dev/null |
        grep -Fxq 'active [3]'
}

if "$LIDAR" && pgrep -x gzserver >/dev/null; then
    echo "Gazebo is already running. Stop the existing simulation before evaluation." >&2
    exit 1
fi

# 1. Simulation
start_process gazebo \
    ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

wait_until "Odometry" \
    timeout 5s ros2 topic echo /odom --once

wait_until "LiDAR" \
    timeout 5s ros2 topic echo /scan --once --qos-reliability best_effort

# 2. Navigation and localization
if "$LIDAR" && [[ "${PROI_LIDAR_EXPERIMENT:-mission}" == "stationary" ]]; then

    echo "Controlled calibration: starting standalone map server."

    start_process map_server \
        ros2 run nav2_map_server map_server \
        --ros-args -p use_sim_time:=true -p yaml_filename:="$MAP"

    wait_until "Map server lifecycle service" \
        timeout 5s ros2 lifecycle get /map_server

    timeout 30s ros2 lifecycle set /map_server configure
    timeout 30s ros2 lifecycle set /map_server activate

    wait_until "Map server" lifecycle_active /map_server

else
    # 2. Navigation and localization
    start_process localization \
        ros2 launch nav2_bringup localization_launch.py \
        use_sim_time:=True \
        autostart:=True \
        use_composition:=False \
        map:="$MAP" \
        params_file:="$TB3_PARAMS"

    wait_until "Map server" lifecycle_active /map_server
    wait_until "AMCL" lifecycle_active /amcl

    # 3. Initialize localization
    echo "Publishing initial pose..."

    if ! timeout 20s ros2 run my_cool_project initial_pose_publisher; then
        echo "Initial pose publisher did not exit normally."
        if "$EVALUATE"; then exit 1; fi
    fi

    # Wait until AMCL has established map -> odom.
    wait_until "AMCL map transform" bash -c \
        'timeout 6s ros2 run tf2_ros tf2_echo map odom 2>/dev/null | grep -q "Translation:"'

    # Start navigation only after successful localization.
    start_process nav2 \
        ros2 launch nav2_bringup navigation_launch.py \
        use_sim_time:=True \
        autostart:=True \
        use_composition:=False \
        params_file:="$TB3_PARAMS"

    # 4. Verify navigation readiness
    wait_until "Planner" lifecycle_active /planner_server
    wait_until "Controller" lifecycle_active /controller_server
    wait_until "Behavior Tree navigator" lifecycle_active /bt_navigator
fi

if "$EVALUATE"; then
    echo "Process logs: $LOG_DIR"
    start_process wheel "$(ros2 pkg prefix sensor_models)/lib/sensor_models/wheel_odometry_node" \
        --ros-args -p use_sim_time:=true
    wheel_pid=$!
    for topic in /joint_states /odom /wheel/odom; do
        wait_until "Data on $topic" timeout 5s ros2 topic echo "$topic" --once \
            --qos-reliability best_effort
    done

    # The coordinator owns both recording and navigation. Only a complete
    # mission can request export. Normal completion waits for plotting too.
    if "$LIDAR"; then
        start_process evaluation python3 -u analysis/run_lidar_experiment.py "$wheel_pid" "$LOG_DIR"
    else
        start_process evaluation python3 -u analysis/run_wheel_experiment.py "$wheel_pid"
    fi
    evaluation_pid=$!
    if wait "$evaluation_pid"; then
        sed -n '/=== Synchronization ===/,$p' "$LOG_DIR/evaluation.log"
        exit 0
    else
        status=$?
        tail -n 15 "$LOG_DIR/evaluation.log" >&2
        echo "Evaluation failed. See $LOG_DIR" >&2
        exit "$status"
    fi
fi

# 5. Start probabilistic filters
if ! "$GUI"; then
    start_process filters ros2 launch filters filters.launch.py
fi

# In interactive mode the GUI owns RViz so it can clear cached displays.
if "$GUI"; then
    start_process gui env PROI_RVIZ_CONFIG="$RVIZ_CONFIG" PROI_RVIZ_LOG="$ROOT/$LOG_DIR/rviz.log" \
        ros2 run my_cool_project demo_gui
    gui_pid=$!
    echo "Quit or close the controller window to stop the whole stack."
else
    start_process rviz rviz2 -d "$RVIZ_CONFIG" --ros-args -p use_sim_time:=true
    start_process demo ros2 run my_cool_project run_demo
    echo "PROI demonstration started."
fi
echo "Process logs: $LOG_DIR"
echo "Press Ctrl+C to stop the demonstration."

if "$GUI"; then
    # Once the controller has canceled navigation and stopped its filters,
    # exiting the script runs the EXIT trap for this session's process groups.
    wait "$gui_pid"
else
    wait
fi
