#!/usr/bin/env bash
# Shared helpers for Chess UR5e simulation scripts.

PROJECT_DIR="${PROJECT_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"
CONTAINER_NAME="chess_ur5e_sim"
IMAGE_NAME="ros2-jazzy-gazebo"

detect_mode() {
    local requested="${1:-}"
    case "$requested" in
        --native|native)
            MODE="native"
            ;;
        --docker|docker)
            MODE="docker"
            ;;
        *)
            if command -v docker >/dev/null 2>&1 && \
               docker ps --format '{{.Names}}' 2>/dev/null | grep -q "^${CONTAINER_NAME}$"; then
                MODE="docker"
            else
                MODE="native"
            fi
            ;;
    esac

    DOCKER_FLAGS="-i"
    if [ -t 0 ]; then
        DOCKER_FLAGS="-it"
    fi
}

source_ros_env() {
    local ros_version="${ROS_DISTRO:-jazzy}"
    if [ ! -d "/opt/ros/$ros_version" ] && [ -d "/opt/ros/humble" ]; then
        ros_version="humble"
    fi
    if [ -f "/opt/ros/${ros_version}/setup.bash" ]; then
        # shellcheck disable=SC1090
        source "/opt/ros/${ros_version}/setup.bash"
    fi
    if [ -f "$PROJECT_DIR/install/setup.bash" ]; then
        # shellcheck disable=SC1091
        source "$PROJECT_DIR/install/setup.bash"
    fi
}

load_speed_scale() {
    if [ -z "${ROBOT_SPEED_SCALE:-}" ] && [ -f "$PROJECT_DIR/.sim_speed_scale" ]; then
        ROBOT_SPEED_SCALE="$(cat "$PROJECT_DIR/.sim_speed_scale")"
    fi
    export ROBOT_SPEED_SCALE="${ROBOT_SPEED_SCALE:-1.0}"
}

wait_for_controllers() {
    local mode="${1:-${MODE:-native}}"
    local timeout="${2:-40}"
    local elapsed=0
    local ctrl_status=""

    echo -n "⏳ Attesa attivazione controller ROS 2 (arm_controller, gripper_controller)..."
    while [ "$elapsed" -lt "$timeout" ]; do
        sleep 2
        elapsed=$((elapsed + 2))
        echo -n "."

        if [ "$mode" = "docker" ]; then
            ctrl_status=$(docker exec "$CONTAINER_NAME" bash -c \
                "source /opt/ros/jazzy/setup.bash && ros2 control list_controllers 2>/dev/null" || true)
        else
            ctrl_status=$(ros2 control list_controllers 2>/dev/null || true)
        fi

        if echo "$ctrl_status" | grep -q "arm_controller" && \
           echo "$ctrl_status" | grep -q "gripper_controller" && \
           echo "$ctrl_status" | grep -q "joint_state_broadcaster"; then
            echo ""
            return 0
        fi
    done

    echo ""
    return 1
}
