# =========================
# File: launch.sh
# =========================
#!/usr/bin/env bash
set -Eeuo pipefail

MODE="${1:--sim}"   # sim | real

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -f "$SCRIPT_DIR/docker-compose.yml" ]; then
    DOCKER_DIR="$SCRIPT_DIR"
    REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
elif [ -f "$SCRIPT_DIR/docker/docker-compose.yml" ]; then
    REPO_DIR="$SCRIPT_DIR"
    DOCKER_DIR="$SCRIPT_DIR/docker"
else
    echo "Could not locate docker-compose.yml"
    exit 1
fi

COMPOSE_FILE="$DOCKER_DIR/docker-compose.yml"
ENV_FILE="$DOCKER_DIR/.env"

FIND_ROBOT_SH="$DOCKER_DIR/find_robot.sh"
if [ ! -f "$FIND_ROBOT_SH" ] && [ -f "$REPO_DIR/find_robot.sh" ]; then
    FIND_ROBOT_SH="$REPO_DIR/find_robot.sh"
fi

CONDA_ENV="${CONDA_ENV:-saw}"
CONDA_DIR="${CONDA_DIR:-$HOME/miniforge3/etc/profile.d/conda.sh}"
CLIENT_CMD="${CLIENT_CMD:-python robot_client/examples/head.py}"
SERVER_CMD="${SERVER_CMD:-python src/custom/robot_api/servers/zmq_server.py}"
GAZEBO_LAUNCH_CMD="${GAZEBO_LAUNCH_CMD:-roslaunch sawyer_gazebo sawyer_world.launch}"
SERVICE_NAME="${SERVICE_NAME:-robot_dev}"
IMAGE_NAME="${IMAGE_NAME:-sawyer_dev:latest}"
ROS_DISTRO="${ROS_DISTRO:-noetic}"
ROBOT_HOSTNAME="${ROBOT_HOSTNAME:-021607CP00070.local}"

compose() {
    docker compose -f "$COMPOSE_FILE" "$@"
}

require_cmd() {
    command -v "$1" >/dev/null 2>&1 || {
        echo "Missing command: $1"
        exit 1
    }
}

wait_for_container() {
    local retries="${1:-10}"
    local i
    for ((i=1; i<=retries; i++)); do
        if compose ps --status running --services 2>/dev/null | grep -qx "$SERVICE_NAME"; then
            echo "Container is running"
            return 0
        fi
        echo "Waiting for container, attempt $i/$retries"
        sleep 1
    done
    echo "Container service '$SERVICE_NAME' did not become ready"
    return 1
}

wait_for_roscore() {
    local retries="${1:-10}"
    local i
    for ((i=1; i<=retries; i++)); do
        if compose exec -T "$SERVICE_NAME" bash -lc "
            source /opt/ros/$ROS_DISTRO/setup.bash
            export ROS_MASTER_URI='$ROS_MASTER_URI'
            export ROS_HOSTNAME='$ROS_HOSTNAME'
            export ROS_IP='$ROS_IP'
            rosparam list >/dev/null 2>&1
        "; then
            echo "roscore is ready"
            return 0
        fi
        echo "Waiting for roscore, attempt $i/$retries"
        sleep 1
    done
    echo "roscore did not become ready"
    return 1
}

build_if_needed() {
    if docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
        echo "Image $IMAGE_NAME already exists"
    else
        echo "Image $IMAGE_NAME not found, building"
        compose build "$SERVICE_NAME"
    fi
}

write_env_file() {
    cat > "$ENV_FILE" <<EOF
DISPLAY=${DISPLAY:-:0}
QT_X11_NO_MITSHM=1
HOST_IP=$HOST_IP
ROBOT_IP=$ROBOT_IP
ROBOT_HOSTNAME=$ROBOT_HOSTNAME
ROBOT_MODE=$ROBOT_MODE
ROS_MASTER_URI=$ROS_MASTER_URI
ROS_IP=$ROS_IP
ROS_HOSTNAME=$ROS_HOSTNAME
NVIDIA_VISIBLE_DEVICES=all
NVIDIA_DRIVER_CAPABILITIES=all
__NV_PRIME_RENDER_OFFLOAD=1
__GLX_VENDOR_LIBRARY_NAME=nvidia
__VK_LAYER_NV_optimus=NVIDIA_only
EOF
    echo "Wrote $ENV_FILE"
}

make_temp_script() {
    local name="$1"
    local body="$2"
    local f
    f="$(mktemp "/tmp/${name}.XXXXXX.sh")"
    cat > "$f" <<EOF
#!/usr/bin/env bash
set -Eeuo pipefail
$body
EOF
    chmod +x "$f"
    echo "$f"
}

open_terminal() {
    local title="$1"
    local script_path="$2"

    if command -v gnome-terminal >/dev/null 2>&1; then
        gnome-terminal --title="$title" -- "$script_path" &
        return 0
    fi

    if command -v x-terminal-emulator >/dev/null 2>&1; then
        x-terminal-emulator -e "$script_path" &
        return 0
    fi

    if command -v konsole >/dev/null 2>&1; then
        konsole --new-tab -p tabtitle="$title" -e "$script_path" &
        return 0
    fi

    if command -v xfce4-terminal >/dev/null 2>&1; then
        xfce4-terminal --title="$title" --command="$script_path" &
        return 0
    fi

    if command -v xterm >/dev/null 2>&1; then
        xterm -T "$title" -e "$script_path" &
        return 0
    fi

    echo "No terminal emulator found, running '$title' in background"
    bash "$script_path" >"/tmp/${title// /_}.log" 2>&1 &
}

require_cmd docker
require_cmd bash

if [ "$MODE" = "real" ]; then
    if [ ! -f "$FIND_ROBOT_SH" ]; then
        echo "Could not locate find_robot.sh"
        exit 1
    fi

    eval "$("$FIND_ROBOT_SH")"

    export ROS_MASTER_URI="http://${ROBOT_IP}:11311"
    export ROS_HOSTNAME="$HOST_IP"
    export ROS_IP="$HOST_IP"
    export HOST_IP
    export ROBOT_IP
    export ROBOT_MODE="real"
else
    export ROS_MASTER_URI="http://127.0.0.1:11311"
    export ROS_HOSTNAME="127.0.0.1"
    export ROS_IP="127.0.0.1"
    export HOST_IP="127.0.0.1"
    export ROBOT_IP="127.0.0.1"
    export ROBOT_MODE="sim"
fi

write_env_file

cd "$DOCKER_DIR"

xhost +local:root >/dev/null 2>&1 || true
xhost +local:docker >/dev/null 2>&1 || true

build_if_needed

echo "Starting container in mode: $ROBOT_MODE"
compose up -d "$SERVICE_NAME"

wait_for_container

if [ "$MODE" = "sim" ]; then
    echo "Killing host ROS processes before starting fresh roscore"
    pkill -f '[r]oscore' >/dev/null 2>&1 || true
    pkill -f '[r]osmaster' >/dev/null 2>&1 || true
    pkill -f '[r]osout' >/dev/null 2>&1 || true

    ROSCORE_SCRIPT="$(make_temp_script "sawyer_roscore" "
cd '$DOCKER_DIR'
docker compose -f '$COMPOSE_FILE' exec '$SERVICE_NAME' bash -lc \"
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/ros_ws
[ -f devel/setup.bash ] && source devel/setup.bash || true
export ROS_MASTER_URI='$ROS_MASTER_URI'
export ROS_HOSTNAME='$ROS_HOSTNAME'
export ROS_IP='$ROS_IP'

echo 'Killing container ROS processes'
pkill -f '[r]oscore' >/dev/null 2>&1 || true
pkill -f '[r]osmaster' >/dev/null 2>&1 || true
pkill -f '[r]osout' >/dev/null 2>&1 || true
sleep 2

echo 'Starting roscore'
roscore
\"

exec bash
")"

    echo "Opening roscore terminal"
    open_terminal "Sawyer roscore" "$ROSCORE_SCRIPT"

    echo "Waiting for roscore"
    wait_for_roscore

    GAZEBO_SCRIPT="$(make_temp_script "sawyer_gazebo" "
cd '$DOCKER_DIR'
docker compose -f '$COMPOSE_FILE' exec '$SERVICE_NAME' bash -lc \"
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/ros_ws
if [ ! -f devel/setup.bash ] || ! python -c 'import intera_core_msgs' >/dev/null 2>&1; then
    echo 'Running catkin_make'
    catkin_make
fi
source devel/setup.bash
export ROS_MASTER_URI='$ROS_MASTER_URI'
export ROS_HOSTNAME='$ROS_HOSTNAME'
export ROS_IP='$ROS_IP'

echo 'Launching Gazebo'
$GAZEBO_LAUNCH_CMD
\"

exec bash
")"

    echo "Opening Gazebo terminal"
    open_terminal "Sawyer Gazebo" "$GAZEBO_SCRIPT"
fi

ZMQ_SCRIPT="$(make_temp_script "sawyer_zmq_server" "
cd '$DOCKER_DIR'
docker compose -f '$COMPOSE_FILE' exec '$SERVICE_NAME' bash -lc \"
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/ros_ws
if [ ! -f devel/setup.bash ] || ! python -c 'import intera_core_msgs' >/dev/null 2>&1; then
    echo 'Running catkin_make'
    catkin_make
fi
source devel/setup.bash
export ROS_MASTER_URI='$ROS_MASTER_URI'
export ROS_HOSTNAME='$ROS_HOSTNAME'
export ROS_IP='$ROS_IP'
export ROBOT_MODE='$ROBOT_MODE'

echo 'Restarting ZMQ server'
pkill -f 'robot_api/servers/zmq_server.py' >/dev/null 2>&1 || true
sleep 1
$SERVER_CMD
\"

exec bash
")"

echo "Opening ZMQ server terminal"
open_terminal "Sawyer ZMQ Server" "$ZMQ_SCRIPT"

CLIENT_SCRIPT="$(make_temp_script "sawyer_client" "
cd '$REPO_DIR'
if [ -f '$CONDA_DIR' ]; then
    source '$CONDA_DIR'
    conda activate '$CONDA_ENV'
fi
export ROS_MASTER_URI='$ROS_MASTER_URI'
export ROS_HOSTNAME='$ROS_HOSTNAME'
export ROS_IP='$ROS_IP'

echo 'Running client example'
$CLIENT_CMD

exec bash
")"

echo "Opening client terminal"
open_terminal "Sawyer Client" "$CLIENT_SCRIPT"

echo "Launch sequence started"
