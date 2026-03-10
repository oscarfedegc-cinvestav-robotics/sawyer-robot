#!/usr/bin/env bash
set -e

# sudo chown -R kid:kid /home/kid/ros_ws
# chmod -R u+rwX /home/kid/ros_ws

REPO_DIR="$HOME/Documents/GitHub/sawyer-robot"
CONDA_ENV="saw"
CONDA_DIR="$HOME/miniforge3/etc/profile.d/conda.sh"
COMPOSE_FILE="$REPO_DIR/docker/docker-compose.yml"
MODE="${1:-sim}"  # sim | real

cd "$REPO_DIR"

if [ "$MODE" = "real" ]; then
    eval "$(./find_robot.sh)"
    export ROS_MASTER_URI="http://${ROBOT_IP}:11311"
    export ROS_HOSTNAME="${HOST_IP}"
    export ROS_IP="${HOST_IP}"
    export ROBOT_MODE="real"
else
    export ROS_MASTER_URI="http://127.0.0.1:11311"
    export ROS_HOSTNAME="127.0.0.1"
    export ROS_IP="127.0.0.1"
    export ROBOT_MODE="sim"
fi

ROS_ENV="
source /opt/ros/noetic/setup.bash
cd ~/ros_ws
source devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI}
export ROS_HOSTNAME=${ROS_HOSTNAME}
export ROS_IP=${ROS_IP}
"

GAZEBO_ENV="
source /opt/ros/noetic/setup.bash
cd ~/ros_ws
if ! python -c \"import intera_core_msgs\" >/dev/null 2>&1; then
  catkin_make
fi
source devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI}
export ROS_HOSTNAME=${ROS_HOSTNAME}
export ROS_IP=${ROS_IP}
"

SERVER_ENV="
source /opt/ros/noetic/setup.bash
cd ~/ros_ws
if ! python -c \"import intera_core_msgs\" >/dev/null 2>&1; then
  catkin_make
fi
source devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI}
export ROS_HOSTNAME=${ROS_HOSTNAME}
export ROS_IP=${ROS_IP}
export ROBOT_MODE=${ROBOT_MODE}
"

if [ "$MODE" = "sim" ]; then
    ./docker/run.sh --sim
else
    ./docker/run.sh
fi

sleep 3

if [ "$MODE" = "sim" ]; then
    docker compose -f "$COMPOSE_FILE" exec -d robot_dev bash -lc "
$ROS_ENV
roscore
"

    sleep 2

    gnome-terminal --title="Sawyer Gazebo" -- bash -lc "
    cd '$REPO_DIR'
    docker compose -f '$COMPOSE_FILE' exec robot_dev bash -lc '
$GAZEBO_ENV
roslaunch sawyer_gazebo sawyer_world.launch
'
    exec bash
    "

    sleep 6
fi

gnome-terminal --title="Sawyer ZMQ Server" -- bash -lc "
cd '$REPO_DIR'
docker compose -f '$COMPOSE_FILE' exec robot_dev bash -lc '
$SERVER_ENV
python src/custom/robot_api/servers/zmq_server.py
'
exec bash
"

sleep 4

gnome-terminal --title="Sawyer Client" -- bash -lc "
cd '$REPO_DIR'
source '$CONDA_DIR'
conda activate '$CONDA_ENV'
python robot_client/examples/head.py
exec bash
"