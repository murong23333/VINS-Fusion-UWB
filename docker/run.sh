#!/bin/bash
trap : SIGTERM SIGINT

function echoUsage()
{
    echo -e "Usage: ./run.sh [FLAG] LAUNCH_FILE \n\
            \t -l with loop fusion \n\
            \t -g with global fusion \n\
            \t -k with kitti \n\
            \t -h help" >&2
}

function absPath() 
{
    if [ -d "$1" ]; then
        (cd "$1"; pwd)
    elif [ -f "$1" ]; then
        if [[ $1 = /* ]]; then
            echo "$1"
        elif [[ $1 == */* ]]; then
            echo "$(cd "${1%/*}"; pwd)/${1##*/}"
        else
            echo "$(pwd)/$1"
        fi
    fi
}

function relativePath()
{
    source=$1
    target=$2
    common_part=$source
    result=""
    while [[ "${target#$common_part}" == "${target}" ]]; do
        common_part="$(dirname $common_part)"
        if [[ -z $result ]]; then
            result=".."
        else
            result="../$result"
        fi
    done
    if [[ $common_part == "/" ]]; then
        result="$result/"
    fi
    forward_part="${target#$common_part}"
    if [[ -n $result ]] && [[ -n $forward_part ]]; then
        result="$result$forward_part"
    elif [[ -n $forward_part ]]; then
        result="${forward_part:1}"
    fi
    echo $result
}

if [ "$#" -lt 1 ]; then
  echoUsage
  exit 1
fi

LOOP_FUSION=0
GLOBAL_FUSION=0
KITTI=0

while getopts "hglk" opt; do
    case "$opt" in
        h) echoUsage; exit 0 ;;
        g) GLOBAL_FUSION=1 ;;
        l) LOOP_FUSION=1 ;;
        k) KITTI=1 ;;
        *) echoUsage; exit 1 ;;
    esac
done

if [ $KITTI -eq 0 ]; then
    CONFIG_IN_DOCKER="/root/catkin_ws/src/VINS-Fusion/$(relativePath $(absPath ..) $(absPath ${*: -1}))"
else
    CONFIG_IN_DOCKER="/root/catkin_ws/src/VINS-Fusion/$(relativePath $(absPath ..) $(absPath ${*: -2:1}))"
    KITTI_DATASET="$(absPath ${*: -1})"
fi

xhost +local:root > /dev/null 2>&1

VINS_FUSION_DIR=$(absPath "..")

DOCKER_RUN_BASE="docker run -it --rm --net=host --ipc=host \
    -e DISPLAY=$DISPLAY \
    -e ROS_IP=127.0.0.1 \
    -e ROS_MASTER_URI=http://127.0.0.1:11311 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v /etc/machine-id:/etc/machine-id:ro \
    -e QT_X11_NO_MITSHM=1 \
    -e LIBGL_ALWAYS_SOFTWARE=1 \
    -v ${HOST_OUT_DIR:-/home/cheng/outputs}:/root/outputs \
    -v ${VINS_FUSION_DIR}:/root/catkin_ws/src/VINS-Fusion/"

# Noetic uses /opt/ros/noetic
CMD_SETUP="cd /root/catkin_ws/; \
    mkdir -p /root/outputs; \
    catkin config --env-cache --extend /opt/ros/\${ROS_DISTRO} --cmake-args -DCMAKE_BUILD_TYPE=Release; \
    catkin build; \
    source devel/setup.bash; \
    roscore & \
    sleep 2; \
    rosparam set use_sim_time true; \
    sleep 1; \
    rosrun rviz rviz -d /root/catkin_ws/src/VINS-Fusion/config/vins_rviz_config.rviz > /root/catkin_ws/src/VINS-Fusion/rviz_error.log 2>&1 & \
    sleep 2;"

if [ $KITTI -eq 0 ]; then
    if [ $LOOP_FUSION -eq 0 ]; then
        ${DOCKER_RUN_BASE} \
        ros:vins-fusion \
        /bin/bash -c \
        "${CMD_SETUP} rosrun vins vins_node ${CONFIG_IN_DOCKER}"
    else
        ${DOCKER_RUN_BASE} \
        ros:vins-fusion \
        /bin/bash -c \
        "${CMD_SETUP} rosrun loop_fusion loop_fusion_node ${CONFIG_IN_DOCKER} & \
         rosrun vins vins_node ${CONFIG_IN_DOCKER}"
    fi
else
    if [ $LOOP_FUSION -eq 1 ]; then
        ${DOCKER_RUN_BASE} \
        -v ${KITTI_DATASET}:/root/kitti_dataset/ \
        ros:vins-fusion \
        /bin/bash -c \
        "${CMD_SETUP} rosrun loop_fusion loop_fusion_node ${CONFIG_IN_DOCKER} & \
         rosrun vins kitti_odom_test ${CONFIG_IN_DOCKER} /root/kitti_dataset/"
    elif [ $GLOBAL_FUSION -eq 1 ]; then
        ${DOCKER_RUN_BASE} \
        -v ${KITTI_DATASET}:/root/kitti_dataset/ \
        ros:vins-fusion \
        /bin/bash -c \
        "${CMD_SETUP} rosrun global_fusion global_fusion_node & \
         rosrun vins kitti_gps_test ${CONFIG_IN_DOCKER} /root/kitti_dataset/"
    else
        ${DOCKER_RUN_BASE} \
        -v ${KITTI_DATASET}:/root/kitti_dataset/ \
        ros:vins-fusion \
        /bin/bash -c \
        "${CMD_SETUP} rosrun vins kitti_odom_test ${CONFIG_IN_DOCKER} /root/kitti_dataset/"
    fi
fi
