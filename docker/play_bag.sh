#!/bin/bash

if [ -z "$1" ]; then
    echo "Usage: ./play_bag.sh /absolute/or/relative/path/to/your_dataset.bag [additional_rosbag_args]"
    exit 1
fi

BAG_PATH="$(readlink -f $1)"
BAG_DIR="$(dirname $BAG_PATH)"
BAG_FILE="$(basename $BAG_PATH)"
shift 1

echo "Playing rosbag: $BAG_FILE"
echo "Mounted from: $BAG_DIR"

docker run -it --rm --net=host --ipc=host \
    -e ROS_IP=127.0.0.1 \
    -e ROS_MASTER_URI=http://127.0.0.1:11311 \
    -v "$BAG_DIR:/dataset_dir" \
    ros:vins-fusion \
    /bin/bash -c "source /opt/ros/noetic/setup.bash && rosbag play --clock /dataset_dir/$BAG_FILE $@"
