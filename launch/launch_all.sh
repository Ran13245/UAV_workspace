#!/bin/bash

IMAGE_NAME="ran13245/ros-noetic-mavros:1.9"

#nmcli dev wifi hotspot ifname wlan0 ssid cat password 12345678


# 设置串口
stty -F /dev/ttyS1 speed 921600 cs8 -cstopb -parenb -echo

# 定义一个函数来启动容器
run_docker_container() {
    local container_name=$1
    local launch_script=$2

    docker run -d --rm --pid=host --ipc=host --net=host --privileged --device /dev/dri \
        -v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule='c 189:* rmw' \
        -v /home/cat/workspace:/workspace --name "$container_name" \
        $IMAGE_NAME /workspace/launch/$launch_script
    echo "$container_name"
    sleep 20
}

# 启动各个容器
run_docker_container "lvio" "launch_lvio.sh"
run_docker_container "livox" "launch_livox.sh"
run_docker_container "acfly" "launch_acfly.sh"
#run_docker_container "camera" "launch_camera.sh"

echo "all done"

