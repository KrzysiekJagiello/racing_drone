# RPi 5

OpenVINS on the drone with the CSI camera (camera_ros) and the FC IMU through MAVROS, no flight.

## Build

    docker build -t racing_drone_rpi -f rpi/Dockerfile rpi
    docker run -d --name vio --privileged --net=host --ipc=host -v /dev:/dev -v ~/racing_drone:/home/ros/ros2_ws racing_drone_rpi sleep infinity
    docker exec -it vio bash

In the container, the first time:

    git submodule update --init
    MAKEFLAGS=-j2 colcon build --symlink-install --parallel-workers 1 \
        --packages-up-to ov_msckf vio_launcher --cmake-args -DCMAKE_BUILD_TYPE=Release

## Run

    ./tmux_vio_hw.sh
    FCU_URL=serial:///dev/ttyAMA0:921600 ./tmux_vio_hw.sh     # FC on the UART instead of USB
