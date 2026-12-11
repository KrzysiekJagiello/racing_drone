# RPi 5 (arm64): OpenVINS + MAVROS + kamera CSI (libcamera), bez symulacji
#   docker build -t racing_drone_rpi -f rpi/Dockerfile rpi
#   docker run -d --name vio --privileged --net=host --ipc=host -v /dev:/dev -v ~/racing_drone:/home/ros/ros2_ws racing_drone_rpi sleep infinity
FROM ros:humble-ros-base

ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=$USER_UID

# 1. Konfiguracja uzytkownika (dialout dla FC, video dla kamery)
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd -s /bin/bash --uid $USER_UID --gid $USER_GID -G dialout,video -m $USERNAME \
    && apt-get update \
    && apt-get install -y sudo \
    && echo "$USERNAME ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME \
    && rm -rf /var/lib/apt/lists/*

# 2. Narzedzia, zaleznosci OpenVINS, MAVROS, sterownik kamery
RUN apt-get update && apt-get install -y \
    nano git curl wget tmux v4l-utils python3-pip \
    libeigen3-dev libboost-all-dev libceres-dev libopencv-dev libopencv-contrib-dev \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-nav-msgs \
    ros-humble-mavros \
    ros-humble-mavros-extras \
    ros-humble-v4l2-camera \
    ros-humble-rosbag2 \
    && rm -rf /var/lib/apt/lists/*

# Instalacja GeographicLib dla MAVROS
RUN /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh

# 3. libcamera z forka Raspberry Pi (ta z apt nie obsluguje kamer CSI na RPi 5), meson z pip (apt ma 0.61, potrzeba >= 1.0.1)
RUN apt-get update && apt-get install -y \
    ninja-build pkg-config python3-yaml python3-ply python3-jinja2 \
    libyaml-dev libgnutls28-dev openssl nlohmann-json3-dev \
    ros-humble-camera-info-manager ros-humble-rclcpp-components ros-humble-diagnostic-msgs \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install "meson>=1.0.1"

RUN git clone --depth 1 -b v0.8.0+rpt20261104 https://github.com/raspberrypi/libcamera.git /tmp/libcamera \
    && cd /tmp/libcamera \
    && meson setup build --buildtype=release --prefix=/usr/local \
       -Dpipelines=rpi/pisp -Dipas=rpi/pisp -Dudev=disabled -Dv4l2=disabled \
       -Dgstreamer=disabled -Dpycamera=disabled -Dtracing=disabled -Drpi-awb-nn=disabled -Dsoftisp-gpu=disabled \
       -Dcam=disabled -Dqcam=disabled -Dlc-compliance=disabled -Ddocumentation=disabled -Dtest=false \
    && ninja -C build install \
    && ldconfig \
    && rm -rf /tmp/libcamera

USER $USERNAME
WORKDIR /home/$USERNAME/ros2_ws

# 4. camera_ros kompilowany ze zrodel (pod libcamera wyzej) — poza ros2_ws (bind mount go nadpisuje)
RUN mkdir -p /home/$USERNAME/camera_ws/src \
    && git clone --depth 1 -b 0.8.1 https://github.com/christianrauch/camera_ros.git /home/$USERNAME/camera_ws/src/camera_ros \
    && /bin/bash -c "cd /home/$USERNAME/camera_ws \
    && source /opt/ros/humble/setup.bash \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release"

# 5. Zmienne srodowiskowe
RUN echo "source /opt/ros/humble/setup.bash" >> /home/$USERNAME/.bashrc \
    && echo "source /home/$USERNAME/camera_ws/install/setup.bash" >> /home/$USERNAME/.bashrc \
    && echo "[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash" >> /home/$USERNAME/.bashrc
