# RPi 5 (arm64): OpenVINS + MAVROS + kamera USB, bez symulacji
#   docker build -t racing_drone_rpi -f rpi/Dockerfile rpi
#   docker run -it --rm --privileged --net=host --ipc=host -v /dev:/dev -v "$PWD":/home/ros/ros2_ws racing_drone_rpi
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

USER $USERNAME
WORKDIR /home/$USERNAME/ros2_ws

# 3. Zmienne srodowiskowe
RUN echo "source /opt/ros/humble/setup.bash" >> /home/$USERNAME/.bashrc \
    && echo "[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash" >> /home/$USERNAME/.bashrc
