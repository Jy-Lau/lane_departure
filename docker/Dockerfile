FROM nvcr.io/nvidia/tensorflow:24.10-tf2-py3

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /

# Install pyrealsense2, pytorch and mmcv
RUN pip install --no-cache-dir pyrealsense2 torch torchvision torchaudio

# Install ROS2 Humble
RUN apt update && apt install -y locales && locale-gen en_US en_US.UTF-8 && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
ENV LANG=en_US.UTF-8
RUN apt install -y curl software-properties-common && add-apt-repository universe && apt update &&\
    export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}') && \
    curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb" && \
    apt install /tmp/ros2-apt-source.deb && apt update && \
    apt upgrade -y && apt install -y ros-humble-desktop python3-colcon-common-extensions ros-humble-diagnostic-updater && \
    apt clean && rm -rf /var/lib/apt/lists/*
RUN source /opt/ros/humble/setup.bash && colcon build

# Clone Interior Monitoring
RUN git clone https://git.hs-coburg.de/TEAM_BLAZE/lane_detection.git /lane_detection
WORKDIR /lane_detection
COPY model.pth /lane_detection/src/lane_detection/model
RUN source /opt/ros/humble/setup.bash && colcon build

# ROS_DOMAIN_ID for Car 11
ENV ROS_DOMAIN_ID=11

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]