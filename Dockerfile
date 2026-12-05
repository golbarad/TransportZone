FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    build-essential \
    git \
    python3-pip \
    python3-catkin-tools \
    python3-opencv \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-gazebo-ros-control \
    ros-noetic-mavros \
    ros-noetic-mavros-extras \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace/catkin_workspace

RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc

CMD ["bash"]