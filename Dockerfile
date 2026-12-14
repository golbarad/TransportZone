FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    build-essential \
    git \
    python3-pip \
    python3-catkin-tools \
    ros-noetic-rosbridge-server \
    python3-opencv \
    ros-noetic-web-video-server \
    ros-noetic-rqt-image-view \
    ros-noetic-tf2-web-republisher \
    python3-qrcode \
    python3-pil \
    python3-yaml \
    ros-noetic-xacro \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-gazebo-ros-control \
    ros-noetic-mavros \
    ros-noetic-mavros-extras \
    && rm -rf /var/lib/apt/lists/*

# В OpenCV из Ubuntu 20.04 отсутствует декодер QR (QUIRC).
RUN python3 -m pip install --no-cache-dir --only-binary=:all: zxing-cpp==2.2.0

# Данные геоида сохраняются в образе и доступны после пересоздания контейнера.
RUN bash /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh \
    && test -r /usr/share/GeographicLib/geoids/egm96-5.pgm

WORKDIR /workspace/catkin_workspace

RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc

CMD ["bash"]
