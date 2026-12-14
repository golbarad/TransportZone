FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    wget \
    geographiclib-tools \
    libgeographic-dev \
    libeigen3-dev \
    libopencv-dev \
    libprotobuf-dev \
    protobuf-compiler \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    libxml2-dev \
    libxslt1-dev \
    python3-pip \
    python3-catkin-tools \
    python3-numpy \
    python3-opencv \
    python3-qrcode \
    python3-pil \
    python3-yaml \
    ros-noetic-catkin \
    ros-noetic-roslaunch \
    ros-noetic-rospy \
    ros-noetic-rostest \
    ros-noetic-std-msgs \
    ros-noetic-std-srvs \
    ros-noetic-sensor-msgs \
    ros-noetic-geometry-msgs \
    ros-noetic-visualization-msgs \
    ros-noetic-tf \
    ros-noetic-tf2-ros \
    ros-noetic-tf2-geometry-msgs \
    ros-noetic-nodelet \
    ros-noetic-topic-tools \
    ros-noetic-cv-bridge \
    ros-noetic-cv-camera \
    ros-noetic-image-geometry \
    ros-noetic-image-proc \
    ros-noetic-image-transport \
    ros-noetic-rosbridge-server \
    ros-noetic-web-video-server \
    ros-noetic-rqt-image-view \
    ros-noetic-tf2-web-republisher \
    ros-noetic-xacro \
    ros-noetic-gazebo-dev \
    ros-noetic-gazebo-msgs \
    ros-noetic-gazebo-plugins \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-gazebo-ros-control \
    ros-noetic-mavros \
    ros-noetic-mavros-msgs \
    ros-noetic-mavros-extras \
    && rm -rf /var/lib/apt/lists/*

# В OpenCV из Ubuntu 20.04 отсутствует декодер QR (QUIRC).
RUN python3 -m pip install --no-cache-dir --only-binary=:all: zxing-cpp==2.2.0

# Проверяем импорты до подключения томов с Clover и PX4.
RUN . /opt/ros/noetic/setup.sh && python3 -c "import cv2, numpy, PIL, qrcode, yaml, zxingcpp, rospy, tf2_ros, cv_bridge, gazebo_msgs.srv, mavros_msgs.msg, sensor_msgs.msg, std_msgs.msg, std_srvs.srv"

# Данные геоида сохраняются в образе и доступны после пересоздания контейнера.
RUN bash /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh \
    && test -r /usr/share/GeographicLib/geoids/egm96-5.pgm

WORKDIR /workspace/catkin_workspace

RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc

CMD ["bash"]
