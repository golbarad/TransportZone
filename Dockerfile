FROM ros:noetic-ros-base-focal AS rosdeps

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get -o Acquire::Retries=4 update && apt-get -o Acquire::Retries=4 install -y \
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

# Виртуальный дисплей нужен и при запуске из контейнера с томами.
RUN apt-get -o Acquire::Retries=4 update && \
    apt-get -o Acquire::Retries=4 install -y --no-install-recommends \
        xvfb xauth libgl1-mesa-dri mesa-utils && \
    rm -rf /var/lib/apt/lists/*

# Проверяем программный OpenGL и создание QR до публикации образа.
RUN LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a glxinfo -B && \
    /usr/bin/python3 -c "import qrcode; qrcode.make('CNT-0001').convert('L')"

WORKDIR /workspace/catkin_workspace

RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc

CMD ["bash"]

# Автономная сборка для compose.sim.yaml, без  Clover и PX4.
FROM rosdeps AS simulator
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]

RUN apt-get -o Acquire::Retries=4 update && \
    apt-get -o Acquire::Retries=4 install -y --no-install-recommends \
        ca-certificates pkg-config ninja-build zip unzip xxd genromfs \
        libtinyxml-dev libxml2-utils qtbase5-dev \
        python3-dev python3-empy python3-setuptools python3-jinja2 python3-toml python3-packaging \
        python3-future python3-serial python3-requests python3-six python3-pygments \
        ros-noetic-genmsg ros-noetic-geographic-msgs ros-noetic-message-generation \
        tini && \
    rm -rf /var/lib/apt/lists/*

# Версии исходников из рабочего контейнера. Не копируем ссылки из checkout Windows.
WORKDIR /workspace/clover_workspace
RUN git clone --branch v1.12.3 --depth 1 https://github.com/PX4/PX4-Autopilot.git /opt/PX4-Autopilot && \
    cd /opt/PX4-Autopilot && \
    test "$(git rev-parse HEAD)" = 2e8918da66af37922ededee1cc2d2efffec4cfb2 && \
    git submodule update --init --recursive --jobs 2 --depth 1

RUN checkout() { \
        git init -q "src/$1"; \
        git -C "src/$1" fetch --depth 1 "https://github.com/$2.git" "$3"; \
        git -C "src/$1" checkout -q --detach FETCH_HEAD; \
    }; \
    checkout clover CopterExpress/clover dd9de11593f9ad23969cdd1315ee88b3520ec0b5; \
    checkout ros_led CopterExpress/ros_led 4417455bdeaba00bef64a876220fda56fff66630; \
    checkout mav_comm ethz-asl/mav_comm 56122218eb1ec34deaa641598ebacf24e26c349b

RUN ln -s /opt/PX4-Autopilot src/PX4-Autopilot && \
    ln -s /opt/PX4-Autopilot/Tools/sitl_gazebo src/sitl_gazebo && \
    ln -s /opt/PX4-Autopilot/mavlink src/mavlink && \
    ln -s "$PWD/src/clover/clover_simulation/airframes/4500_clover" \
        /opt/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/

COPY clover_workspace/src/polygon_clover/ src/polygon_clover/
ARG BUILD_JOBS=2
RUN source /opt/ros/noetic/setup.bash && \
    catkin_make -j"$BUILD_JOBS" -DCMAKE_BUILD_TYPE=RelWithDebInfo && \
    test -x devel/lib/px4/px4 && test -s devel/lib/libgazebo_mavlink_interface.so && \
    source devel/setup.bash && rospack find px4 && \
    xacro src/polygon_clover/urdf/clover4.xacro >/dev/null

# Изменения polygon не требуют повторной компиляции PX4.
WORKDIR /workspace/catkin_workspace
COPY catkin_workspace/src/polygon/ src/polygon/
RUN sed -i 's/\r$//' src/polygon/scripts/*.py && \
    source /workspace/clover_workspace/devel/setup.bash && \
    catkin_make -j"$BUILD_JOBS" && source devel/setup.bash && \
    roslaunch --nodes polygon transport_zone.launch

COPY docker/start-sim.sh /usr/local/bin/start-sim
RUN sed -i 's/\r$//' /usr/local/bin/start-sim && bash -n /usr/local/bin/start-sim
ENV LIBGL_ALWAYS_SOFTWARE=1
ENTRYPOINT ["/usr/bin/tini", "-g", "--", "bash", "/usr/local/bin/start-sim"]
CMD ["python3", "src/polygon/scripts/start_simulation.py", "--task", "1", "--seed"]

# docker-compose.yml по умолчанию оставляет существующие тома и команду запуска.
FROM rosdeps AS with-volumes
