FROM ros:humble-ros-base-jammy@sha256:2a7ca548c7f0f87bc6393ee161dea3283e1c6fa280916f8944b1afadde2d26ec

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ARG DEBIAN_FRONTEND=noninteractive
ARG LOCAL_UID=1000
ARG LOCAL_GID=1000
ARG UNITREE_ROS2_REV=668d1ec5a05d1c38d3306bdca7d59f2ba3581a88
ARG CYCLONEDDS_REV=5041f3560c088c99e5088b2b8520b69169621196
ARG UNITREE_SDK2_PYTHON_REV=65691c8a8bc53b98d3976dba4dbf9d5d20b2e7f5
ARG LIVOX_SDK2_REV=c0796f04c143143899c87a773d9f6b7136453c0b
ARG LIVOX_ROS_DRIVER2_REV=21445540f0d100dc86a7e6df312dd70bbdb4afdf
ARG FAST_LIO_ROS2_REV=cc3c9e8b1469b33b8072764d6db2348ed6dc597f

ENV ROS_DISTRO=humble

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    cmake \
    git \
    iproute2 \
    iputils-ping \
    libeigen3-dev \
    libpcl-dev \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-pip \
    python3-rosdep \
    python3-scipy \
    python3-yaml \
    ros-humble-nav2-bringup \
    ros-humble-nav2-collision-monitor \
    ros-humble-nav2-mppi-controller \
    ros-humble-navigation2 \
    ros-humble-pcl-conversions \
    ros-humble-pcl-ros \
    ros-humble-pointcloud-to-laserscan \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-robot-state-publisher \
    ros-humble-rosbag2 \
    ros-humble-rosidl-generator-dds-idl \
    ros-humble-rviz2 \
    ros-humble-slam-toolbox \
    ros-humble-spatio-temporal-voxel-layer \
    ros-humble-teleop-twist-keyboard \
    ros-humble-tf2-tools \
    ros-humble-xacro \
    && rm -rf /var/lib/apt/lists/*

# 1. Build Unitree ROS 2 messages against pinned CycloneDDS 0.10.x.
RUN git clone https://github.com/unitreerobotics/unitree_ros2.git /opt/unitree_ros2 \
    && git -C /opt/unitree_ros2 checkout "${UNITREE_ROS2_REV}" \
    && git clone https://github.com/eclipse-cyclonedds/cyclonedds.git \
        /opt/unitree_ros2/cyclonedds_ws/src/cyclonedds \
    && git -C /opt/unitree_ros2/cyclonedds_ws/src/cyclonedds checkout "${CYCLONEDDS_REV}" \
    && source /opt/ros/humble/setup.bash \
    && export LD_LIBRARY_PATH=/opt/ros/humble/lib:${LD_LIBRARY_PATH:-} \
    && cd /opt/unitree_ros2/cyclonedds_ws \
    && colcon build --merge-install --packages-select cyclonedds \
    && source install/setup.bash \
    && colcon build --merge-install --packages-select unitree_go unitree_hg unitree_api \
    && rm -rf build log .git src/cyclonedds/.git

# 2. Build pinned Livox-SDK2, livox_ros_driver2, and FAST-LIO2 (ROS2 branch).
RUN git clone https://github.com/Livox-SDK/Livox-SDK2.git /tmp/Livox-SDK2 \
    && git -C /tmp/Livox-SDK2 checkout "${LIVOX_SDK2_REV}" \
    && cmake -S /tmp/Livox-SDK2 -B /tmp/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/Livox-SDK2/build -j"$(nproc)" \
    && cmake --install /tmp/Livox-SDK2/build \
    && rm -rf /tmp/Livox-SDK2 \
    && mkdir -p /opt/fast_lio_ws/src \
    && git clone https://github.com/Livox-SDK/livox_ros_driver2.git /opt/fast_lio_ws/src/livox_ros_driver2 \
    && git -C /opt/fast_lio_ws/src/livox_ros_driver2 checkout "${LIVOX_ROS_DRIVER2_REV}" \
    && cp /opt/fast_lio_ws/src/livox_ros_driver2/package_ROS2.xml /opt/fast_lio_ws/src/livox_ros_driver2/package.xml \
    && git clone --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git /opt/fast_lio_ws/src/FAST_LIO \
    && git -C /opt/fast_lio_ws/src/FAST_LIO checkout "${FAST_LIO_ROS2_REV}" \
    && source /opt/ros/humble/setup.bash \
    && cd /opt/fast_lio_ws \
    && colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble \
    && rm -rf build log src/livox_ros_driver2/.git src/FAST_LIO/.git

# 3. Install pinned official Unitree Python SDK for G1 LocoClient & FSM tools.
RUN python3 -m pip install --no-cache-dir cyclonedds==0.10.2 \
    && git clone https://github.com/unitreerobotics/unitree_sdk2_python.git \
        /opt/unitree_sdk2_python \
    && git -C /opt/unitree_sdk2_python checkout "${UNITREE_SDK2_PYTHON_REV}" \
    && python3 -m pip install --no-cache-dir --no-deps /opt/unitree_sdk2_python \
    && rm -rf /opt/unitree_sdk2_python/.git

RUN groupadd --gid "${LOCAL_GID}" developer \
    && useradd --uid "${LOCAL_UID}" --gid "${LOCAL_GID}" --create-home --shell /bin/bash developer

COPY --chmod=755 docker/entrypoint.sh /usr/local/bin/g1-nav-entrypoint

USER developer
WORKDIR /workspace

ENTRYPOINT ["/usr/local/bin/g1-nav-entrypoint"]
CMD ["bash"]
