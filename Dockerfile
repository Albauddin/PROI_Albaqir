
FROM osrf/ros:humble-desktop-jammy

SHELL ["/bin/bash", "-c"]

ARG DEBIAN_FRONTEND=noninteractive
ARG HOST_UID=1000
ARG HOST_GID=1000

# Development and ROS workspace tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    nano \
    python3-pip \
    python3-pyqt5 \
    python3-colcon-common-extensions \
    python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

# Gazebo Classic, TurtleBot3 and Navigation2
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-turtlebot3-description \
    ros-humble-turtlebot3-gazebo \
    ros-humble-turtlebot3-navigation2 \
    ros-humble-turtlebot3-teleop \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    && rm -rf /var/lib/apt/lists/*

# Additional ROS dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-cv-bridge \
    ros-humble-message-filters \
    ros-humble-tf2-geometry-msgs \
    ros-humble-gazebo-msgs \
    ros-humble-visualization-msgs \
    ros-humble-ament-lint-auto \
    ros-humble-ament-lint-common \
    && rm -rf /var/lib/apt/lists/*

# Numerical computation and experiment analysis
RUN apt-get update && apt-get install -y --no-install-recommends \
    libeigen3-dev \
    libopencv-dev \
    python3-numpy \
    python3-pandas \
    python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

# Graphics and diagnostic tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    mesa-utils \
    libgl1-mesa-dri \
    libgl1 \
    x11-apps \
    xterm \
    xauth \
    && rm -rf /var/lib/apt/lists/*

# Create a non-root development user
RUN if ! getent group "${HOST_GID}" > /dev/null; then \
        groupadd --gid "${HOST_GID}" proi; \
    fi \
    && useradd --uid "${HOST_UID}" \
               --gid "${HOST_GID}" \
               --create-home \
               --shell /bin/bash proi \
    && mkdir -p /workspace/data \
    && chown proi:"${HOST_GID}" /workspace/data

USER proi

ENV HOME=/home/proi

# Automatically source ROS in interactive terminals
RUN echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc \
    && echo 'if [ -f /workspace/data/install/setup.bash ]; then source /workspace/data/install/setup.bash; fi' >> ~/.bashrc

WORKDIR /workspace/data

CMD ["bash"]
