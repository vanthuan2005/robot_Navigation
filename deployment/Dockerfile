# Override BASE_IMAGE with the tested Jetson Humble/RealSense base on Nano.
ARG BASE_IMAGE=ros:humble-ros-base
FROM ${BASE_IMAGE}
ARG BUILD_ROLE=laptop
ARG INSTALL_REALSENSE=true
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake python3-colcon-common-extensions python3-yaml \
    ros-humble-rmw-cyclonedds-cpp ros-humble-nav2-map-server \
    ros-humble-nav2-planner ros-humble-nav2-smac-planner \
    ros-humble-nav2-controller ros-humble-nav2-regulated-pure-pursuit-controller \
    ros-humble-nav2-velocity-smoother ros-humble-nav2-collision-monitor \
    ros-humble-nav2-bt-navigator ros-humble-nav2-lifecycle-manager \
    ros-humble-depthimage-to-laserscan \
    ros-humble-robot-state-publisher ros-humble-tf2-ros \
    nlohmann-json3-dev \
    && if [ "$INSTALL_REALSENSE" = true ]; then apt-get install -y --no-install-recommends ros-humble-realsense2-camera; fi \
    && if [ "$BUILD_ROLE" = laptop ]; then apt-get install -y --no-install-recommends ros-humble-rviz2 ros-humble-nav2-rviz-plugins qtbase5-dev; fi \
    && rm -rf /var/lib/apt/lists/*
SHELL ["/bin/bash", "-lc"]
WORKDIR /workspace/ros2_ws
# Source, maps and built workspace are mounted from the new project only.
