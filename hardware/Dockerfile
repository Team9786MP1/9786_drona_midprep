ARG BASE_IMAGE=ros:humble-ros-base-jammy
FROM ${BASE_IMAGE}
USER root
ARG PREINSTALLED=0
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive PYTHONUNBUFFERED=1 MPLBACKEND=Agg ROS_DISTRO=humble MPLCONFIGDIR=/tmp/matplotlib
RUN if [ "$PREINSTALLED" != "1" ]; then apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-opencv python3-numpy python3-scipy \
    python3-yaml python3-matplotlib python3-pytest \
    ros-humble-ament-cmake ros-humble-rosidl-default-generators \
    ros-humble-rclpy ros-humble-rosidl-runtime-py ros-humble-geometry-msgs \
    ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-std-srvs \
    ros-humble-visualization-msgs ros-humble-cv-bridge ros-humble-tf2-ros \
    ros-humble-message-filters ros-humble-rosbag2 ros-humble-ros2launch \
    && rm -rf /var/lib/apt/lists/*; fi
WORKDIR /opt/airlink
COPY . .
# Belt and braces for Windows checkouts: strip CR from shell scripts before running them.
RUN sed -i 's/\r$//' scripts/*.sh
RUN python3 -c 'import cv2; assert hasattr(cv2,"aruco")' && \
    source /opt/ros/humble/setup.bash && \
    colcon build --base-paths src --merge-install --event-handlers console_direct+ && \
    source install/setup.bash && python3 -m pytest -q tests && \
    bash scripts/ros_smoke.sh
RUN dpkg-query -W > BUILD_DEPENDENCIES.txt && chmod +x scripts/*.sh
EXPOSE 8080
STOPSIGNAL SIGINT
ENTRYPOINT ["/opt/airlink/scripts/entrypoint.sh"]
