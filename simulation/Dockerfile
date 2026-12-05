# Pluto swarm image for Airlink hardware testing.
# AIRLINK_README.md, next to this file, is the guide for the arena.
#
# Build from the workspace root, the folder that contains src/:
#   docker build -t pluto-swarm .
#
# Run on the machine that reaches the drones and has the overhead Lenovo FHD WC:
#   docker run --rm -it --name swarm --network host \
#       --device /dev/video0 --group-add video \
#       -v "$HOME/drona_logs:/root/drona_logs" pluto-swarm \
#       ros2 launch drona_swarm hardware.launch.py \
#           ips:=<d1>,<d2>,<d3>,<d4> camera:=/dev/video0 camera_height:=<lens height in m>
# Nothing takes off at start-up. Dashboard: http://<host>:8080
#
# Checks before the launch (camera formats, drone addresses, camera coverage):
#   docker run --rm -it --network host --device /dev/video0 --group-add video pluto-swarm \
#       bash /ws/scripts/airlink_preflight.sh /dev/video0 <lens height> <d1> <d2> <d3> <d4>
#
# An edited configuration without rebuilding:
#   ... -v "$PWD/hardware.yaml:/config/hardware.yaml:ro" pluto-swarm \
#       ros2 launch drona_swarm hardware.launch.py config:=/config/hardware.yaml
#
# Simulation (Gazebo) is left out unless built with --build-arg WITH_SIM=true.

FROM ros:jazzy-ros-base

ARG WITH_SIM=false
# Drona's ROS 2 package, pinned to the commit the bridge was checked against.
ARG PLUTO_ROS2_REF=c38565b

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    DRONA_NUM_DRONES=4

# 1. System and ROS dependencies (from src/drona_swarm/package.xml).
#    python3-opencv is Ubuntu's build (4.6, with V4L2 and the ArUco module):
#    the camera is read with it directly. Do not add opencv-python from pip.
RUN apt-get update && apt-get install -y --no-install-recommends \
        git python3-pip python3-numpy python3-scipy python3-yaml \
        python3-opencv v4l-utils iputils-ping \
        ros-${ROS_DISTRO}-cv-bridge \
        ros-${ROS_DISTRO}-tf2-ros \
        ros-${ROS_DISTRO}-message-filters \
        ros-${ROS_DISTRO}-nav-msgs \
        ros-${ROS_DISTRO}-sensor-msgs \
        ros-${ROS_DISTRO}-geometry-msgs \
        ros-${ROS_DISTRO}-std-srvs \
        ros-${ROS_DISTRO}-visualization-msgs \
        ros-${ROS_DISTRO}-rosidl-default-generators \
        ros-${ROS_DISTRO}-rosidl-default-runtime \
    && if [ "$WITH_SIM" = "true" ]; then \
           apt-get install -y --no-install-recommends ros-${ROS_DISTRO}-ros-gz; \
       fi \
    && rm -rf /var/lib/apt/lists/*

# 2. Drona's PlutoControl library (one of the three interfaces the problem
#    statement names). Ubuntu 24.04 needs the flag to install with pip.
RUN pip3 install --no-cache-dir --break-system-packages plutocontrol==2.0.0

# 3. The workspace: src/ (drona_swarm, drona_interfaces), scripts/, docs/.
#    .dockerignore keeps build/, install/, log/ and archives out.
WORKDIR /ws
COPY . .

# 4. Drona's pluto_ros2_package (custom_msgs, plutodrone), unmodified.
#    Used as it is when src/ already carries it; cloned when it is absent or
#    only an empty folder came along (an empty folder is what a nested git
#    repository becomes after a push).
RUN if [ -z "$(find src -path '*/custom_msgs/package.xml' -not -path '*/install/*' -not -path '*/build/*')" ]; then \
        rm -rf src/pluto_ros2_package \
        && git clone https://github.com/DronaAviation/pluto_ros2_package.git src/pluto_ros2_package \
        && git -C src/pluto_ros2_package checkout "$PLUTO_ROS2_REF" \
        && rm -rf src/pluto_ros2_package/.git; \
    fi \
    && test -n "$(find src -path '*/plutodrone/setup.py' -not -path '*/install/*' -not -path '*/build/*')"

# 5. Build everything.
#    Only drona_swarm and what it needs: drona_interfaces, custom_msgs, plutodrone.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --packages-up-to drona_swarm --cmake-args -DBUILD_TESTING=OFF \
    && rm -rf build log \
    && . install/setup.sh \
    && for program in pluto_bridge pluto_link positioning_adapter flight_logger camera_coverage mission controller safety; do \
           test -x "install/drona_swarm/lib/drona_swarm/$program" \
           || { echo "BUILD CHECK FAILED: $program is not installed. src/drona_swarm/setup.py is an old version."; exit 1; }; \
       done \
    && python3 -c "import custom_msgs.msg, custom_msgs.srv, plutodrone.PlutoNode, drona_interfaces.msg"

# 6. Every command in the container sees ROS and the workspace.
RUN printf '#!/bin/bash\nset -e\nsource /opt/ros/%s/setup.bash\nsource /ws/install/setup.bash\nexec "$@"\n' \
        "${ROS_DISTRO}" > /entrypoint.sh \
    && chmod +x /entrypoint.sh

EXPOSE 8080
VOLUME ["/root/drona_logs"]
ENTRYPOINT ["/entrypoint.sh"]
# Starts every node with the drones disarmed. Flight begins only when a
# mission is started from the dashboard or with a service call.
CMD ["ros2", "launch", "drona_swarm", "hardware.launch.py"]
