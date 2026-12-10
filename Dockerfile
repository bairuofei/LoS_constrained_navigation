# Realm (ICRA 2025): LoS-constrained multi-robot navigation -- headless replication image.
#
# Contains two catkin workspaces (ROS 1 Noetic, Gazebo 11):
#   /realm_ws : bairuofei/realm_navigation_stack (Gazebo worlds, CMU development env,
#               FAR planner, multi_slam_karto) pinned to commit 3d8d4d5 (+ submodules)
#   /los_ws   : this repository's catkin_ws_connectivity (scan_filter,
#               pub_flipped_convexhull, multi_navigation.py controller)
#
# Build:
#   docker build --progress=plain -t osrr/bairuofei__los_constrained_navigation:demo .
#
# Run the headless demo (gzserver only, no RViz/GUI): 4 robots navigate through the
# cluttered `clutter` world under line-of-sight constraints; the run prints a per-second
# monitor of lambda2 / LoS connectivity and ends with `[demo] RESULT: PASS|FAIL`:
#   docker run --rm --name osrr_realm -e ROS_DOMAIN_ID=223 \
#       osrr/bairuofei__los_constrained_navigation:demo
#
# Options (env vars): DEMO_TIMEOUT (s, default 420), WORLD (default clutter),
#   TASK (task yaml under docker/tasks, default env_clutter_demo), ENABLE_MST (true|false),
#   ROS_MASTER_PORT (default 11300+ROS_DOMAIN_ID), GAZEBO_PORT (default 11345+ROS_DOMAIN_ID).
#   Results (pickle + summary json) are written to /results; mount it to keep them:
#   docker run --rm -v $PWD/results:/results ...

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
ARG REALM_STACK_COMMIT=3d8d4d5
ARG JOBS=3

RUN apt-get update && apt-get install -y --no-install-recommends \
        git python3-catkin-tools python3-pip python3-numpy python3-scipy python3-yaml \
        python3-networkx python3-matplotlib \
        ros-noetic-open-karto ros-noetic-sparse-bundle-adjustment \
        ros-noetic-p2os-msgs ros-noetic-p2os-driver ros-noetic-p2os-urdf \
        libusb-dev libspnav-dev libbluetooth-dev libcwiid-dev \
    && rm -rf /var/lib/apt/lists/*

# ---- navigation stack (simulator + FAR planner + mapping) ----
RUN git clone https://github.com/bairuofei/realm_navigation_stack.git /realm_ws \
    && cd /realm_ws && git checkout ${REALM_STACK_COMMIT} \
    && git submodule update --init --recursive \
    && touch src/development_environment/joystick_drivers/CATKIN_IGNORE

RUN apt-get update && . /opt/ros/noetic/setup.sh \
    && rosdep update --rosdistro noetic \
    && rosdep install --from-paths /realm_ws/src --ignore-src -r -y \
    ; rm -rf /var/lib/apt/lists/*

RUN . /opt/ros/noetic/setup.sh && cd /realm_ws \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build -j${JOBS} -p1 --no-status

# ---- this repository: LoS connectivity controller ----
COPY catkin_ws_connectivity/src /los_ws/src
RUN . /realm_ws/devel/setup.sh && cd /los_ws \
    && catkin config --extend /realm_ws/devel --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build -j${JOBS} --no-status

COPY docker /los_ws/docker
# task specification files are git-ignored upstream (param/tasks/); ship our own
RUN mkdir -p /los_ws/src/connectivity_exploration/param/tasks \
    && cp /los_ws/docker/tasks/*.yaml /los_ws/src/connectivity_exploration/param/tasks/ \
    && chmod +x /los_ws/docker/*.sh /los_ws/docker/*.py

CMD ["/los_ws/docker/run_demo.sh"]
