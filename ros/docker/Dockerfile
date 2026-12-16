# Build from the repo root so both python/ and ros/ are in the context:
#   docker build -f ros/docker/Dockerfile -t godot-bridge-ros .
# (ros/docker/compose.yaml does this for you.)
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base

# numpy from apt, not pip, so it matches what the distro's ROS Python packages were built
# against. Cyclone DDS is installed as an alternative RMW (set RMW_IMPLEMENTATION).
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-numpy \
        python3-pip \
        python3-pytest \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# The client is installed from the repo's python/ dir, the single source of truth.
# --no-deps keeps pip from pulling a second numpy.
# DEB_PYTHON_INSTALL_LAYOUT: Ubuntu 22.04's patched pip/setuptools otherwise build a
#   pyproject-only package as "UNKNOWN-0.0.0" with no modules in it, and report success.
# PIP_BREAK_SYSTEM_PACKAGES: Ubuntu 24.04's pip refuses system installs without it;
#   older pip ignores it.
COPY python /opt/godot-sensor-bridge/python
RUN DEB_PYTHON_INSTALL_LAYOUT=deb_system PIP_BREAK_SYSTEM_PACKAGES=1 \
        pip3 install --no-deps --no-cache-dir /opt/godot-sensor-bridge/python \
    && python3 -c "import godot_bridge_client"

# Plain log lines in `docker logs` (launch runs the node with a tty, which turns on colour).
ENV RCUTILS_COLORIZED_OUTPUT=0

WORKDIR /ws
COPY ros/godot_bridge_ros src/godot_bridge_ros
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && colcon build --event-handlers console_direct-

# Source the overlay in the entrypoint (docker run / compose run / exec via the
# entrypoint) and in interactive shells (docker exec -it ... bash).
RUN sed -i 's|^exec "\$@"|source /ws/install/setup.bash\nexec "$@"|' /ros_entrypoint.sh \
    && echo 'source /ws/install/setup.bash' >> /root/.bashrc

CMD ["ros2", "launch", "godot_bridge_ros", "bridge.launch.py", "host:=host.docker.internal"]
