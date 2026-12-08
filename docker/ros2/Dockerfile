# Base image: ROS 2 Humble on Ubuntu 22.04
# Use linux/arm64 for Apple Silicon Macs, linux/amd64 for Intel Macs and Windows
FROM ros:humble

# Install Python pip, the ROS 2 Python client, and the packages used by the
# computer-side stack (odometry, EKF, TF, and the URDF publisher).
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-numpy \
    python3-pil \
    python3-yaml \
    libnss-mdns \
    avahi-utils \
    dbus \
    avahi-daemon \
    python3-colcon-common-extensions \
    ros-humble-rclpy \
    ros-humble-robot-localization \
    ros-humble-tf2-ros \
    ros-humble-robot-state-publisher \
    ros-humble-rviz2 \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-image-proc \
    ros-humble-stereo-image-proc \
    ros-humble-camera-info-manager \
    && rm -rf /var/lib/apt/lists/*

# Enable mDNS (.local) resolution inside the container. With network_mode: host
# the multicast queries reach the LAN, and libnss-mdns resolves *.local names
# such as the ESP32-CAM hostnames without an avahi daemon.
RUN sed -i 's/^hosts:.*/hosts: files mdns4_minimal [NOTFOUND=return] dns/' /etc/nsswitch.conf \
    && grep '^hosts:' /etc/nsswitch.conf

# Pre-install Python dependencies (used in the ROSA guide)
RUN pip3 install --no-cache-dir \
    ollama \
    jpl-rosa \
    'langchain-ollama<1.0' \
    'langchain-core>=0.3.52,<1.0' \
    'mcp>=1.9.2,<2.0' \
    'langchain-mcp-adapters==0.1.10' \
    'chromadb==0.6.3' \
    'posthog>=2.4,<4.0' \
    requests

# The open_vocab pipeline sends rectified JPEGs to a host-side detector service
# (scripts/start_host_vision_services.sh) running YOLO-World, YOLOE-26, or
# Grounding DINO. torch, ultralytics, transformers, and the weights stay on the
# computer, so this image only needs Pillow to convert ROS Image messages to JPEG
# (installed as python3-pil above).

# The entrypoint starts D-Bus/Avahi as root, then drops to the host user for
# the requested command so colcon, captures, and test output written to the
# mounted /workspace are owned by the caller instead of root.
RUN apt-get update && apt-get install -y --no-install-recommends gosu \
    && rm -rf /var/lib/apt/lists/*
ARG CONTAINER_UID=1000
ARG CONTAINER_GID=1000
RUN if ! getent group "${CONTAINER_GID}" >/dev/null; then \
        groupadd -g "${CONTAINER_GID}" dockeruser; \
    fi \
    && if ! getent passwd "${CONTAINER_UID}" >/dev/null; then \
        useradd -u "${CONTAINER_UID}" -g "${CONTAINER_GID}" -m -s /bin/bash dockeruser; \
    fi \
    && mkdir -p /home/dockeruser \
    && chown "${CONTAINER_UID}:${CONTAINER_GID}" /home/dockeruser

# Source ROS 2 automatically in every shell
RUN echo "source /opt/ros/humble/setup.bash" >> /etc/bash.bashrc
ENV PYTHONPATH="/opt/ros/humble/lib/python3.10/dist-packages:/opt/ros/humble/local/lib/python3.10/dist-packages:${PYTHONPATH}"
ENV LD_LIBRARY_PATH="/opt/ros/humble/lib:${LD_LIBRARY_PATH}"
ENV AMENT_PREFIX_PATH="/opt/ros/humble"

WORKDIR /workspace

# Start D-Bus and an Avahi daemon so .local (mDNS) names such as the
# ESP32-CAM hostnames resolve inside the container (host networking).
COPY entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
