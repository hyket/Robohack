ARG CAMERA_BASE=registry.cookcloud.ru/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0
FROM ${CAMERA_BASE}

WORKDIR /opt/robohack-cameras
COPY . src/go1_cameras
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash" && \
    colcon build --merge-install --packages-select go1_cameras

CMD ["bash", "-c", "source /opt/robohack-cameras/install/setup.bash && exec /opt/robohack-cameras/install/lib/go1_cameras/side_camera --ros-args -p side:=\"${GO1_CAMERA_SIDE:?Set GO1_CAMERA_SIDE to left or right}\" -p device:=\"${GO1_CAMERA_DEVICE:-0}\""]
