# syntax=docker/dockerfile:1
ARG ROS_IMAGE=ros:humble-ros-base-jammy@sha256:4dd8083b7009624fd5e4b3c163f280bc42d29250b9d60e3126b49ce345d948c4

FROM ${ROS_IMAGE} AS unitree_interfaces
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake python3-colcon-common-extensions \
        ros-humble-geometry-msgs ros-humble-rosidl-default-generators \
        ros-humble-rosidl-generator-dds-idl \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /build
COPY T2/vendor/unitree_go ./src/unitree_go
RUN source /opt/ros/humble/setup.bash \
    && CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --merge-install --executor sequential \
        --install-base /opt/unitree --packages-select unitree_go \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

FROM ${ROS_IMAGE} AS participant_base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
        libegl1 libgl1 libglfw3 python3-numpy python3-pip python3-zipp \
        ros-humble-geometry-msgs ros-humble-rmw-cyclonedds-cpp ros-humble-rosidl-default-runtime \
    && rm -rf /var/lib/apt/lists/* \
    && groupadd --gid 10001 participant \
    && useradd --uid 10001 --gid 10001 --create-home --shell /bin/sh participant

COPY T2/requirements.lock /opt/t2/requirements.lock
RUN python3 -m pip install --no-cache-dir --no-deps --only-binary=:all: \
    --require-hashes -r /opt/t2/requirements.lock
COPY --from=unitree_interfaces /opt/unitree /opt/unitree
COPY T2/model/ /opt/t2/model/

FROM participant_base AS t3_checkpoint
WORKDIR /weights
COPY T3/checkpoints/*.npz T3/training/data/v0-ppo-control-200.npz ./
ARG T3_VARIANT=last-two
RUN trained=true && lateral_bias=0 \
    && case "$T3_VARIANT" in \
        last-two) \
            checkpoint=B.R.U.T.npz; boost=0.10; \
            checksum=52bbd083ff93672d11fd2bd9ed8d2fb9d9bd77041f738181203446d2648dee19 ;; \
        ridge) \
            checkpoint=v6-ridge-1.npz; boost=0.06; \
            checksum=6787a6030e3f0feb0ddb13a7ce72b5bcead526cfce6ed559dd392cc78548b054 ;; \
        v0) \
            checkpoint=v0-ppo-control-200.npz; boost=0.24; lateral_bias=0.06; \
            checksum=2fb703d36a997c71e07416b62b965eb4e7e716869b773804701e064d9f2eb586 ;; \
        stock) \
            checkpoint=walk_these_ways.npz; boost=0.24; lateral_bias=0.06; trained=false; \
            checksum=e5daff12de8b5b0e7d105b48b8fb0bfb62f7fa3349c2b41ee964dfaee3507a2b ;; \
        *) echo "Unknown T3_VARIANT: $T3_VARIANT" >&2; exit 2 ;; \
    esac \
    && printf '%s  %s\n' "$checksum" "$checkpoint" | sha256sum --check \
    && mkdir /selected \
    && cp "$checkpoint" "/selected/$checkpoint" \
    && if [ "$checkpoint" != walk_these_ways.npz ]; then \
        ln -s "$checkpoint" /selected/walk_these_ways.npz; \
    fi \
    && printf '# T3 checkpoint\n\nPackaged weights `%s`.\n\nSHA-256 `%s`\n' \
        "$checkpoint" "$checksum" > /selected/README.md \
    && printf 'self_trained_rl=%s\nexport T3_FORWARD_BOOST_MPS="${T3_FORWARD_BOOST_MPS:-%s}"\nexport T3_LATERAL_BIAS_MPS="${T3_LATERAL_BIAS_MPS:-%s}"\n' \
        "$trained" "$boost" "$lateral_bias" > /selected/settings.sh \
    && printf '%s\n' 'export T3_HEADING_GAIN="${T3_HEADING_GAIN:-2.4}"' \
        'export T3_START_RAMP_S="${T3_START_RAMP_S:-0.65}"' >> /selected/settings.sh

FROM participant_base AS t5_dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-scipy python3-opencv \
        ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
        ros-humble-tf2-ros-py \
    && rm -rf /var/lib/apt/lists/*

FROM t5_dependencies AS t5_plugins
WORKDIR /build
COPY T5/path_progress_critic ./src/path_progress_critic
RUN source /opt/ros/humble/setup.bash \
    && CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --merge-install --executor sequential \
        --install-base /opt/t5_plugins --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

FROM t5_dependencies AS participant
COPY T2/safety_block.py T2/collision_guard.py \
    T2/t2_collision_pairs.csv /opt/t2/
COPY T2/README.md /usr/local/share/doc/t2/
COPY --from=t5_plugins /opt/t5_plugins /opt/t5_plugins
COPY T4/core.py T4/node.py /opt/t4/
COPY T5/aruco_node.py T5/cmd_vel_guard.py T5/t5.launch.py T5/nav2_params.yaml \
    T5/navigate_to_pose.xml T5/slam_params.yaml /opt/t5/
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    PYTHONPATH=/opt/t2 \
    PYTHONUNBUFFERED=1 \
    OPENBLAS_NUM_THREADS=1 \
    OMP_NUM_THREADS=1
COPY T3/policy.py T3/controller.py T3/participant.py /opt/t3/
COPY --from=t3_checkpoint /selected/ /opt/t3/checkpoints/
COPY T3/checkpoints/LICENSE-walk-these-ways.txt /opt/t3/checkpoints/
COPY --chmod=0755 entrypoint.sh /entrypoint.sh

USER participant
WORKDIR /opt/t3
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ping"]

FROM t5_plugins AS onsite_build
WORKDIR /onsite-source
COPY T4/core.py T4/node.py ./T4/
COPY T5/aruco_node.py T5/cmd_vel_guard.py T5/nav2_params.yaml \
    T5/navigate_to_pose.xml T5/slam_params.yaml ./T5/
COPY onsite/src/go1_navigation ./onsite/src/go1_navigation
RUN source /opt/ros/humble/setup.bash \
    && source /opt/t5_plugins/local_setup.bash \
    && CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --merge-install --executor sequential \
        --base-paths onsite/src --install-base /opt/go1_navigation \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

FROM participant AS onsite-sim
COPY --from=onsite_build /opt/go1_navigation /opt/go1_navigation
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /opt/t5_plugins/local_setup.bash && source /opt/go1_navigation/local_setup.bash && exec ros2 launch go1_navigation onsite.launch.py use_sim_time:=true \"$@\"", "--"]
CMD ["mode:=course"]

FROM participant AS default_participant
