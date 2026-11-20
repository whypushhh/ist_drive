FROM ros:humble-ros-base-jammy

ARG IST_UID=1000
ARG IST_GID=1000

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake python3-colcon-common-extensions \
        ros-humble-rmw-cyclonedds-cpp ros-humble-ros2launch ros-humble-ros2topic \
        ros-humble-geometry-msgs ros-humble-std-msgs \
    && rm -rf /var/lib/apt/lists/*

RUN (getent group "${IST_GID}" >/dev/null || groupadd --gid "${IST_GID}" ist) \
    && useradd --uid "${IST_UID}" --gid "${IST_GID}" --groups dialout \
        --create-home --shell /bin/bash ist \
    && echo 'source /home/ist/ist_drive/ros2_setting.sh' >> /home/ist/.bashrc

ENV HOME=/home/ist
ENV IST_WORKSPACE=/home/ist/ist_drive
COPY entrypoint.sh /usr/local/bin/ist-entrypoint
USER ist
WORKDIR /home/ist/ist_drive
ENTRYPOINT ["/usr/local/bin/ist-entrypoint"]
CMD ["joy-test"]
