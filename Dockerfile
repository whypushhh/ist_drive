FROM ros:humble-ros-base-jammy

ARG IST_UID=1000
ARG IST_GID=1000
ENV HOME=/home/ist
ENV IST_WORKSPACE=/home/ist/ist_drive

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends sudo tzdata \
    && rm -rf /var/lib/apt/lists/* \
    && (getent group "${IST_GID}" >/dev/null || groupadd --gid "${IST_GID}" ist) \
    && groupadd --force plugdev \
    && useradd --uid "${IST_UID}" --gid "${IST_GID}" --home-dir "$HOME" \
        --create-home --shell /bin/bash --groups sudo,plugdev,dialout ist \
    && echo 'ist ALL=(ALL) NOPASSWD: ALL' > /etc/sudoers.d/ist \
    && chmod 0440 /etc/sudoers.d/ist && visudo -cf /etc/sudoers.d/ist

USER ist
WORKDIR /home/ist

RUN sudo apt-get update \
    && sudo DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        neovim git wget curl tar unzip tree xz-utils udev tmux htop ripgrep universal-ctags \
        build-essential linux-libc-dev cmake g++ gdb autoconf libtool pkg-config libspdlog-dev \
        iputils-ping net-tools iproute2 usbutils can-utils vmtouch dfu-util libserial-dev \
        lsb-release gnupg2 software-properties-common \
        python3-pip python3-venv python3-serial python3-can python3-gpiozero python3-lgpio \
        python3-colcon-common-extensions ros-humble-rmw-cyclonedds-cpp \
        ros-humble-ros2launch ros-humble-ros2topic ros-humble-geometry-msgs ros-humble-std-msgs \
        ros-humble-ros2bag 'ros-humble-rosbag2*' \
    && sudo apt-get install -y --only-upgrade ros-humble-rcl-logging-spdlog \
    && sudo rm -rf /var/lib/apt/lists/*

RUN python3 -m pip install --user --no-cache-dir ros2-numpy smbus2 \
    && mkdir -p "$IST_WORKSPACE" \
    && echo 'source "$IST_WORKSPACE/ros2_setting.sh"' >> "$HOME/.bashrc"

WORKDIR ${IST_WORKSPACE}
ADD --chown=${IST_UID}:${IST_GID} ros2_setting.sh ${IST_WORKSPACE}/ros2_setting.sh
CMD ["bash"]
