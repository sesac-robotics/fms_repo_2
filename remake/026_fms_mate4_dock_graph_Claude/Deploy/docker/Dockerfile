# FarmMate 실행용 이미지 (ROS 2 Jazzy). docker build -t fms-jazzy Deploy/docker
#   ROS 2 Jazzy desktop-full (Gazebo Harmonic 포함) + ros_gz + Nav2 + 한글 폰트 + venv
# 빌드: docker build -t fms-jazzy Deploy/docker
FROM osrf/ros:jazzy-desktop-full

ARG USERNAME=farmmate
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
        ros-jazzy-teleop-twist-keyboard ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
        ros-jazzy-nav2-loopback-sim \
        python3-pip python3-venv fonts-noto-cjk procps \
    && rm -rf /var/lib/apt/lists/*

# 호스트와 같은 UID 로 실행 → 워크스페이스에 생기는 파일이 root 소유가 되지 않게
RUN if id ubuntu >/dev/null 2>&1; then userdel -r ubuntu 2>/dev/null || userdel ubuntu; fi; \
    getent group ${USER_GID} >/dev/null || groupadd -g ${USER_GID} ${USERNAME}; \
    useradd -m -u ${USER_UID} -g ${USER_GID} -s /bin/bash ${USERNAME} \
    && echo "source /opt/ros/jazzy/setup.bash" >> /home/${USERNAME}/.bashrc

USER ${USERNAME}
CMD ["bash"]
