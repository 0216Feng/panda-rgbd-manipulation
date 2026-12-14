FROM ubuntu:24.04

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV ROS_DISTRO=jazzy LANG=C.UTF-8 LC_ALL=C.UTF-8 CMAKE_BUILD_PARALLEL_LEVEL=2
# Use one signed Jazzy snapshot. Current Gazebo packages can have a different
# private sensor ABI. Limit trust to the snapshot's verified signing key.
RUN set -eu; \
    apt-get -o Acquire::Retries=3 update; \
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ca-certificates curl gnupg; \
    fpr=4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA; \
    curl --retry 4 --proto '=https' -fsSL "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x${fpr}" -o /tmp/snapshot.asc; \
    gpg --batch --show-keys --with-colons /tmp/snapshot.asc > /tmp/snapshot.keys; \
    test "$(grep -c '^pub:' /tmp/snapshot.keys)" = 1; \
    test "$(awk -F: '$1=="fpr"{print $10;exit}' /tmp/snapshot.keys)" = "$fpr"; \
    gpg --batch --dearmor --output /usr/share/keyrings/jazzy-snapshot.gpg /tmp/snapshot.asc; \
    echo 'deb [arch=amd64 signed-by=/usr/share/keyrings/jazzy-snapshot.gpg] http://snapshots.ros.org/jazzy/2026-04-13/ubuntu noble main' > /etc/apt/sources.list.d/ros-jazzy.list; \
    apt-get -o Acquire::Retries=4 update; \
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        build-essential cmake git gdb python3-opencv python3-numpy python3-scipy python3-yaml \
        python3-pytest python3-rosdep python3-colcon-common-extensions python3-vcstool \
        ros-jazzy-ros-base ros-jazzy-moveit ros-jazzy-moveit-core=2.12.4-1noble.20260412.053952 \
        ros-jazzy-gz-sim-vendor=0.0.10-1noble.20260318.175144 ros-jazzy-gz-ros2-control \
        ros-jazzy-ros-gz ros-jazzy-cv-bridge ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
        ros-jazzy-moveit-task-constructor-core ros-jazzy-moveit-task-constructor-capabilities \
        ros-jazzy-moveit-task-constructor-demo ros-jazzy-ros2-control-test-assets \
        ros-jazzy-moveit-resources-panda-moveit-config ros-jazzy-moveit-resources-panda-description

WORKDIR /workspace

COPY . /workspace

RUN source /opt/ros/jazzy/setup.bash && \
    if [ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]; then rosdep init; fi && \
    rosdep update --rosdistro jazzy && \
    rosdep install --from-paths /workspace/src --ignore-src --rosdistro jazzy -y \
      --skip-keys "ament_python moveit_servo"

CMD ["bash"]
