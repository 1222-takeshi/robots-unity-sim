# syntax=docker/dockerfile:1
# robots-unity-sim: ROS 2 Humble + ROS-TCP-Endpoint + foxglove_bridge ほか（linux/arm64, Apple Silicon 前提）
# ビルド: cd docker && docker compose build ros-humble   （コンテキストは docker/。common/ を COPY するため）
#
# ベースイメージ: 2026-10-17 JST に Docker Hub の registry API で manifest list を確認し、index digest で固定。
#   ros:humble-ros-base@sha256:566b87e6dfc48392189a9c32e594e84060fa9948de93b04e536f39475a1f6963  （linux/arm64/v8 を含む）
#   更新したいときは --build-arg BASE_IMAGE=ros:humble-ros-base
ARG BASE_IMAGE=ros:humble-ros-base@sha256:566b87e6dfc48392189a9c32e594e84060fa9948de93b04e536f39475a1f6963
FROM ${BASE_IMAGE}

# ROS-TCP-Endpoint（FR-F1-5）
#  既定（分岐①）: 上流のタグ ROS2v0.7.0 = コミット 54c1a64b6d5ef6ffa0a0431570bb74329b79b15b（main-ros2 の HEAD と同一）
#  分岐②: compose.fork.yaml で ENDPOINT_REPO=https://github.com/hijimasa/ROS-TCP-Endpoint.git,
#          ENDPOINT_REF=ENDPOINT_EXPECT_COMMIT=6c683a32eb0454435391aa341b7cca2f4f5ae280 に替える
#          （Connector も必ず hijimasa d85ed998cf7aaa8cf32b1a9e24097c04db9ff629 にそろえる）
ARG ENDPOINT_REPO=https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git
ARG ENDPOINT_REF=ROS2v0.7.0
ARG ENDPOINT_EXPECT_COMMIT=54c1a64b6d5ef6ffa0a0431570bb74329b79b15b

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# apt パッケージ名は packages.ros.org の binary-arm64 インデックス（osuosl ミラー）で存在を確認済み（2026-10-17）
# hadolint ignore=DL3008
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      git \
      ros-humble-foxglove-bridge \
      ros-humble-teleop-twist-keyboard \
      ros-humble-xacro \
      ros-humble-robot-state-publisher \
      ros-humble-rosbag2-storage-mcap \
      ros-humble-topic-tools \
      python3-serial \
 && rm -rf /var/lib/apt/lists/*

# タグでもコミットでも checkout できるように clone してから checkout し、期待するコミットと一致するか確かめる
RUN mkdir -p /opt/ros_tcp_ws/src \
 && git clone "${ENDPOINT_REPO}" /opt/ros_tcp_ws/src/ros_tcp_endpoint \
 && git -C /opt/ros_tcp_ws/src/ros_tcp_endpoint checkout --detach "${ENDPOINT_REF}" \
 && actual="$(git -C /opt/ros_tcp_ws/src/ros_tcp_endpoint rev-parse HEAD)" \
 && echo "ros_tcp_endpoint: ${ENDPOINT_REPO} ${ENDPOINT_REF} -> ${actual}" \
 && test "${actual}" = "${ENDPOINT_EXPECT_COMMIT}" \
 && printf '%s %s %s\n' "${ENDPOINT_REPO}" "${ENDPOINT_REF}" "${actual}" > /opt/ros_tcp_ws/ENDPOINT_VERSION

# --symlink-install は使わない（新しい setuptools では setup.py develop の --editable が通らないことを検証環境で確認したため）
WORKDIR /opt/ros_tcp_ws
RUN source /opt/ros/humble/setup.bash \
 && colcon build \
 && rm -rf build log

COPY common/entrypoint.sh /usr/local/bin/sim-entrypoint.sh
COPY common/ros-env /usr/local/bin/ros-env
COPY common/healthcheck.sh /usr/local/bin/sim-healthcheck.sh
COPY common/endpoint_exec.py /usr/local/bin/sim-endpoint-exec.py
RUN chmod +x /usr/local/bin/sim-entrypoint.sh /usr/local/bin/ros-env /usr/local/bin/sim-healthcheck.sh \
 && printf '%s\n' 'source /opt/ros/humble/setup.bash' 'source /opt/ros_tcp_ws/install/setup.bash' >> /etc/bash.bashrc

ENV ROS_IP=0.0.0.0 \
    ROS_TCP_PORT=10000 \
    FOXGLOVE_PORT=8765 \
    START_FOXGLOVE=1
EXPOSE 10000 8765
# Endpoint に TCP 接続して確かめてはいけない（2本目の接続が Unity 側の受信経路を奪うことを検証環境で確認。docs/F1_README.md 参照）。
# /proc/net/tcp で LISTEN 状態だけを見る。
HEALTHCHECK --interval=5s --timeout=3s --start-period=20s --retries=3 CMD ["/usr/local/bin/sim-healthcheck.sh"]
ENTRYPOINT ["/usr/local/bin/sim-entrypoint.sh"]
CMD []
