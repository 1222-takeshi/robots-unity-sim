# robots-unity-sim: ROS 2 Jazzy + MoveIt 2
# SO-101 の MoveIt 適用検証用に、プロジェクト標準の ros-jazzy:f1 へ MoveIt 2 を追加した派生イメージ。
# 標準イメージ（docker/ros-jazzy）は他トラックと共用なので変更せず、こちらを分けて使う。
# ビルド: docker build -t robots-unity-sim/ros-jazzy-moveit:f1 docker/ros-jazzy-moveit
FROM robots-unity-sim/ros-jazzy:f1
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
# hadolint ignore=DL3008
RUN apt-get update  && apt-get install -y --no-install-recommends       ros-jazzy-moveit  && rm -rf /var/lib/apt/lists/*
