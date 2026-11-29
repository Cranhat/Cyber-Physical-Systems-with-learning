FROM ros:jazzy
# slam_toolbox = SLAM, nav2_map_server = map_saver used by slam_toolbox's save_map, rviz2 = visualization
RUN apt-get update && apt-get install -y --no-install-recommends ninja-build \
        ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
