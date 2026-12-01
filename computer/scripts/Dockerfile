FROM ros:jazzy
# slam_toolbox = SLAM, nav2_map_server = map_saver used by slam_toolbox's save_map, rviz2 = visualization
# python3-fastapi + python3-uvicorn = Configurator settings page
RUN apt-get update && apt-get install -y --no-install-recommends ninja-build \
        ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-rviz2 \
        python3-fastapi python3-uvicorn \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
