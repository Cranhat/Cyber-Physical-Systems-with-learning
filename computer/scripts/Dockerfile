FROM ros:jazzy
# slam_toolbox = SLAM, nav2_map_server = map_saver used by slam_toolbox's save_map, rviz2 = visualization
# python3-fastapi + python3-uvicorn = Configurator settings page
# python3-numpy + onnxruntime (pip) = benny_nav
RUN apt-get update && apt-get install -y --no-install-recommends ninja-build \
        ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-rviz2 \
        python3-fastapi python3-uvicorn python3-numpy python3-pip \
    && pip3 install --no-cache-dir --break-system-packages onnxruntime \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
