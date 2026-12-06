# VoxelMap (RAL 2022) — ROS 1 Noetic image with a headless KITTI demo (CPU only).
#
# Build:   docker build --progress=plain -t osrr/hku-mars__voxelmap:demo .
#
# Run the demo (downloads KITTI raw drive 0016 = odometry seq 04, 1.13 GB, + poses, into /data and
# caches it there; runs voxel_mapping_odom on all 271 scans; prints ATE vs ground truth and
# "[demo] RESULT: PASS|FAIL"):
#          docker run --rm --name osrr_voxelmap -e ROS_DOMAIN_ID=236 \
#              -v /path/to/cache:/data -v /path/to/results:/results osrr/hku-mars__voxelmap:demo
#   env: RATE (rosbag play rate, default 0.5), ROS_PORT (ROS master port, default 11536), ATE_MAX (1.0 m)
#
# Interactive / own data:  docker run --rm -it osrr/hku-mars__voxelmap:demo bash
#          roslaunch voxel_map mapping_velodyne.launch rviz:=false   (+ rosbag play <bag with /velodyne_points>)
#
# livox_ros_driver is replaced by a message-only stub (docker/livox_ros_driver_stub): the real driver needs
# the Livox SDK, and VoxelMap only uses its CustomMsg header (Livox path not exercised by the demo).
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget unzip python3-numpy \
        libeigen3-dev libpcl-dev libceres-dev libopencv-dev \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge ros-noetic-tf \
        ros-noetic-eigen-conversions ros-noetic-nav-msgs ros-noetic-message-generation \
        ros-noetic-rosbag ros-noetic-image-transport \
    && rm -rf /var/lib/apt/lists/*

COPY docker/livox_ros_driver_stub /catkin_ws/src/livox_ros_driver
COPY . /catkin_ws/src/VoxelMap
# upstream CMakeLists passes -DMP_PROC_NUM="N" (a string) on 4-5 core machines such as CI runners: unquote it
RUN sed -i 's/-DMP_PROC_NUM="${PROC_NUM}"/-DMP_PROC_NUM=${PROC_NUM}/' /catkin_ws/src/VoxelMap/CMakeLists.txt
RUN rm -rf /catkin_ws/src/VoxelMap/docker/livox_ros_driver_stub && cd /catkin_ws && \
    . /opt/ros/noetic/setup.sh && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -j3 livox_ros_driver_generate_messages_cpp voxel_map_generate_messages_cpp && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -j3 && \
    ls -la devel/lib/voxel_map/voxel_mapping_odom
COPY docker/demo /demo
RUN echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc

WORKDIR /catkin_ws
CMD ["/demo/run_demo.sh"]
