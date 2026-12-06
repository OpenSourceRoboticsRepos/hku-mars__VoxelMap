# CLAUDE.md

## What this is
VoxelMap (Yuan et al., RAL 2022, "Efficient and Probabilistic Adaptive Voxel Mapping for Accurate Online
LiDAR Odometry"). A LiDAR odometry built on the FAST-LIO iterated EKF, where the map is a hash table of
voxels, each holding an adaptive octree of planes with probabilistic (covariance-carrying) plane parameters.
Point-to-plane residuals are weighted by both point and plane uncertainty. This repo runs without an IMU
(constant-velocity prior) and needs already de-skewed point clouds (e.g. KITTI odometry).

## Build (ROS 1, catkin)
- Package `voxel_map`; deps: roscpp, pcl_ros, cv_bridge, image_transport, tf, eigen_conversions, Eigen, PCL,
  Ceres (find_package only), OpenCV, and `livox_ros_driver` (only for `CustomMsg.h`).
- `catkin_make` in a workspace containing this repo and livox_ros_driver. Binary: `voxel_mapping_odom`.

## Run
- `roslaunch voxel_map mapping_velodyne.launch` (loads `config/velodyne.yaml`, opens RViz unless `rviz:=false`),
  then play a bag with `sensor_msgs/PointCloud2` on `/velodyne_points`.
- `Result/write_kitti_log: true` + `result_path` writes one KITTI-format pose (camera frame, 12 numbers) per scan.
- `config/l515.yaml` + `launch/mapping_l515.launch` for the Realsense L515 bags (OneDrive, not used here).
- `Log/kitt_log.txt`: the authors' own trajectory for KITTI seq 00 (4541 poses).

## Architecture
- `src/voxelMapping.cpp`: node main loop (subscribe, sync, de-skew/constant-velocity propagate, KITTI vertical
  angle correction `calib_laser` 0.15 deg, downsample, per-point covariance `calcBodyCov`, iterated EKF with
  `BuildResidualListOMP` against the voxel map, `updateVoxelMap`, publishing, logging).
- `include/voxel_map_util.hpp`: `OctoTree`, `Plane`, `buildVoxelMap`, `updateVoxelMap`, plane fitting with
  covariance, residual search, voxel map visualisation.
- `src/preprocess.{h,cpp}`: Livox / Velodyne / L515 point cloud parsing (velodyne: x,y,z,intensity,time,ring).
- `src/IMU_Processing.hpp`: FAST-LIO IMU propagation/undistortion (used with `imu_en: false` → constant velocity).

## Docker (replication)
- `Dockerfile` (ros:noetic-ros-base-focal), CPU only. `docker/livox_ros_driver_stub`: message-only
  livox_ros_driver (the real one needs the Livox SDK). `docker/demo/`:
  - `run_demo.sh` (default CMD): evaluates bundled `Log/kitt_log.txt` vs KITTI seq 00 GT; fetches KITTI raw
    2011_09_30_drive_0016 (= odometry seq 04, 271 scans, 1.13 GB) + odometry poses from the public KITTI S3
    mirror into `/data` (cached), converts to `kitti04.bag` (`kitti_to_bag.py`), runs the node with
    `velodyne_kitti_demo.yaml` (upstream config + KITTI log on) via `mapping_kitti_demo.launch` (no RViz),
    evaluates ATE with `eval_kitti.py`, prints `[demo] RESULT: PASS|FAIL`.
- Build/run:
  `docker build --progress=plain -t osrr/hku-mars__voxelmap:demo .`
  `docker run --rm --name osrr_voxelmap -e ROS_DOMAIN_ID=236 -v <cache>:/data -v <out>:/results osrr/hku-mars__voxelmap:demo`
- ROS master runs on port 11536 inside the container (`ROS_PORT`).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hku-mars__voxelmap:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hku-mars__voxelmap:demo osrr/hku-mars__voxelmap:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
