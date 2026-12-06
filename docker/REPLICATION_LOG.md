---
venue: RAL
year: 2022
repo: hku-mars__VoxelMap
url: https://github.com/hku-mars/VoxelMap
commit: d787ee8
paper: Efficient and Probabilistic Adaptive Voxel Mapping for Accurate Online LiDAR Odometry
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/livox_ros_driver_stub/{CMakeLists.txt,package.xml,msg/*.msg}, docker/demo/{run_demo.sh,kitti_to_bag.py,eval_kitti.py,mapping_kitti_demo.launch,velodyne_kitti_demo.yaml}
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: downloaded KITTI raw 2011_09_30_drive_0016_sync (= KITTI odometry seq 04, 271 scans, 1.13 GB) + data_odometry_poses (1.3 MB) from the public KITTI S3 mirror; bundled Log/kitt_log.txt (authors' seq 00 trajectory)
demo: evaluates the authors' bundled seq 00 trajectory against ground truth, then runs voxel_mapping_odom headless on KITTI seq 04 (271 scans) and computes ATE/KITTI relative error vs ground truth
run_command: docker build --progress=plain -t osrr/hku-mars__voxelmap:demo . && docker run --rm --name osrr_voxelmap -e ROS_DOMAIN_ID=236 -v <cache>:/data -v <out>:/results osrr/hku-mars__voxelmap:demo
result: success
result_detail: "KITTI seq 04: 271/271 poses, ATE 0.18 m (SE3-aligned) / 0.67 m unaligned, rot 0.32 deg, KITTI rel. err 0.30 % (paper 0.6 deg/0.3 m, FAST-LIO2 0.7/0.5); bundled seq 00 log: ATE 1.83 m aligned, 0.82 % (paper 2.8 m); deterministic over 3 runs"
fixes: livox_ros_driver replaced by message-only stub (real driver needs Livox SDK); added missing image_transport dependency; own headless launch/config (no RViz, KITTI log path); KITTI raw zip to PointCloud2 bag converter; ATE evaluation script
image_size: 4.19 GB
build_minutes: 3
work_minutes: 20
date: "2026-12-06"
---

## Summary

VoxelMap builds in a ROS 1 Noetic container (CPU only, ~3 min) and runs headless on KITTI odometry sequence 04,
which comes from the public KITTI raw drive 2011_09_30_drive_0016. All 271 scans are processed. The
trajectory reaches 0.18 m ATE after SE(3) alignment, 0.67 m unaligned, and 0.32 deg rotation RMSE. The KITTI
relative translational error is 0.30 %. The paper's Table II gives 0.6 deg / 0.3 m for VoxelMap on seq 04 and
0.7 / 0.5 for FAST-LIO2. The authors also bundle their seq 00 trajectory (`Log/kitt_log.txt`). Scored against
KITTI ground truth, it gives 1.83 m ATE (aligned) and 0.82 % relative error. The paper reports 2.8 m for seq 00.
The results are identical across three runs at different playback rates and host loads.

## Repository

- C++ ROS 1 catkin package `voxel_map`, one node `voxel_mapping_odom` (`src/voxelMapping.cpp`). The voxel map
  and octree plane code is in `include/voxel_map_util.hpp`.
- Config `config/velodyne.yaml` (KITTI, HDL-64) and `config/l515.yaml`. Launch files open RViz by default.
- No IMU is used. The motion prior is constant velocity, and input clouds must already be de-skewed (KITTI
  odometry ones are).
- It depends on `livox_ros_driver` for `CustomMsg.h` (the Livox input path).
- No Docker files, no tests. The paper and supplementary PDFs are bundled, plus the authors' seq 00 trajectory.

## Steps

1. I read the README, CMakeLists, the node and the paper. Table II gives KITTI ATE in deg/m: Ours (full) 04 =
   0.6/0.3, 00 = 0.9/2.8. FAST-LIO2 (run with a constant-velocity prior by the authors) gives 04 = 0.7/0.5 and
   00 = 2.0/3.8.
2. Data: the full KITTI odometry velodyne archive is 80 GB, so I used KITTI raw drive 2011_09_30_drive_0016,
   frames 0-270. This is exactly odometry seq 04 (1.13 GB). Ground truth comes from `data_odometry_poses.zip`.
   Both are on the public S3 mirror (`https://s3.eu-central-1.amazonaws.com/avg-kitti/...`, HTTP 200, no
   sign-up). A copy downloaded earlier on this host by another replication was hard-linked into the scratch
   cache. `run_demo.sh` downloads them with `wget -c` when they are missing.
3. Dockerfile on `ros:noetic-ros-base-focal`, adding PCL, Ceres, OpenCV, cv_bridge, tf, eigen_conversions,
   image_transport and rosbag. `livox_ros_driver` is replaced by a message-only package containing just the
   upstream CustomMsg/CustomPoint `.msg` files. The real driver needs the Livox SDK, and the Velodyne path never
   uses it.
4. First build failed: `fatal error: image_transport/image_transport.h: No such file or directory`. The include
   is undeclared in package.xml/CMake but comes in transitively through cv_bridge, so I added
   `ros-noetic-image-transport`. The build then succeeded (2m45s, catkin_make -j3).
5. Demo scripts:
   - `kitti_to_bag.py` reads the velodyne `.bin` files straight from the zip. It writes `PointCloud2` messages
     on `/velodyne_points` with fields x,y,z,intensity,time,ring, stamped with the KITTI timestamps.
   - `mapping_kitti_demo.launch` runs the node without RViz.
   - `velodyne_kitti_demo.yaml` is the upstream config with `write_kitti_log: true` and the result path changed.
   - `eval_kitti.py` computes ATE (unaligned, and after Umeyama SE(3) alignment of positions), rotation RMSE,
     and the KITTI relative error over 100-800 m segments.
   - The ROS master runs on port 11536.
6. First run: PASS. The aligned rotation RMSE came out as a meaningless 80 deg, because the alignment rotation
   about the travel axis is ill-conditioned on the almost straight seq 04. I removed that number and report
   rotation RMSE only without alignment (both trajectories start at identity).
7. I rebuilt after editing the eval script. One `docker build -q` failed in the catkin_make step with no error
   text, under host load ~12. Rebuilding with `--progress=plain` succeeded with no changes. I ran the demo again
   at RATE=1.0 and RATE=0.5 and got identical metrics.

## Result

```
[demo] === Authors' bundled trajectory (Log/kitt_log.txt, seq 00) vs KITTI ground truth ===
[eval] bundled_seq00: poses=4541 (gt 4541) length=3724.2 m
[eval] bundled_seq00: ATE unaligned  trans RMSE = 6.745 m, rot RMSE = 1.581 deg, final pos err = 5.141 m
[eval] bundled_seq00: ATE SE3-aligned trans RMSE = 1.832 m (Umeyama on positions)
[eval] bundled_seq00: KITTI rel. error = 0.819 % trans, 0.2620 deg/100m rot (3283 segments)
[demo] === Running VoxelMap on KITTI seq 04 (rosbag rate 0.5) ===
[demo] wall time 57 s, poses written: 271
[demo] last scan: [ Time ]: average scan match: 27.0517
[demo] last scan: [ Time ]: average solve: 9.65585
[demo] last scan: [ Time ]: average map incremental: 33.9118
[demo] last scan: [ Time ]:  average total 76.8303
[demo] degeneration warnings: 0
[eval] voxelmap_seq04: poses=271 (gt 271) length=393.6 m
[eval] voxelmap_seq04: ATE unaligned  trans RMSE = 0.668 m, rot RMSE = 0.315 deg, final pos err = 1.452 m
[eval] voxelmap_seq04: ATE SE3-aligned trans RMSE = 0.184 m (Umeyama on positions)
[eval] voxelmap_seq04: KITTI rel. error = 0.299 % trans, 0.2002 deg/100m rot (43 segments)
[demo] paper Table II (Ours full): seq 04 ATE 0.6 deg / 0.3 m; seq 00 0.9 deg / 2.8 m; FAST-LIO2 seq 04 0.7/0.5, seq 00 2.0/3.8
[demo] RESULT: PASS (seq 04: 271/271 poses, SE3-aligned ATE 0.1842 m < 1.0 m)
```

| | ATE trans [m] | rot [deg] | paper (deg/m) |
|---|---|---|---|
| seq 04, this run | 0.18 aligned / 0.67 unaligned | 0.32 | 0.6 / 0.3 (FAST-LIO2 0.7 / 0.5) |
| seq 00, authors' bundled log | 1.83 aligned / 6.75 unaligned | 1.58 | 0.9 / 2.8 (FAST-LIO2 2.0 / 3.8) |

Timing: the average total per scan was 62-82 ms. The host was shared, with load average 7-12 on 16 cores,
because other replications were running in parallel. The paper reports 26.45 ms on an i7-10700. The node
consumes a deep subscriber queue, so no scans are dropped at either rate.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__VoxelMap.git
cd hku-mars__VoxelMap
docker build --progress=plain -t osrr/hku-mars__voxelmap:demo .
docker run --rm --name osrr_voxelmap -e ROS_DOMAIN_ID=236 \
  -v /data/ecervera/replication_scratch/hku-mars__VoxelMap/dl:/data \
  -v /data/ecervera/replication_scratch/hku-mars__VoxelMap/results:/results osrr/hku-mars__voxelmap:demo
# optional: -e RATE=1.0 (bag rate), -e ATE_MAX=1.0, -e ROS_PORT=11536
```
Build logs and run logs are in `/data/ecervera/replication_scratch/hku-mars__VoxelMap/` (`build*.log`,
`run1-3.log`, `results/`).

## Limitations / notes

- Only seq 04 (the shortest, mostly straight sequence) was run end to end. Seq 00 was checked only through the
  authors' bundled trajectory, because it would need the 80 GB odometry archive or the ~20 GB raw drive.
- The paper does not state its exact ATE protocol (alignment, rotation metric). This run reports both the
  aligned and the unaligned figure. The aligned translation figures (0.18 m on seq 04, 1.83 m on bundled seq 00)
  are at or below the paper's 0.3 m and 2.8 m.
- The FAST-LIO2 baseline was not run. FAST-LIO2 needs an IMU, which the KITTI odometry data does not have; the
  authors modified it to use a constant-velocity prior, and that modification is not released. Only the paper's
  FAST-LIO2 numbers are quoted.
- On a fresh machine the KITTI zips are downloaded by `run_demo.sh`. Here they were hard-linked from another
  replication's cache, so the download step itself was only checked by HEAD requests (HTTP 200).
- The Livox (`lidar_type: 1`) and L515 paths were not exercised. The L515 bags are on OneDrive and
  livox_ros_driver is a message-only stub.
- CPU only; no GPU is used or needed.
