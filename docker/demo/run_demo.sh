#!/bin/bash
# VoxelMap headless KITTI demo.
#  1. evaluates the authors' bundled trajectory Log/kitt_log.txt (KITTI seq 00) against ground truth;
#  2. fetches KITTI raw 2011_09_30_drive_0016 (= odometry seq 04, 271 scans, 1.13 GB) + odometry poses
#     from the public KITTI S3 mirror into /data (cached), converts it to a bag;
#  3. runs voxel_mapping_odom on it (ROS 1 master on port ${ROS_PORT}) and evaluates ATE vs ground truth.
# Prints "[demo] RESULT: PASS" if all 271 poses were produced and SE3-aligned ATE < ${ATE_MAX} m.
set -u
DATA=${DATA:-/data}; RESULTS=${RESULTS:-/results}; RATE=${RATE:-0.5}; ATE_MAX=${ATE_MAX:-1.0}
ROS_PORT=${ROS_PORT:-11536}
export ROS_MASTER_URI=http://localhost:${ROS_PORT} ROS_HOME=${RESULTS}/ros_home
mkdir -p "$DATA" "$RESULTS" "$ROS_HOME"
source /catkin_ws/devel/setup.bash
S3=https://s3.eu-central-1.amazonaws.com/avg-kitti
REPO=/catkin_ws/src/VoxelMap

# --- data -------------------------------------------------------------------------------
[ -s "$DATA/data_odometry_poses.zip" ] || wget -q -c -O "$DATA/data_odometry_poses.zip" $S3/data_odometry_poses.zip
unzip -o -q -j "$DATA/data_odometry_poses.zip" dataset/poses/00.txt dataset/poses/04.txt -d "$DATA/poses"
if [ ! -s "$DATA/kitti04.bag" ]; then
  [ -s "$DATA/2011_09_30_drive_0016_sync.zip" ] || \
    wget -q -c -O "$DATA/2011_09_30_drive_0016_sync.zip" $S3/raw_data/2011_09_30_drive_0016/2011_09_30_drive_0016_sync.zip
  python3 /demo/kitti_to_bag.py "$DATA/2011_09_30_drive_0016_sync.zip" 0 270 "$DATA/kitti04.bag" || exit 1
fi

# --- 1. authors' bundled seq-00 result ----------------------------------------------------
echo "[demo] === Authors' bundled trajectory (Log/kitt_log.txt, seq 00) vs KITTI ground truth ==="
python3 /demo/eval_kitti.py $REPO/Log/kitt_log.txt "$DATA/poses/00.txt" bundled_seq00 | tee "$RESULTS/eval_bundled_seq00.txt"

# --- 2. run VoxelMap on seq 04 ------------------------------------------------------------
echo "[demo] === Running VoxelMap on KITTI seq 04 (rosbag rate ${RATE}) ==="
OUT=$RESULTS/voxelmap_kitti.txt; rm -f "$OUT"
roscore -p $ROS_PORT > "$RESULTS/roscore.log" 2>&1 &
for i in $(seq 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
roslaunch /demo/mapping_kitti_demo.launch > "$RESULTS/voxelmap.log" 2>&1 &
sleep 4
START=$(date +%s)
rosbag play -q -r $RATE "$DATA/kitti04.bag" > "$RESULTS/rosbag.log" 2>&1
# wait for the node to finish its queue (one pose per scan)
for i in $(seq 120); do
  [ -s "$OUT" ] && [ "$(wc -l < "$OUT")" -ge 271 ] && break; sleep 1
done
END=$(date +%s)
sleep 1
rosnode kill -a >/dev/null 2>&1; sleep 2; kill %2 %1 2>/dev/null; wait 2>/dev/null
NPOSE=$( [ -s "$OUT" ] && wc -l < "$OUT" || echo 0 )
echo "[demo] wall time $((END-START)) s, poses written: $NPOSE"
grep -E "\[ Time \]" "$RESULTS/voxelmap.log" | tail -7 | sed 's/^/[demo] last scan: /'
grep -c "Degeneration" "$RESULTS/voxelmap.log" | sed 's/^/[demo] degeneration warnings: /'
[ "$NPOSE" -gt 10 ] || { tail -30 "$RESULTS/voxelmap.log"; echo "[demo] RESULT: FAIL (no trajectory)"; exit 1; }
python3 /demo/eval_kitti.py "$OUT" "$DATA/poses/04.txt" voxelmap_seq04 | tee "$RESULTS/eval_seq04.txt"
ATE=$(sed -n 's/^ATE_ALIGNED=\([0-9.]*\).*/\1/p' "$RESULTS/eval_seq04.txt")
echo "[demo] paper Table II (Ours full): seq 04 ATE 0.6 deg / 0.3 m; seq 00 0.9 deg / 2.8 m; FAST-LIO2 seq 04 0.7/0.5, seq 00 2.0/3.8"
if [ "$NPOSE" -ge 271 ] && python3 -c "import sys; sys.exit(0 if float('$ATE') < $ATE_MAX else 1)"; then
  echo "[demo] RESULT: PASS (seq 04: $NPOSE/271 poses, SE3-aligned ATE ${ATE} m < ${ATE_MAX} m)"
else
  echo "[demo] RESULT: FAIL (seq 04: $NPOSE/271 poses, SE3-aligned ATE ${ATE} m)"; exit 1
fi
