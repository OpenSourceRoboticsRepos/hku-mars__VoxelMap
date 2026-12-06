#!/usr/bin/env python3
"""Convert a KITTI raw *_sync.zip (velodyne_points) into a ROS1 bag with sensor_msgs/PointCloud2
on /velodyne_points (fields x y z intensity time ring, as expected by VoxelMap's velodyne_handler).
Usage: kitti_to_bag.py <drive_sync.zip> <first_frame> <last_frame> <out.bag>
KITTI odometry seq 04 == raw 2011_09_30_drive_0016 frames 0..270."""
import sys, zipfile, datetime
import numpy as np
import rospy, rosbag
from sensor_msgs.msg import PointCloud2, PointField

zpath, first, last, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
z = zipfile.ZipFile(zpath)
names = z.namelist()
root = [n for n in names if n.endswith('velodyne_points/timestamps.txt')][0].rsplit('/', 1)[0]
stamps = z.read(root + '/timestamps.txt').decode().split('\n')
fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1),
          PointField('z', 8, PointField.FLOAT32, 1), PointField('intensity', 12, PointField.FLOAT32, 1),
          PointField('time', 16, PointField.FLOAT32, 1), PointField('ring', 20, PointField.UINT16, 1)]
dt = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'time', 'ring'],
               'formats': ['<f4', '<f4', '<f4', '<f4', '<f4', '<u2'],
               'offsets': [0, 4, 8, 12, 16, 20], 'itemsize': 24})
t0 = None
with rosbag.Bag(out, 'w') as bag:
    for i in range(first, last + 1):
        pts = np.frombuffer(z.read('%s/data/%010d.bin' % (root, i)), dtype=np.float32).reshape(-1, 4)
        s = stamps[i].strip()
        d = datetime.datetime.strptime(s[:26], '%Y-%m-%d %H:%M:%S.%f')
        ts = d.replace(tzinfo=datetime.timezone.utc).timestamp()
        arr = np.zeros(len(pts), dtype=dt)
        arr['x'], arr['y'], arr['z'], arr['intensity'] = pts[:, 0], pts[:, 1], pts[:, 2], pts[:, 3]
        msg = PointCloud2()
        msg.header.stamp = rospy.Time.from_sec(ts)
        msg.header.frame_id = 'velodyne'
        msg.header.seq = i - first
        msg.height, msg.width = 1, len(pts)
        msg.fields, msg.is_bigendian, msg.point_step = fields, False, 24
        msg.row_step, msg.is_dense = 24 * len(pts), True
        msg.data = arr.tobytes()
        bag.write('/velodyne_points', msg, msg.header.stamp)
print('[convert] wrote %d scans to %s' % (last - first + 1, out))
