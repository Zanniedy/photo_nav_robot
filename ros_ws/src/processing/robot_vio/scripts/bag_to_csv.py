#!/usr/bin/env python3
"""record_vio_data.py 录的 bag → CSV（给 vio_replay 用）
  python3 bag_to_csv.py ~/max_robot/vio_data/run2
输出：robot_imu.csv（t,ax,ay,az,gx,gy,gz）、lio_odom.csv / lio_ekf_odom.csv / fg_odom.csv（t,x,y,yaw,cov0）、imu_odom_still.csv（t,still）
"""
import math
import os
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

d = os.path.expanduser(sys.argv[1])
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'),
       rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = {'/robot/imu': 't,ax,ay,az,gx,gy,gz', '/imu_odom/still': 't,still', '/lio_odom': 't,x,y,yaw,cov0',
        '/lio_ekf_odom': 't,x,y,yaw,cov0', '/fg_odom': 't,x,y,yaw,cov0'}
out = {k: open(os.path.join(d, k.strip('/').replace('/', '_') + '.csv'), 'w') for k in want if k in types}
for k, f in out.items():
    f.write(want[k] + '\n')
cnt = {k: 0 for k in out}
while r.has_next():
    k, data, ts = r.read_next()
    if k not in out:
        continue
    m = deserialize_message(data, get_message(types[k]))
    cnt[k] += 1
    if k == '/robot/imu':
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        a, g = m.linear_acceleration, m.angular_velocity
        out[k].write(f'{t:.6f},{a.x},{a.y},{a.z},{g.x},{g.y},{g.z}\n')
    elif k == '/imu_odom/still':
        out[k].write(f'{ts * 1e-9:.6f},{int(m.data)}\n')   # Bool 没有时间戳：用录到的时刻
    else:
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        out[k].write(f'{t:.6f},{m.pose.pose.position.x},{m.pose.pose.position.y},{yaw},{m.pose.covariance[0]}\n')
for f in out.values():
    f.close()
print(' '.join(f'{k}:{v}' for k, v in cnt.items()))
