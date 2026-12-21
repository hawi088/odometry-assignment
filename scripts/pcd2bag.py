import array, re, sys, zipfile
import numpy as np
import rosbag2_py
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2, PointField

out, zips = sys.argv[1], sys.argv[2:]
entries = []
for path in zips:
    z = zipfile.ZipFile(path)
    for n in z.namelist():
        m = re.search(r'cloud_(\d+)_(\d+)\.pcd$', n)
        if m:
            entries.append((int(m[1]) * 10**9 + int(m[2]), z, n))
entries.sort(key=lambda e: e[0])

topic = '/os1_cloud_node/points'
writer = rosbag2_py.SequentialWriter()
writer.open(rosbag2_py.StorageOptions(uri=out, storage_id='sqlite3'),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
writer.create_topic(rosbag2_py.TopicMetadata(
    name=topic, type='sensor_msgs/msg/PointCloud2', serialization_format='cdr'))

keep = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                 ('intensity', '<f4'), ('t', '<u4')])

for i, (stamp, z, n) in enumerate(entries, 1):
    head, body = z.read(n).split(b'DATA binary\n', 1)
    h = dict(l.split(' ', 1) for l in head.decode().splitlines() if l[0] != '#')
    dtype = np.dtype([(f, '<' + t.lower() + s) for f, t, s in
                      zip(h['FIELDS'].split(), h['TYPE'].split(), h['SIZE'].split())])
    pts = np.frombuffer(body, dtype, count=int(h['POINTS']))
    cloud = np.empty(len(pts), keep)
    for f in keep.names:
        cloud[f] = pts[f]

    msg = PointCloud2()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    msg.header.frame_id = 'os1_lidar'
    msg.height, msg.width = int(h['HEIGHT']), int(h['WIDTH'])
    msg.fields = [PointField(name=f, offset=keep.fields[f][1],
                             datatype=6 if f == 't' else 7, count=1)
                  for f in keep.names]
    msg.point_step = keep.itemsize
    msg.row_step = keep.itemsize * msg.width
    msg.data = array.array('B', cloud.tobytes())
    writer.write(topic, serialize_message(msg), stamp)
    if i % 100 == 0 or i == len(entries):
        print(i, '/', len(entries))
