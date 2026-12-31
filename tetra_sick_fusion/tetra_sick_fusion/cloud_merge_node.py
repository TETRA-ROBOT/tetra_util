"""Livox 점구름 + SICK 2D 스캔 → 한 PointCloud2 (RTAB-Map scan_cloud 입력). 계산은 cloud.py.

- Livox 메시지마다 가장 최근 SICK 스캔(max_age 안)을 Livox 프레임으로 옮겨(정적 TF, 처음 한 번) 붙인다.
- 시각·프레임은 Livox 것. 두 센서 시각 차이(최대 ~70 ms)만큼의 움직임은 보정하지 않는다 (0.3 m/s 에서 2 cm).
- SICK 이 없거나 TF 를 아직 모르면 Livox 만 그대로 낸다 (지도가 끊기지 않게).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener

from .cloud import cloud_xyzi, parse_offsets, quaternion_matrix, scan_points

FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, n in enumerate(('x', 'y', 'z', 'intensity'))]


class CloudMergeNode(Node):
    def __init__(self):
        super().__init__('sick_cloud_merge')
        cloud_topic = self.declare_parameter('cloud_topic', '/livox/lidar').value
        scan_topic = self.declare_parameter('scan_topic', '/scan_filtered').value
        output_topic = self.declare_parameter('output_topic', '/livox_sick/points').value
        self.max_age = float(self.declare_parameter('max_age', 0.15).value)
        self.z_offsets = parse_offsets(self.declare_parameter('sick_z_offsets', '-0.1,-0.05,0,0.05,0.1').value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scan = None
        self.static_tfs = {}
        self.pub = self.create_publisher(PointCloud2, output_topic, qos_profile_sensor_data)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, cloud_topic, self.on_cloud, qos_profile_sensor_data)
        self.get_logger().info(f'{cloud_topic} + {scan_topic} -> {output_topic} (z offsets {self.z_offsets})')

    def on_scan(self, msg):
        self.scan = msg

    def static_tf(self, target, source):
        key = (target, source)
        if key not in self.static_tfs:
            try:
                t = self.tf_buffer.lookup_transform(target, source, Time()).transform
            except Exception:  # noqa: BLE001 TF 가 아직 없으면 다음 메시지에 다시 본다
                return None
            q = t.rotation
            self.static_tfs[key] = (quaternion_matrix(q.x, q.y, q.z, q.w),
                                    (t.translation.x, t.translation.y, t.translation.z))
        return self.static_tfs[key]

    def sick_points(self, cloud_msg):
        scan = self.scan
        if scan is None:
            return None
        age = abs((Time.from_msg(cloud_msg.header.stamp) - Time.from_msg(scan.header.stamp)).nanoseconds) * 1e-9
        if age > self.max_age:
            return None
        tf = self.static_tf(cloud_msg.header.frame_id, scan.header.frame_id)
        if tf is None:
            return None
        return scan_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
                           scan.intensities, tf[0], tf[1], self.z_offsets)

    def on_cloud(self, msg):
        fields = {f.name: f for f in msg.fields}
        if not all(name in fields for name in ('x', 'y', 'z')):
            return
        inten = fields.get('intensity')
        cloud = cloud_xyzi(msg.data, msg.point_step, (fields['x'].offset, fields['y'].offset, fields['z'].offset),
                           inten.offset if inten is not None and inten.datatype == PointField.FLOAT32 else None)
        sick = self.sick_points(msg)
        if sick is not None and len(sick):
            import numpy as np
            cloud = np.concatenate([cloud, sick])
        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = int(cloud.shape[0])
        out.fields = FIELDS
        out.is_bigendian = False
        out.point_step = 16
        out.row_step = 16 * out.width
        out.is_dense = True
        out.data = cloud.astype('float32').tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(CloudMergeNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
