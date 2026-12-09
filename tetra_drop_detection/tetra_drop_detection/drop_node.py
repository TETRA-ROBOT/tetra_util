"""drop_detector: steps up and drop-offs from the front depth camera -> obstacle cloud for Nav2.

The 2D lidars of the TETRA models scan ~0.25 m above the floor: a 15 cm step up passes under the scan
plane and a drop-off (stairs down, loading dock, missing floor) is not an obstacle at all. The STVL /
voxel layers drop the floor by height, so "missing floor" never reaches them either. This node runs
tetra_drop_detection.pipeline on every camera frame and publishes the marks (base frame, z just above
the floor) for the local costmap and collision_monitor.

A cloud is published for every camera frame, also when it is empty, so the costmap clears old marks
and a dead camera goes stale in collision_monitor (source_timeout) instead of looking like "no edges".
~/clear_memory (std_srvs/Trigger) forgets remembered marks, e.g. after a false mark stopped the robot.
"""

from typing import Optional

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from tetra_drop_detection.edge_memory import EdgeMemory
from tetra_drop_detection.ground_plane import quaternion_to_matrix
from tetra_drop_detection.pipeline import DetectorConfig, DropDetector, Pose, camera_height_ok
from tetra_drop_detection.raycast import D455_DECIMATED
from tetra_drop_detection.step_edges import StepParams


class DropDetectorNode(Node):
    """ROS wrapper of DropDetector (TF, camera_info, publishing)."""

    def __init__(self) -> None:
        super().__init__('drop_detector')
        self.base_frame: str = self.declare_parameter('base_frame', 'base_footprint').value
        self.odom_frame: str = self.declare_parameter('odom_frame', 'odom').value
        self.floor_z = float(self.declare_parameter('floor_z', 0.0).value)
        self.detector = DropDetector(self.make_config(), self.make_step_params(), self.make_memory(), D455_DECIMATED)
        self.create_service(Trigger, '~/clear_memory', self.clear_memory)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        output_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=5)
        self.publisher = self.create_publisher(PointCloud2, 'obstacles', output_qos)
        self.create_subscription(CameraInfo, 'camera_info', self.camera_info_callback, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, 'cloud', self.cloud_callback, qos_profile_sensor_data)
        # with the collision_monitor source on, no cloud = the robot cannot drive; say why in the log
        self.last_cloud_time = self.get_clock().now()
        self.create_timer(5.0, self.check_cloud_alive)

    def check_cloud_alive(self) -> None:
        silent = (self.get_clock().now() - self.last_cloud_time).nanoseconds * 1e-9
        if silent > 5.0:
            self.get_logger().warn(f'no depth cloud for {silent:.0f} s on {self.resolve_topic_name("cloud")} '
                                   '(RealSense pointcloud off or camera down?): collision_monitor stops the robot')

    def number(self, name: str, default: float) -> float:
        return float(self.declare_parameter(name, default).value)

    def make_config(self) -> DetectorConfig:
        return DetectorConfig(floor_z=self.floor_z, voxel=self.number('voxel', 0.05),
                              recheck_margin=self.number('recheck_margin', 0.30))

    def make_step_params(self) -> StepParams:
        """Husky thresholds, except what depends on the lower, level TETRA cameras (see README)."""
        return StepParams(
            max_step_height=self.number('max_step_height', 0.10),
            max_range=self.number('max_range', 2.5),
            max_depth=self.number('max_depth', 2.95),
            cliff_range=self.number('cliff_range', 1.3),
            # decimation 4 of the 640x480 depth (realsense_pointcloud.yaml): 1 / fy 97 px
            ray_angle_step=self.number('ray_angle_step', 0.0105),
            # 0.30, Husky 0.15: from 0.2 m up the lower floor behind a 15 cm step comes in rows ~0.17 m apart
            lower_ground_window=self.number('lower_ground_window', 0.30),
            min_edge_cells=int(self.declare_parameter('min_edge_cells', 3).value),
        )

    def make_memory(self) -> EdgeMemory:
        return EdgeMemory(confirm_frames=int(self.declare_parameter('confirm_frames', 2).value),
                          memory_s=self.number('memory_s', 2.0),
                          forget_distance=self.number('forget_distance', 3.0))

    def lookup(self, target: str, source: str, stamp: Optional[Time] = None) -> Optional[Pose]:
        """(R, t) of source in target, at stamp (latest if None or not available yet), or None."""
        last_error: Optional[TransformException] = None
        for when in ([stamp] if stamp is not None else []) + [Time()]:
            try:
                transform = self.tf_buffer.lookup_transform(target, source, when)
                break
            except TransformException as error:
                last_error = error
        else:
            self.get_logger().warn(f'no TF {target} <- {source}: {last_error}', throttle_duration_sec=5.0)
            return None
        rotation, translation = transform.transform.rotation, transform.transform.translation
        return (quaternion_to_matrix((rotation.x, rotation.y, rotation.z, rotation.w)),
                np.array([translation.x, translation.y, translation.z]))

    def camera_info_callback(self, info: CameraInfo) -> None:
        if info.k[0] > 0.0 and info.k[4] > 0.0:
            self.detector.intrinsics = (info.k[0], info.k[4], info.k[2], info.k[5], info.width, info.height)

    def clear_memory(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.detector.memory.clear()
        response.success, response.message = True, 'step / drop-off marks cleared'
        self.get_logger().info(response.message)
        return response

    def cloud_callback(self, cloud: PointCloud2) -> None:
        """Detect in one frame and publish the marks (possibly none)."""
        self.last_cloud_time = self.get_clock().now()
        mount = self.lookup(self.base_frame, cloud.header.frame_id)
        if mount is None:
            return
        if not camera_height_ok(mount, self.floor_z):
            self.get_logger().error(f'camera {cloud.header.frame_id} is {mount[1][2]:.2f} m above the floor: '
                                    'wrong TF / base_frame, not detecting', throttle_duration_sec=10.0)
            return
        xyz = point_cloud2.read_points_numpy(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        optical = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
        # odom at the frame time: the memory must not smear marks while the robot turns
        odom = self.lookup(self.odom_frame, self.base_frame, Time.from_msg(cloud.header.stamp))
        now = self.get_clock().now().nanoseconds * 1e-9
        obstacles = self.detector.process(optical, mount, odom, now)
        header = Header(stamp=cloud.header.stamp, frame_id=self.base_frame)
        self.publisher.publish(point_cloud2.create_cloud_xyz32(header, obstacles.astype(np.float32)))
        if obstacles.shape[0]:
            self.get_logger().info(f'{obstacles.shape[0] // 4} step / drop-off marks ahead', throttle_duration_sec=5.0)


def main() -> None:
    rclpy.init()
    node = DropDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
