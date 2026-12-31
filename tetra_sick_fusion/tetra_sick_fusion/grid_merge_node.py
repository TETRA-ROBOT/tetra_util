"""RTAB-Map 격자(Livox) + SICK 2D 격자 → /map. 계산은 grid.py.

tetra_rtabmap 런치(use_sick:=true)가 RTAB-Map 의 /map 과 get_map 서비스 이름을 바꿔 두고 이 노드를 그 자리에 둔다.
그래서 Nav2·관제는 예전 이름(/map, /rtabmap/get_map)으로 합친 지도를 받는다 (관제 지도 저장·첫 지도 받기 코드는 그대로).
- 매핑: 두 번째 층 = tetra_grid_mapper 가 RTAB-Map 의 map→odom 으로 SICK 스캔을 쌓은 격자 (secondary_topic)
- 위치 추정: 두 번째 층 = 저장한 지도 PGM (static_map_yaml, 매핑 때 합쳐 저장한 것). RTAB-Map 은 DB 에서 Livox 격자만 다시 만든다
get_map 은 RTAB-Map 의 바꾼 서비스(primary_get_map_service)를 불러 지금 그래프 격자를 받고 두 번째 층과 합쳐 돌려준다.
"""
import threading

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetMap
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from .grid import grid_from_flat, load_map_yaml, merge_grids

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def grid_from_msg(msg):
    info = msg.info
    if abs(info.origin.orientation.z) > 1e-6:
        return None
    return grid_from_flat(info.resolution, info.origin.position.x, info.origin.position.y,
                          info.width, info.height, msg.data)


class GridMergeNode(Node):
    def __init__(self):
        super().__init__('sick_grid_merge')
        primary_topic = self.declare_parameter('primary_topic', '/rtabmap/grid_livox').value
        secondary_topic = self.declare_parameter('secondary_topic', '/sick_grid').value
        static_map_yaml = self.declare_parameter('static_map_yaml', '').value
        output_topic = self.declare_parameter('output_topic', '/map').value
        service_name = self.declare_parameter('get_map_service', '/rtabmap/get_map').value
        primary_service = self.declare_parameter('primary_get_map_service', '/rtabmap/get_map_livox').value
        self.service_timeout = float(self.declare_parameter('get_map_timeout', 30.0).value)
        period = float(self.declare_parameter('publish_period', 1.0).value)
        self.frame_id = 'map'
        self.primary = None
        self.secondary = None
        self.dirty = False
        self.lock = threading.Lock()
        group = ReentrantCallbackGroup()
        if static_map_yaml:
            try:
                self.secondary = load_map_yaml(static_map_yaml)
            except Exception as error:  # noqa: BLE001 지도가 없으면 RTAB-Map 격자만 낸다
                self.get_logger().warn(f'cannot read {static_map_yaml}: {error}')
            self.get_logger().info(f'second layer: saved map {static_map_yaml} ({"ok" if self.secondary else "none"})')
            # RTAB-Map 이 DB 를 읽어 격자를 내기 전에도 Nav2·관제가 저장한 지도를 바로 받게 한다
            self.dirty = self.secondary is not None
        else:
            self.create_subscription(OccupancyGrid, secondary_topic, self.on_secondary, LATCHED, callback_group=group)
            self.get_logger().info(f'second layer: {secondary_topic}')
        self.create_subscription(OccupancyGrid, primary_topic, self.on_primary, LATCHED, callback_group=group)
        self.pub = self.create_publisher(OccupancyGrid, output_topic, LATCHED)
        self.client = self.create_client(GetMap, primary_service, callback_group=group)
        self.create_service(GetMap, service_name, self.on_get_map, callback_group=group)
        self.create_timer(period, self.publish_if_dirty, callback_group=group)

    def on_primary(self, msg):
        grid = grid_from_msg(msg)
        with self.lock:
            self.frame_id = msg.header.frame_id or 'map'
            self.primary = grid
            self.dirty = True

    def on_secondary(self, msg):
        grid = grid_from_msg(msg)
        with self.lock:
            self.secondary = grid
            self.dirty = True

    def to_msg(self, grid):
        msg = OccupancyGrid()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = float(grid.resolution)
        msg.info.width = grid.width
        msg.info.height = grid.height
        msg.info.origin.position.x = float(grid.origin_x)
        msg.info.origin.position.y = float(grid.origin_y)
        msg.info.origin.orientation.w = 1.0
        msg.data = np.asarray(grid.data, dtype=np.int8).ravel().tolist()
        return msg

    def publish_if_dirty(self):
        with self.lock:
            if not self.dirty:
                return
            self.dirty = False
            merged = merge_grids(self.primary, self.secondary)
        if merged is not None:
            self.pub.publish(self.to_msg(merged))

    def call_primary(self):
        """RTAB-Map 의 get_map 을 불러 지금 그래프 격자를 받는다. 실패하면 마지막 /map(primary)"""
        if not self.client.wait_for_service(timeout_sec=2.0):
            return None
        done = threading.Event()
        future = self.client.call_async(GetMap.Request())
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(self.service_timeout) or future.result() is None:
            return None
        return grid_from_msg(future.result().map)

    def on_get_map(self, _request, response):
        fresh = self.call_primary()
        with self.lock:
            if fresh is not None:
                self.primary = fresh
                self.dirty = True
            merged = merge_grids(self.primary, self.secondary)
        if merged is not None:
            response.map = self.to_msg(merged)
        return response


def main():
    rclpy.init()
    node = GridMergeNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
