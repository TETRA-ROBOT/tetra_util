import math

import numpy as np
import pytest

from tetra_person_follow.camera_people import Intrinsics, PersonBox
from tetra_person_follow.feet import find_feet, floor_point
from tetra_person_follow.geometry import RigidTransform

# H 의 전방 RealSense: 160x120 깊이, 바닥에서 19.5 cm, 앞을 똑바로 본다. base_link 는 바닥 위 10 cm
DEPTH = Intrinsics(97.0, 97.0, 80.0, 58.7, 160, 120)
COLOR = Intrinsics(609.6, 608.5, 320.5, 241.6, 640, 480)
FLOOR_Z = -0.1
OPTICAL_TO_BASE = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
CAMERA = RigidTransform(OPTICAL_TO_BASE, np.array([0.4, 0.0, 0.095]))


def render(cylinders, wall_x=None):
    """바닥과 세로 원기둥(x, y, 반지름)이 있는 깊이 영상."""
    depth = np.zeros((DEPTH.height, DEPTH.width), np.float32)
    for v in range(DEPTH.height):
        for u in range(DEPTH.width):
            xn, yn = DEPTH.normalized(u, v)
            ray = CAMERA.direction((xn, yn, 1.0))
            hits = []
            if ray[2] < -1e-6:
                hits.append((FLOOR_Z - 0.095) / ray[2])
            for cx, cy, radius in cylinders:
                dx, dy = cx - 0.4, cy
                a = ray[0] ** 2 + ray[1] ** 2
                b = ray[0] * dx + ray[1] * dy
                root = b * b - a * (dx * dx + dy * dy - radius ** 2)
                if root > 0:
                    hits.append((b - math.sqrt(root)) / a)
            if wall_x is not None:
                hits.append(wall_x - 0.4)
            depth[v, u] = min((hit for hit in hits if hit > 0), default=0.0)
    return depth


def test_two_feet_become_one_person_and_floor_is_ignored():
    feet = find_feet(render([(1.4, 0.12, 0.05), (1.4, -0.12, 0.05)]), DEPTH, CAMERA, FLOOR_Z)
    assert len(feet) == 1 and feet[0].kind == 'pair' and len(feet[0].feet) == 2
    assert math.dist((feet[0].x, feet[0].y), (1.37, 0.0)) < 0.05
    assert find_feet(render([]), DEPTH, CAMERA, FLOOR_Z) == []


def test_wall_and_thin_chair_leg_are_not_feet():
    assert find_feet(render([], wall_x=1.5), DEPTH, CAMERA, FLOOR_Z) == []
    assert find_feet(render([(1.2, 0.2, 0.012), (1.2, -0.2, 0.012)]), DEPTH, CAMERA, FLOOR_Z) == []


def test_floor_point_from_box_bottom():
    # 카메라에서 1 m 앞 바닥
    bottom = COLOR.cy + COLOR.fy * 0.195
    point = floor_point(PersonBox(280.0, 0.0, 361.0, bottom, 0.9), COLOR, CAMERA, FLOOR_Z)
    assert point == pytest.approx((1.4, 0.0), abs=0.01)
    assert floor_point(PersonBox(280.0, 0.0, 361.0, 479.0, 0.9), COLOR, CAMERA, FLOOR_Z) is None
    # 지평선 가까이(먼 사람)는 몇 픽셀에 수 m 가 달라져 쓰지 않는다
    assert floor_point(PersonBox(300.0, 100.0, 340.0, COLOR.cy + 20, 0.9), COLOR, CAMERA, FLOOR_Z) is None
