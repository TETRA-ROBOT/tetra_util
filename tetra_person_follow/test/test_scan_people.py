import math

from tetra_person_follow.geometry import Pose2D
from tetra_person_follow.scan_people import ScanSpec, detect_people_in_scan, find_people

SPEC = ScanSpec(angle_min=-math.pi, angle_increment=math.radians(0.5), range_min=0.05, range_max=20.0)


def circle_scan(objects, wall=None):
    """objects: [(x, y, 반지름)] 원기둥. wall: 앞쪽 x 거리의 벽."""
    count = int(round(2 * math.pi / SPEC.angle_increment))
    ranges = []
    for index in range(count):
        angle = SPEC.angle_min + index * SPEC.angle_increment
        dx, dy = math.cos(angle), math.sin(angle)
        best = math.inf
        for cx, cy, radius in objects:
            b = dx * cx + dy * cy
            c = cx * cx + cy * cy - radius * radius
            disc = b * b - c
            if disc >= 0 and b - math.sqrt(disc) > 0:
                best = min(best, b - math.sqrt(disc))
        if wall is not None and dx > 1e-6:
            best = min(best, wall / dx)
        ranges.append(best if math.isfinite(best) else float('inf'))
    return ranges


def test_two_legs_make_one_person_at_midpoint():
    ranges = circle_scan([(1.0, 0.12, 0.06), (1.0, -0.12, 0.06)])
    people = detect_people_in_scan(ranges, SPEC, Pose2D(0, 0, 0), 6.0)
    assert len(people) == 1
    assert people[0].kind == 'pair'
    assert abs(people[0].x - 0.96) < 0.06 and abs(people[0].y) < 0.03


def test_lone_leg_is_low_confidence():
    people = detect_people_in_scan(circle_scan([(1.5, 0.5, 0.06)]), SPEC, Pose2D(0, 0, 0), 6.0)
    assert len(people) == 1 and people[0].kind == 'leg' and people[0].confidence < 0.6


def test_wall_is_not_a_person():
    people = detect_people_in_scan(circle_scan([], wall=2.0), SPEC, Pose2D(0, 0, 0), 6.0)
    assert people == []


def test_far_objects_ignored_and_sensor_offset_applied():
    ranges = circle_scan([(1.0, 0.12, 0.06), (1.0, -0.12, 0.06), (8.0, 0.0, 0.06), (8.0, 0.3, 0.06)])
    people = detect_people_in_scan(ranges, SPEC, Pose2D(0.3, 0.0, 0.0), 6.0)
    assert len(people) == 1
    assert abs(people[0].x - 1.26) < 0.06


def test_wide_cluster_person():
    # 두 다리가 붙어 보이는 둥근 덩어리 (폭 약 36 cm)
    people = find_people([[(1.0 - 0.05 * math.sin(i / 9 * math.pi), 0.18 - 0.04 * i) for i in range(10)]])
    assert len(people) == 1 and people[0].kind == 'wide'
