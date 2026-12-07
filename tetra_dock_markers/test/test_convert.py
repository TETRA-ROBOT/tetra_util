import math

from tetra_dock_markers.convert import relay_markers, to_apriltag_orientation


def rotate(q, v):
    """쿼터니언 q(x, y, z, w)로 벡터 v 를 돌린다."""
    x, y, z, w = q
    m = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    return [sum(m[r][c] * v[c] for c in range(3)) for r in range(3)]


def close(a, b, tol=1e-3):
    return all(abs(p - q) < tol for p, q in zip(a, b))


def test_facing_marker_matches_apriltag_axes():
    # 합성 영상 실측: 정면 aruco/alvar 자세 (1, 0, 0, 0) — apriltag_ros 는 x (-1,0,0), y (0,1,0), z (0,0,-1)
    q = to_apriltag_orientation((1.0, 0.0, 0.0, 0.0))
    assert close(rotate(q, [1, 0, 0]), [-1, 0, 0])
    assert close(rotate(q, [0, 1, 0]), [0, 1, 0])
    assert close(rotate(q, [0, 0, 1]), [0, 0, -1])


def test_yawed_marker_matches_apriltag_measurement():
    # 20도 돌리고 오른쪽 0.1 m: aruco_ros (0.9853, 0, -0.1710, 0), apriltag_ros 측정 x (-0.943, 0, 0.332), z (-0.332, 0, -0.943)
    q = to_apriltag_orientation((0.9853, 0.0, -0.1710, 0.0))
    norm = math.sqrt(sum(c * c for c in q))
    q = tuple(c / norm for c in q)
    assert close(rotate(q, [1, 0, 0]), [-0.943, 0, 0.332], 0.01)
    assert close(rotate(q, [0, 0, 1]), [-0.332, 0, -0.943], 0.01)


def test_relay_names_frames_and_drops_duplicates_and_unknown_frames():
    relayed = relay_markers(
        [(5, '', (0.0, 0.0, 0.8), (1.0, 0.0, 0.0, 0.0)),
         (5, '', (0.0, 0.0, 0.9), (1.0, 0.0, 0.0, 0.0)),
         (7, 'other_cam', (0.1, 0.0, 0.8), (1.0, 0.0, 0.0, 0.0))],
        'camera1_color_optical_frame', 'aruco:')
    assert [(r.child_frame, r.parent_frame) for r in relayed] == [
        ('aruco:5', 'camera1_color_optical_frame'), ('aruco:7', 'other_cam')]
    assert relayed[0].position == (0.0, 0.0, 0.8)
    assert relay_markers([(1, '', (0, 0, 1), (0, 0, 0, 1))], '', 'alvar:') == []
