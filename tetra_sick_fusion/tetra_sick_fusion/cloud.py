"""SICK 2D 스캔을 점으로 바꿔 Livox 점구름에 붙이는 계산 (ROS 없음).

RTAB-Map 은 점구름 입력이 하나뿐이라, 위치 추정(ICP)에 SICK 을 같이 쓰려면 한 점구름으로 합쳐야 한다.
SICK 점은 한 수평면에 있어 RTAB-Map 의 법선 바닥 판정이 법선을 수직으로 보고 바닥으로 버린다. 그래서 점마다
높이를 조금씩 달리한 복사본(z_offsets)을 둬 세로 커튼으로 만든다 (2026-12-21 S 녹화 재생).
지도에 SICK 장애물을 남기는 일은 grid.py(SICK 2D 층)가 한다: RTAB-Map 격자는 Livox 광선이 낮은 장애물을 지운다.
"""
import numpy as np


def quaternion_matrix(x, y, z, w):
    """사원수 → 3x3 회전 행렬"""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def scan_points(ranges, angle_min, angle_increment, range_min, range_max,
                intensities, rotation, translation, z_offsets=(0.0,)):
    """LaserScan → N x 4 (x, y, z, intensity) float32, 대상 프레임 좌표.

    rotation·translation: 스캔 프레임 → 대상 프레임 (정적 TF).
    z_offsets: 대상 프레임 z 에 더해 복제할 높이들 (m).
    """
    ranges = np.asarray(ranges, dtype=np.float32)
    angles = angle_min + np.arange(len(ranges), dtype=np.float32) * angle_increment
    ok = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    r, a = ranges[ok], angles[ok]
    pts = np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)], axis=1)
    pts = pts @ np.asarray(rotation, dtype=np.float64).T + np.asarray(translation, dtype=np.float64)
    inten = np.asarray(intensities, dtype=np.float32)
    inten = inten[ok] if len(inten) == len(ranges) else np.zeros(len(r), np.float32)
    base = np.column_stack([pts.astype(np.float32), inten])
    copies = []
    for dz in z_offsets:
        copy = base.copy()
        copy[:, 2] += np.float32(dz)
        copies.append(copy)
    return np.concatenate(copies) if copies else base[:0]


def cloud_xyzi(data, point_step, offsets, intensity_offset=None):
    """PointCloud2 의 바이트 → N x 4 float32. x·y·z 가 NaN 인 점은 뺀다.

    offsets: (x, y, z) 필드 오프셋. intensity_offset: float32 intensity 필드 오프셋 (없으면 0)
    """
    raw = np.frombuffer(data, dtype=np.uint8).reshape(-1, point_step)

    def column(offset):
        return raw[:, offset:offset + 4].copy().view(np.float32).ravel()
    x, y, z = (column(o) for o in offsets)
    inten = column(intensity_offset) if intensity_offset is not None else np.zeros_like(x)
    out = np.column_stack([x, y, z, inten])
    return out[np.isfinite(out[:, :3]).all(axis=1)]


def parse_offsets(text):
    """'-0.1,0,0.1' → (-0.1, 0.0, 0.1). 비면 (0.0,)"""
    values = tuple(float(v) for v in str(text).split(',') if v.strip())
    return values or (0.0,)
