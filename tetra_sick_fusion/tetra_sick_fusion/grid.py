"""RTAB-Map 격자(Livox)와 SICK 2D 격자를 한 OccupancyGrid 로 합치는 계산 (ROS 없음).

RTAB-Map 은 3D 점을 2D 로 내릴 때 Livox 광선이 지나간 칸을 비워, 높이 35 cm 의 SICK 만 보는 낮은 물체가
지도에서 지워졌다 (2026-12-21 S 창고: SICK 지도 벽의 약 40 % 가 3D 지도에서 빈칸, 2D·3D 광선 지우기 모두).
그래서 SICK 만 따로 2D 로 쌓은 격자(tetra_grid_mapper, SICK 끼리 광선 지우기라 지나간 사람은 지워진다)를 두고
둘을 칸마다 합친다:
- 어느 한쪽이라도 막힘(OCCUPIED_MIN 이상)이면 막힘 100
- 아니면 어느 한쪽이라도 빈칸(FREE_MAX 이하)이면 빈칸 0
- 둘 다 모르면 -1
경계값은 map_saver·trinary_map_relay 와 같은 0.65·0.25 (grid_mapper 는 0~100 확률, RTAB-Map 은 0·100·-1).
"""
from dataclasses import dataclass

import numpy as np

OCCUPIED_MIN = 65
FREE_MAX = 25


@dataclass
class Grid:
    """map 프레임 축에 나란한 격자 (회전 없음). data 는 행(y) 우선 height x width int8"""
    resolution: float
    origin_x: float
    origin_y: float
    data: np.ndarray

    @property
    def width(self):
        return int(self.data.shape[1])

    @property
    def height(self):
        return int(self.data.shape[0])


def grid_from_flat(resolution, origin_x, origin_y, width, height, flat):
    """OccupancyGrid 필드 → Grid"""
    data = np.asarray(flat, dtype=np.int8).reshape(int(height), int(width))
    return Grid(float(resolution), float(origin_x), float(origin_y), data)


def _resample(grid, resolution, origin_x, origin_y, width, height):
    """grid 를 새 격자 칸 가운데에서 가장 가까운 칸 값으로 옮긴다. 밖은 -1"""
    out = np.full((height, width), -1, dtype=np.int8)
    if grid is None or grid.data.size == 0:
        return out
    xs = origin_x + (np.arange(width) + 0.5) * resolution
    ys = origin_y + (np.arange(height) + 0.5) * resolution
    cols = np.floor((xs - grid.origin_x) / grid.resolution).astype(int)
    rows = np.floor((ys - grid.origin_y) / grid.resolution).astype(int)
    col_ok = (cols >= 0) & (cols < grid.width)
    row_ok = (rows >= 0) & (rows < grid.height)
    if not col_ok.any() or not row_ok.any():
        return out
    sub = grid.data[np.ix_(rows[row_ok], cols[col_ok])]
    out[np.ix_(np.where(row_ok)[0], np.where(col_ok)[0])] = sub
    return out


def merge_grids(primary, secondary):
    """primary(RTAB-Map) 해상도로 두 격자를 덮는 격자를 만들어 합친다. 한쪽이 None 이면 다른 쪽 그대로(값만 0·100·-1)"""
    grids = [g for g in (primary, secondary) if g is not None and g.data.size]
    if not grids:
        return None
    resolution = grids[0].resolution
    min_x = min(g.origin_x for g in grids)
    min_y = min(g.origin_y for g in grids)
    max_x = max(g.origin_x + g.width * g.resolution for g in grids)
    max_y = max(g.origin_y + g.height * g.resolution for g in grids)
    width = int(np.ceil((max_x - min_x) / resolution - 1e-6))
    height = int(np.ceil((max_y - min_y) / resolution - 1e-6))
    layers = [_resample(g, resolution, min_x, min_y, width, height).astype(np.int16) for g in grids]
    occupied = np.zeros((height, width), dtype=bool)
    free = np.zeros((height, width), dtype=bool)
    for layer in layers:
        occupied |= layer >= OCCUPIED_MIN
        free |= (layer >= 0) & (layer <= FREE_MAX)
    data = np.full((height, width), -1, dtype=np.int8)
    data[free] = 0
    data[occupied] = 100
    return crop_known(Grid(resolution, min_x, min_y, data), CROP_MARGIN_M)


# tetra_grid_mapper 는 처음부터 큰 빈 격자(약 41 m)를 내 합친 지도가 실제 공간보다 훨씬 커졌다 (S 창고 15 m: 저장 지도 4 배 넓이).
# 본 칸(빈칸·장애물)을 덮는 사각형 + 여유만 남긴다
CROP_MARGIN_M = 1.0


def crop_known(grid, margin_m):
    """알려진 칸(-1 이 아닌 칸)을 덮는 사각형 + margin_m 으로 자른다. 알려진 칸이 없으면 그대로"""
    rows, cols = np.nonzero(grid.data != -1)
    if rows.size == 0:
        return grid
    pad = int(round(margin_m / grid.resolution))
    r0, r1 = max(rows.min() - pad, 0), min(rows.max() + pad + 1, grid.height)
    c0, c1 = max(cols.min() - pad, 0), min(cols.max() + pad + 1, grid.width)
    return Grid(grid.resolution, grid.origin_x + c0 * grid.resolution, grid.origin_y + r0 * grid.resolution,
                grid.data[r0:r1, c0:c1].copy())


def load_map_yaml(yaml_path):
    """map_server YAML + PGM → Grid (trinary, negate 0 만). origin 에 회전이 있으면 None"""
    import os

    import yaml
    from PIL import Image
    with open(yaml_path, encoding='utf-8') as handle:
        meta = yaml.safe_load(handle)
    origin = meta.get('origin', [0.0, 0.0, 0.0])
    if len(origin) > 2 and abs(float(origin[2])) > 1e-6:
        return None
    image_path = meta['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(yaml_path), image_path)
    pixels = np.asarray(Image.open(image_path).convert('L'), dtype=np.float32)
    occupied_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.25))
    probability = (255.0 - pixels) / 255.0
    data = np.full(pixels.shape, -1, dtype=np.int8)
    # map_server(nav2_map_server map_io) 와 같은 부등호: 저장 지도는 free_thresh 0.196 이라 모름(205 = 0.19608)이 빈칸이 되지 않는다
    data[probability < free_thresh] = 0
    data[probability > occupied_thresh] = 100
    # PGM 은 위가 첫 줄, OccupancyGrid 는 아래(y 작은 쪽)가 첫 줄
    return Grid(float(meta['resolution']), float(origin[0]), float(origin[1]), np.flipud(data).copy())
