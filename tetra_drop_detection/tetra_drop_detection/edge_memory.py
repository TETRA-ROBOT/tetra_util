"""Step / drop-off marks kept in the odom frame while the camera cannot see them (no ROS imports)."""

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Tuple

import numpy as np

Cell = Tuple[int, int]


@dataclass
class EdgeMemory:
    """Marks kept in the odom frame while the camera cannot see them again.

    A mark is published after confirm_frames detections (single noisy frames do not stop the robot).
    It is forgotten when the camera sees plain ground there, when it stayed in view for memory_s
    without being detected again, or when it is farther than forget_distance from the robot. Marks
    out of view (the blind zone right ahead) are kept: that is where the robot would drive off.
    """

    cell: float = 0.10
    confirm_frames: int = 2
    memory_s: float = 2.0
    forget_distance: float = 3.0
    _cells: Dict[Cell, List[float]] = field(default_factory=dict)  # cell -> [hits, last_seen, z]

    def update(self, marks_odom: np.ndarray, ground_odom: np.ndarray, robot_xy: np.ndarray,
               in_view: Callable[[np.ndarray], np.ndarray], now: float) -> np.ndarray:
        """Add this frame's marks, forget stale ones, return the confirmed marks (odom, (K, 3))."""
        detected = set()
        for x, y, z in marks_odom.tolist():
            key = (math.floor(x / self.cell), math.floor(y / self.cell))
            if key not in detected:
                entry = self._cells.setdefault(key, [0, now, z])
                entry[0], entry[1], entry[2] = entry[0] + 1, now, z
                detected.add(key)
        for x, y in ground_odom.tolist():
            key = (math.floor(x / self.cell), math.floor(y / self.cell))
            if key not in detected:
                self._cells.pop(key, None)
        self._forget(robot_xy, in_view, now)
        confirmed = [((cx + 0.5) * self.cell, (cy + 0.5) * self.cell, entry[2])
                     for (cx, cy), entry in self._cells.items() if entry[0] >= self.confirm_frames]
        return np.array(confirmed, dtype=float).reshape(-1, 3)

    def _forget(self, robot_xy: np.ndarray, in_view: Callable[[np.ndarray], np.ndarray], now: float) -> None:
        if not self._cells:
            return
        keys = list(self._cells)
        centres = (np.array(keys, dtype=float) + 0.5) * self.cell
        visible = in_view(centres)
        far = np.hypot(centres[:, 0] - robot_xy[0], centres[:, 1] - robot_xy[1]) > self.forget_distance
        for key, is_visible, is_far in zip(keys, visible.tolist(), far.tolist()):
            stale = is_visible and now - self._cells[key][1] > self.memory_s
            if is_far or stale:
                del self._cells[key]

    def clear(self) -> None:
        self._cells.clear()
