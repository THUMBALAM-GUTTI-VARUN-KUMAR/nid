"""2D Occupancy Grid Mapping module for NIDAR AirMouse.

Maintains a discrete 2D occupancy grid representation (Free = 0, Occupied = 100, Unknown = -1)
projected onto the ground plane (X-Z plane). Uses Bresenham raycasting from the camera pose
to triangulated 3D obstacle points to carve free space and mark obstacles.
"""

from typing import Tuple, List, Optional, Dict, Any
import numpy as np
import cv2


class OccupancyGrid2D:
    """Represents a continuous 2D occupancy grid."""

    def __init__(
        self,
        width_cells: int = 250,
        height_cells: int = 250,
        resolution_units: float = 0.25,
        origin_x: Optional[float] = None,
        origin_z: Optional[float] = None,
    ):
        """Initialize the 2D occupancy grid.

        Args:
            width_cells: Grid width in cells (X axis).
            height_cells: Grid height in cells (Z axis).
            resolution_units: Relative world units per cell side.
            origin_x, origin_z: World coordinate corresponding to grid center.
        """
        self.width_cells = width_cells
        self.height_cells = height_cells
        self.resolution = resolution_units

        # Center origin in the middle of the grid by default
        self.origin_x = origin_x if origin_x is not None else 0.0
        self.origin_z = origin_z if origin_z is not None else 0.0

        # Occupancy probabilities in log-odds or byte values:
        # -1 = Unknown, 0 = Free, 100 = Occupied
        self.grid = np.full((self.height_cells, self.width_cells), -1, dtype=np.int8)

        # Hit counts for probabilistic confirmation
        self.hits = np.zeros((self.height_cells, self.width_cells), dtype=np.int16)
        self.misses = np.zeros((self.height_cells, self.width_cells), dtype=np.int16)
        self.survivors: List[Tuple[float, float]] = []

    def world_to_grid(self, x: float, z: float) -> Tuple[int, int]:
        """Convert world coordinates (X, Z) to grid indices (gx, gz)."""
        gx = int((x - self.origin_x) / self.resolution + self.width_cells / 2.0)
        gz = int((z - self.origin_z) / self.resolution + self.height_cells / 2.0)
        return gx, gz

    def grid_to_world(self, gx: int, gz: int) -> Tuple[float, float]:
        """Convert grid indices (gx, gz) to world coordinates (X, Z)."""
        x = (gx - self.width_cells / 2.0) * self.resolution + self.origin_x
        z = (gz - self.height_cells / 2.0) * self.resolution + self.origin_z
        return x, z

    def is_inside(self, gx: int, gz: int) -> bool:
        """Check if grid coordinates lie within bounds."""
        return 0 <= gx < self.width_cells and 0 <= gz < self.height_cells

    def _bresenham_line(self, x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
        """Bresenham's line algorithm yielding integer cell coordinates from (x0, y0) to (x1, y1)."""
        points = []
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy

        curr_x, curr_y = x0, y0
        while True:
            points.append((curr_x, curr_y))
            if curr_x == x1 and curr_y == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                curr_x += sx
            if e2 < dx:
                err += dx
                curr_y += sy

        return points

    def update_ray(self, sensor_x: float, sensor_z: float, obs_x: float, obs_z: float) -> None:
        """Raycast from sensor position to obstacle: carve free space, mark endpoint obstacle."""
        gx0, gz0 = self.world_to_grid(sensor_x, sensor_z)
        gx1, gz1 = self.world_to_grid(obs_x, obs_z)

        # Clip line if outside bounds
        if not self.is_inside(gx0, gz0) and not self.is_inside(gx1, gz1):
            return

        cells = self._bresenham_line(gx0, gz0, gx1, gz1)

        # Intervening cells are free space
        for gx, gz in cells[:-1]:
            if self.is_inside(gx, gz):
                self.misses[gz, gx] += 1
                if self.grid[gz, gx] != 100:  # Don't overwrite firmly confirmed obstacles immediately
                    self.grid[gz, gx] = 0

        # Endpoint cell is occupied obstacle
        if cells:
            last_x, last_z = cells[-1]
            if self.is_inside(last_x, last_z):
                self.hits[last_z, last_x] += 1
                # Confirm obstacle after threshold
                if self.hits[last_z, last_x] >= 2 or self.grid[last_z, last_x] == -1:
                    self.grid[last_z, last_x] = 100

    def add_landmarks(self, sensor_pos: Tuple[float, float, float], landmarks_3d: np.ndarray, max_rays: int = 35) -> None:
        """Project 3D landmarks into 2D ground plane and perform raycasting."""
        if len(landmarks_3d) == 0:
            return
        cam_x, _, cam_z = sensor_pos

        # Subsample rays to ensure lightweight CPU execution
        if len(landmarks_3d) > max_rays:
            step = max(1, len(landmarks_3d) // max_rays)
            pts = landmarks_3d[::step]
        else:
            pts = landmarks_3d

        for pt in pts:
            pt_x, pt_y, pt_z = pt[0], pt[1], pt[2]
            self.update_ray(cam_x, cam_z, pt_x, pt_z)

    def add_laserscan(
        self,
        sensor_x: float,
        sensor_z: float,
        sensor_yaw: float,
        ranges: np.ndarray,
        angle_min: float = -np.pi,
        angle_increment: float = 2.0 * np.pi / 360.0,
        range_min: float = 0.15,
        range_max: float = 12.0,
        subsample_step: int = 2,
    ) -> None:
        """Project 360-degree LiDAR laser scan ranges into 2D ground plane and raycast."""
        if ranges is None or len(ranges) == 0:
            return

        num_pts = len(ranges)
        for i in range(0, num_pts, max(1, subsample_step)):
            r = ranges[i]
            if not np.isfinite(r):
                continue
            theta = sensor_yaw + angle_min + i * angle_increment
            if range_min <= r <= range_max:
                obs_x = sensor_x + r * np.cos(theta)
                obs_z = sensor_z + r * np.sin(theta)
                self.update_ray(sensor_x, sensor_z, obs_x, obs_z)
            elif r > range_max:
                free_x = sensor_x + range_max * np.cos(theta)
                free_z = sensor_z + range_max * np.sin(theta)
                self.update_ray(sensor_x, sensor_z, free_x, free_z)

    def pin_survivor(self, x: float, z: float) -> Tuple[int, int]:
        """Mark a confirmed survivor location on the 2D occupancy grid."""
        gx, gz = self.world_to_grid(x, z)
        self.survivors.append((x, z))
        # Stamp a 3x3 footprint of occupied cells
        for dx in [-1, 0, 1]:
            for dz in [-1, 0, 1]:
                if self.is_inside(gx + dx, gz + dz):
                    self.grid[gz + dz, gx + dx] = 100
                    self.hits[gz + dz, gx + dx] += 10
        return gx, gz

    def render_map_image(
        self,
        current_pose: Optional[Tuple[float, float]] = None,
        trajectory: Optional[List[Dict[str, Any]]] = None,
        out_size: Tuple[int, int] = (360, 360),
    ) -> np.ndarray:
        """Render the 2D occupancy grid into a stylized visual map image."""
        # Create base canvas: Unknown = dark navy/gray
        img = np.full((self.height_cells, self.width_cells, 3), (25, 27, 34), dtype=np.uint8)

        # Free space = soft blue-gray (0)
        free_mask = (self.grid == 0)
        img[free_mask] = (60, 68, 85)

        # Occupied obstacles = bright orange-red (100)
        obs_mask = (self.grid == 100)
        img[obs_mask] = (0, 140, 255)

        # Invert vertical axis for standard top-down viewing (forward Z points up)
        img_flipped = cv2.flip(img, 0)

        # Draw trajectory history
        if trajectory and len(trajectory) > 1:
            pts_pixels = []
            for p in trajectory:
                gx, gz = self.world_to_grid(p["x"], p["z"])
                # Adjust for vertical flip
                py = self.height_cells - 1 - gz
                if 0 <= gx < self.width_cells and 0 <= py < self.height_cells:
                    pts_pixels.append((gx, py))

            for i in range(1, len(pts_pixels)):
                cv2.line(img_flipped, pts_pixels[i - 1], pts_pixels[i], (0, 220, 255), 1, cv2.LINE_AA)

        # Draw current camera position
        if current_pose is not None:
            cgx, cgz = self.world_to_grid(current_pose[0], current_pose[1])
            cpy = self.height_cells - 1 - cgz
            if 0 <= cgx < self.width_cells and 0 <= cpy < self.height_cells:
                cv2.circle(img_flipped, (cgx, cpy), 4, (0, 255, 0), -1)

        # Resize to requested output size
        if img_flipped.shape[:2] != (out_size[1], out_size[0]):
            img_flipped = cv2.resize(img_flipped, out_size, interpolation=cv2.INTER_NEAREST)

        # Add title header
        cv2.putText(img_flipped, "2D Occupancy Grid Map", (10, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(img_flipped, "[Free: Gray | Obs: Orange]", (10, 36),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 200, 255), 1, cv2.LINE_AA)

        return img_flipped

    def get_stats(self) -> Dict[str, Any]:
        """Compute mapping statistics."""
        total = self.width_cells * self.height_cells
        free_count = int(np.sum(self.grid == 0))
        obs_count = int(np.sum(self.grid == 100))
        unknown_count = int(np.sum(self.grid == -1))
        return {
            "total_cells": total,
            "free_cells": free_count,
            "occupied_cells": obs_count,
            "unknown_cells": unknown_count,
            "explored_percentage": round((free_count + obs_count) / total * 100.0, 2),
        }
