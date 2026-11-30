"""Unit tests for OccupancyGrid2D mapping module."""

import numpy as np
import pytest

from slam_mapping.occupancy_grid import OccupancyGrid2D


def test_occupancy_grid_init():
    grid = OccupancyGrid2D(width_cells=100, height_cells=100, resolution_units=0.5)
    stats = grid.get_stats()
    assert stats["total_cells"] == 10000
    assert stats["free_cells"] == 0
    assert stats["occupied_cells"] == 0
    assert stats["unknown_cells"] == 10000


def test_occupancy_grid_raycasting():
    grid = OccupancyGrid2D(width_cells=100, height_cells=100, resolution_units=0.2)

    # Raycast from origin (0, 0) to obstacle at (0, 2)
    grid.update_ray(sensor_x=0.0, sensor_z=0.0, obs_x=0.0, obs_z=2.0)

    stats = grid.get_stats()
    # Intervening cells must be carved as free space
    assert stats["free_cells"] > 0
    # Endpoint cell must be marked occupied
    assert stats["occupied_cells"] >= 1

    # Check image rendering
    img = grid.render_map_image(current_pose=(0.0, 0.0), out_size=(100, 100))
    assert img.shape == (100, 100, 3)


def test_occupancy_grid_360_laserscan():
    """Verify 360-degree LiDAR raycasting carves free space in all directions."""
    grid = OccupancyGrid2D(width_cells=120, height_cells=120, resolution_units=0.1)

    # 360 beam laser scan with walls at 3.0 meters in all directions
    num_beams = 360
    ranges = np.full(num_beams, 3.0, dtype=np.float32)

    grid.add_laserscan(
        sensor_x=0.0,
        sensor_z=0.0,
        sensor_yaw=0.0,
        ranges=ranges,
        angle_min=-np.pi,
        angle_increment=2.0 * np.pi / num_beams,
        range_min=0.15,
        range_max=12.0,
        subsample_step=1,
    )

    stats = grid.get_stats()
    # Circular free space carved out
    assert stats["free_cells"] > 500
    # Perimeter wall cells marked occupied
    assert stats["occupied_cells"] > 50

