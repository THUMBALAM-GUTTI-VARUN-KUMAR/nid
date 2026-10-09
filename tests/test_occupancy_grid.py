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
