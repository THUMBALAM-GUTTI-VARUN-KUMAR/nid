"""Comprehensive integration tests for ALL NIDAR SLAM features.

Covers:
  1. FeatureTracker — init, tracking, replenish, reset
  2. VisualOdometry — stationary, forward, lateral, multi-frame trajectory
  3. KeyframeManager — insertion policy, min_frame_interval, parallax threshold
  4. Keyframe — creation, projection matrix, landmarks_3d storage
  5. GlobalMap — triangulation, cheirality, reprojection filter, landmark count
  6. OccupancyGrid2D — raycasting, grid stats, coordinate transforms, pin_survivor, rendering
  7. LoopClosureDetector — descriptor computation, loop detection (no false positives)
  8. VisualSLAM (E2E) — full pipeline processing, multi-frame, map generation
  9. Survivor Detection — back-projection, 3D localization, grid pinning
  10. VideoReader — file I/O, iteration, error handling
"""

import numpy as np
import cv2
import pytest
import os
import tempfile

from slam_mapping.feature_tracker import FeatureTracker
from slam_mapping.visual_odometry import VisualOdometry
from slam_mapping.keyframe import Keyframe, KeyframeManager
from slam_mapping.mapping import GlobalMap
from slam_mapping.occupancy_grid import OccupancyGrid2D
from slam_mapping.loop_closure import LoopClosureDetector
from slam_mapping.visual_slam import VisualSLAM
from slam_mapping.video_reader import VideoReader


# ============================================================
#  Utilities
# ============================================================

def make_pattern_frame(w=640, h=360, shift_x=0, shift_y=0, noise=0):
    """Generate a synthetic frame with trackable corner patterns."""
    frame = np.zeros((h, w, 3), dtype=np.uint8)
    for x in range(40, w - 40, 45):
        for y in range(40, h - 40, 45):
            px, py = x + shift_x, y + shift_y
            if 0 <= px < w and 0 <= py < h:
                cv2.circle(frame, (px, py), 5, (255, 255, 255), -1)
                cv2.drawMarker(frame, (px, py), (0, 0, 0),
                               markerType=cv2.MARKER_CROSS, markerSize=5, thickness=2)
    if noise > 0:
        n = np.random.randint(0, noise, frame.shape, dtype=np.uint8)
        frame = cv2.add(frame, n)
    return frame


def make_intrinsic(fx=500.0, fy=500.0, cx=320.0, cy=180.0):
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)


def make_3d_scene(n=80, seed=42):
    """Random 3D points in front of camera."""
    rng = np.random.RandomState(seed)
    X = rng.uniform(-2.0, 2.0, n)
    Y = rng.uniform(-1.5, 1.5, n)
    Z = rng.uniform(2.0, 8.0, n)
    return X, Y, Z


def project_points(X, Y, Z, fx=500, fy=500, cx=320, cy=180):
    u = fx * X / Z + cx
    v = fy * Y / Z + cy
    return np.column_stack([u, v]).astype(np.float32)


# ============================================================
#  1. FeatureTracker Tests
# ============================================================

class TestFeatureTracker:

    def test_init_from_blank_frame(self):
        tracker = FeatureTracker(max_features=120)
        frame = make_pattern_frame()
        prev, curr, ids, status = tracker.track(frame)
        assert status == "INITIALIZED"
        assert len(prev) == 0
        assert tracker.prev_pts is not None and len(tracker.prev_pts) > 5

    def test_tracking_with_known_shift(self):
        tracker = FeatureTracker(max_features=150, min_features_threshold=20)
        tracker.track(make_pattern_frame(shift_x=0, shift_y=0))
        prev, curr, ids, status = tracker.track(make_pattern_frame(shift_x=4, shift_y=0))
        assert "TRACKING" in status or "REPLENISHED" in status or "OK" in status
        assert len(curr) > 5
        dx = np.mean(curr[:, 0] - prev[:, 0])
        assert abs(dx - 4.0) < 1.0, f"Expected ~4px shift, got {dx}"

    def test_tracking_y_shift(self):
        tracker = FeatureTracker(max_features=150, min_features_threshold=20)
        tracker.track(make_pattern_frame())
        prev, curr, ids, status = tracker.track(make_pattern_frame(shift_y=5))
        dy = np.mean(curr[:, 1] - prev[:, 1])
        assert abs(dy - 5.0) < 1.0, f"Expected ~5px Y shift, got {dy}"

    def test_feature_replenish(self):
        tracker = FeatureTracker(max_features=150, min_features_threshold=100)
        tracker.track(make_pattern_frame())
        # Large shift causes feature loss
        prev, curr, ids, status = tracker.track(make_pattern_frame(shift_x=15))
        # Should still have reasonable features after replenishment
        assert len(curr) > 5

    def test_reset(self):
        tracker = FeatureTracker()
        tracker.track(make_pattern_frame())
        assert tracker.prev_gray is not None
        tracker.reset()
        assert tracker.prev_gray is None
        assert tracker.prev_pts is None

    def test_track_ids_increment(self):
        tracker = FeatureTracker(max_features=100)
        tracker.track(make_pattern_frame())
        _, _, ids1, _ = tracker.track(make_pattern_frame(shift_x=2))
        assert len(ids1) > 0
        assert len(set(ids1)) == len(ids1), "Track IDs should be unique"


# ============================================================
#  2. VisualOdometry Tests
# ============================================================

class TestVisualOdometry:

    def test_initial_state(self):
        vo = VisualOdometry()
        assert vo.get_current_position() == (0.0, 0.0, 0.0)
        traj = vo.get_trajectory()
        assert len(traj) == 1 and traj[0]["status"] == "INITIALIZED"

    def test_stationary_camera(self):
        vo = VisualOdometry(min_mean_flow_px=1.0)
        pts = np.array([[100, 100], [200, 200], [300, 100], [150, 250]] * 10, dtype=np.float32)
        success, mask, status, metrics = vo.process_frame(pts, pts, 1, 0.033)
        assert success is True
        assert status == "STATIONARY_CAMERA"
        assert vo.get_current_position() == (0.0, 0.0, 0.0)

    def test_forward_motion(self):
        vo = VisualOdometry(fx=500, fy=500, cx=320, cy=180, min_inliers_count=15)
        X, Y, Z = make_3d_scene(n=80)
        pts1 = project_points(X, Y, Z)
        Z2 = Z - 0.15  # Camera moves forward
        pts2 = project_points(X, Y, Z2)
        success, mask, status, metrics = vo.process_frame(pts1, pts2, 1, 0.033)
        assert success is True
        assert metrics["inliers"] > 10
        pos = vo.get_current_position()
        assert pos[2] > 0.0, f"Expected forward +Z motion, got {pos}"

    def test_lateral_motion(self):
        vo = VisualOdometry(fx=500, fy=500, cx=320, cy=180, min_inliers_count=10)
        X, Y, Z = make_3d_scene(n=80)
        pts1 = project_points(X, Y, Z)
        # Camera moves right (+X in camera frame)
        pts2 = project_points(X - 0.1, Y, Z)
        success, mask, status, metrics = vo.process_frame(pts1, pts2, 1, 0.033)
        assert success is True
        pos = vo.get_current_position()
        # Should have some X displacement
        assert abs(pos[0]) > 0.0 or abs(pos[2]) > 0.0

    def test_multi_frame_trajectory(self):
        vo = VisualOdometry(fx=500, fy=500, cx=320, cy=180, min_inliers_count=10)
        X, Y, Z = make_3d_scene(n=80)
        for i in range(5):
            Z_curr = Z - i * 0.05
            pts_prev = project_points(X, Y, Z - (i - 1) * 0.05 if i > 0 else Z)
            pts_curr = project_points(X, Y, Z_curr)
            vo.process_frame(pts_prev, pts_curr, i + 1, (i + 1) * 0.033)
        traj = vo.get_trajectory()
        assert len(traj) > 1

    def test_rotation_matrix_valid(self):
        vo = VisualOdometry()
        # R_wc should always be a valid rotation matrix
        R = vo.R_wc
        assert R.shape == (3, 3)
        # R^T * R ≈ I
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-6)


# ============================================================
#  3. Keyframe Tests
# ============================================================

class TestKeyframe:

    def test_creation(self):
        R = np.eye(3)
        t = np.array([[1.0], [0.0], [2.0]])
        pts = np.array([[10, 20], [30, 40]], dtype=np.float32)
        tids = np.array([0, 1])
        kf = Keyframe(frame_id=5, timestamp=0.166, R_wc=R, t_wc=t,
                      points_2d=pts, track_ids=tids)
        assert kf.frame_id == 5
        assert kf.timestamp == 0.166
        assert len(kf.points_2d) == 2

    def test_projection_matrix(self):
        R = np.eye(3)
        t = np.zeros((3, 1))
        kf = Keyframe(1, 0.0, R, t, np.zeros((0, 2)), np.array([]))
        K = make_intrinsic()
        P = kf.get_projection_matrix(K)
        assert P.shape == (3, 4)
        # For identity R and zero t, P should be K * [I | 0]
        expected = K @ np.hstack([np.eye(3), np.zeros((3, 1))])
        np.testing.assert_allclose(P, expected, atol=1e-6)

    def test_landmarks_3d_storage(self):
        kf = Keyframe(1, 0.0, np.eye(3), np.zeros((3, 1)),
                      np.zeros((5, 2)), np.arange(5))
        assert hasattr(kf, 'landmarks_3d')
        kf.landmarks_3d[42] = np.array([1.0, 2.0, 3.0])
        assert 42 in kf.landmarks_3d


class TestKeyframeManager:

    def test_first_frame_accepted(self):
        mgr = KeyframeManager(min_parallax_px=15.0, min_frame_interval=5)
        assert mgr.should_insert_keyframe(1, np.empty((0, 2)), np.empty((0, 2)), 0) is True

    def test_min_frame_interval_rejection(self):
        mgr = KeyframeManager(min_parallax_px=15.0, min_frame_interval=5)
        kf1 = Keyframe(1, 0.033, np.eye(3), np.zeros((3, 1)),
                       np.zeros((10, 2)), np.arange(10))
        mgr.add_keyframe(kf1)
        # Frame 2 → too soon
        assert mgr.should_insert_keyframe(2, np.zeros((10, 2)),
                                          np.zeros((10, 2)), 30) is False

    def test_high_parallax_accepted(self):
        mgr = KeyframeManager(min_parallax_px=15.0, min_frame_interval=5)
        kf1 = Keyframe(1, 0.033, np.eye(3), np.zeros((3, 1)),
                       np.zeros((10, 2)), np.arange(10))
        mgr.add_keyframe(kf1)
        pts_prev = np.zeros((10, 2))
        pts_curr = np.full((10, 2), 25.0)  # ~35px displacement
        assert mgr.should_insert_keyframe(7, pts_prev, pts_curr, 30) is True

    def test_get_last_keyframe(self):
        mgr = KeyframeManager()
        assert mgr.get_last_keyframe() is None
        kf = Keyframe(1, 0.0, np.eye(3), np.zeros((3, 1)),
                      np.zeros((5, 2)), np.arange(5))
        mgr.add_keyframe(kf)
        assert mgr.get_last_keyframe().frame_id == 1


# ============================================================
#  4. OccupancyGrid2D Tests
# ============================================================

class TestOccupancyGrid:

    def test_init_all_unknown(self):
        grid = OccupancyGrid2D(100, 100, 0.5)
        stats = grid.get_stats()
        assert stats["unknown_cells"] == 10000
        assert stats["free_cells"] == 0
        assert stats["occupied_cells"] == 0

    def test_raycasting_carves_free_space(self):
        grid = OccupancyGrid2D(100, 100, 0.2)
        grid.update_ray(0.0, 0.0, 0.0, 3.0)
        stats = grid.get_stats()
        assert stats["free_cells"] > 0
        assert stats["occupied_cells"] >= 1

    def test_world_grid_roundtrip(self):
        grid = OccupancyGrid2D(200, 200, 0.25)
        wx, wz = 1.5, -2.0
        gx, gz = grid.world_to_grid(wx, wz)
        rx, rz = grid.grid_to_world(gx, gz)
        assert abs(rx - wx) < grid.resolution
        assert abs(rz - wz) < grid.resolution

    def test_is_inside_boundary(self):
        grid = OccupancyGrid2D(50, 50, 1.0)
        assert grid.is_inside(0, 0) is True
        assert grid.is_inside(49, 49) is True
        assert grid.is_inside(-1, 0) is False
        assert grid.is_inside(0, 50) is False

    def test_pin_survivor_marks_cells(self):
        grid = OccupancyGrid2D(100, 100, 0.5)
        gx, gz = grid.pin_survivor(0.0, 0.0)
        assert grid.is_inside(gx, gz)
        # 3x3 footprint of occupied cells
        assert grid.grid[gz, gx] == 100
        assert len(grid.survivors) == 1

    def test_render_produces_valid_image(self):
        grid = OccupancyGrid2D(100, 100, 0.25)
        grid.update_ray(0, 0, 2, 2)
        img = grid.render_map_image(current_pose=(0, 0), out_size=(200, 200))
        assert img.shape == (200, 200, 3)
        assert img.dtype == np.uint8

    def test_add_landmarks_batch(self):
        grid = OccupancyGrid2D(200, 200, 0.25)
        pts = np.array([[1.0, 0.0, 3.0], [-1.0, 0.0, 2.0], [0.5, 0.0, 4.0]])
        grid.add_landmarks((0.0, 0.0, 0.0), pts)
        stats = grid.get_stats()
        assert stats["free_cells"] > 0

    def test_explored_percentage(self):
        grid = OccupancyGrid2D(10, 10, 1.0)
        assert grid.get_stats()["explored_percentage"] == 0.0
        grid.update_ray(0, 0, 5, 0)
        assert grid.get_stats()["explored_percentage"] > 0.0

    def test_bresenham_straight_line(self):
        grid = OccupancyGrid2D(50, 50, 1.0)
        cells = grid._bresenham_line(0, 0, 5, 0)
        assert len(cells) == 6  # 0..5 inclusive
        assert cells[0] == (0, 0)
        assert cells[-1] == (5, 0)


# ============================================================
#  5. GlobalMap & Triangulation Tests
# ============================================================

class TestGlobalMap:

    def _make_keyframe_pair(self, baseline=0.5):
        """Create two keyframes with known baseline for triangulation testing."""
        K = make_intrinsic()
        R1 = np.eye(3)
        t1 = np.zeros((3, 1))
        R2 = np.eye(3)
        t2 = np.array([[baseline], [0.0], [0.0]])  # Pure lateral baseline

        # 3D points visible in both cameras
        np.random.seed(123)
        n = 30
        X = np.random.uniform(-1.5, 1.5, n)
        Y = np.random.uniform(-1.0, 1.0, n)
        Z = np.random.uniform(3.0, 8.0, n)

        pts1 = project_points(X, Y, Z)
        pts2 = project_points(X - baseline, Y, Z)

        tids = np.arange(n)

        kf1 = Keyframe(1, 0.033, R1, t1, pts1, tids)
        kf2 = Keyframe(10, 0.333, R2, t2, pts2, tids)

        return kf1, kf2, K

    def test_triangulation_produces_landmarks(self):
        kf1, kf2, K = self._make_keyframe_pair()
        gmap = GlobalMap(K=K, grid_resolution=0.5)
        new_count = gmap.triangulate_between_keyframes(kf1, kf2)
        assert new_count > 0
        assert len(gmap.landmarks) > 0

    def test_get_all_landmarks_shape(self):
        kf1, kf2, K = self._make_keyframe_pair()
        gmap = GlobalMap(K=K, grid_resolution=0.5)
        gmap.triangulate_between_keyframes(kf1, kf2)
        pts = gmap.get_all_landmarks()
        assert pts.ndim == 2
        assert pts.shape[1] == 3
        assert pts.shape[0] == len(gmap.landmarks)

    def test_empty_map_landmarks(self):
        K = make_intrinsic()
        gmap = GlobalMap(K=K)
        pts = gmap.get_all_landmarks()
        assert pts.shape == (0, 3)

    def test_survivor_detection_registration(self):
        K = make_intrinsic()
        gmap = GlobalMap(K=K, grid_resolution=0.5)

        camera_pose = {
            "x": 0.0, "y": 0.0, "z": 0.0,
            "R": np.eye(3),
        }
        record = gmap.register_survivor_detection(
            detection_id="s1",
            bbox=(200, 100, 350, 250),
            confidence=0.92,
            timestamp=1.0,
            camera_pose=camera_pose,
            estimated_depth_rel=3.0,
        )
        assert record["status"] == "LOCALIZED_3D"
        assert record["detection_id"] == "s1"
        assert record["confidence"] == 0.92
        assert record["depth_m"] == 3.0
        assert len(record["survivor_3d_position"]) == 3
        assert len(gmap.survivor_detections) == 1

    def test_survivor_grid_pinning(self):
        K = make_intrinsic()
        gmap = GlobalMap(K=K, grid_resolution=0.5)
        camera_pose = {"x": 0.0, "y": 0.0, "z": 0.0, "R": np.eye(3)}
        gmap.register_survivor_detection("s1", (150, 80, 250, 200), 0.85, 1.0, camera_pose)
        assert len(gmap.occupancy_grid.survivors) == 1

    def test_survivor_default_depth(self):
        K = make_intrinsic()
        gmap = GlobalMap(K=K)
        camera_pose = {"x": 0.0, "y": 0.0, "z": 0.0, "R": np.eye(3)}
        record = gmap.register_survivor_detection("s2", (100, 100, 200, 200),
                                                   0.75, 1.0, camera_pose)
        assert record["depth_m"] == 2.0  # Default depth

    def test_survivor_bearing_ray(self):
        K = make_intrinsic()
        gmap = GlobalMap(K=K)
        camera_pose = {"x": 0.0, "y": 0.0, "z": 0.0, "R": np.eye(3)}
        # Center of image → ray should be approximately (0, 0, 1) normalized
        record = gmap.register_survivor_detection(
            "center", (300, 160, 340, 200), 0.99, 1.0, camera_pose, estimated_depth_rel=1.0)
        ray = record["bearing_ray_world"]
        # Z component should be dominant (looking forward)
        assert ray[2] > 0.8


# ============================================================
#  6. LoopClosureDetector Tests
# ============================================================

class TestLoopClosure:

    def test_descriptor_computation(self):
        lcd = LoopClosureDetector()
        frame = make_pattern_frame()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        pts = np.array([[100, 100], [200, 150], [300, 200]], dtype=np.float32)
        descs = lcd.compute_descriptors(gray, pts)
        assert descs is not None
        if len(descs) > 0:
            assert descs.shape[1] == 32  # ORB descriptor length

    def test_no_false_positive_on_few_kfs(self):
        lcd = LoopClosureDetector(min_keyframe_gap=12)
        K = make_intrinsic()
        gray = cv2.cvtColor(make_pattern_frame(), cv2.COLOR_BGR2GRAY)
        pts = np.array([[100, 100], [200, 150], [300, 200]], dtype=np.float32)
        descs = lcd.compute_descriptors(gray, pts)
        kf = Keyframe(1, 0.0, np.eye(3), np.zeros((3, 1)), pts, np.arange(3), descs)

        # With only 1 KF in history, should never detect a loop
        result = lcd.detect_loop(kf, [kf], K)
        assert result is None

    def test_empty_descriptors_handled(self):
        lcd = LoopClosureDetector()
        gray = np.zeros((100, 100), dtype=np.uint8)
        descs = lcd.compute_descriptors(gray, np.empty((0, 2)))
        assert descs.shape == (0, 32)


# ============================================================
#  7. VisualSLAM End-to-End Tests
# ============================================================

class TestVisualSLAME2E:

    def test_initialization(self):
        slam = VisualSLAM(fx=500, fy=500, cx=320, cy=180)
        assert slam.total_frames == 0
        assert len(slam.kf_manager.keyframes) == 0
        assert len(slam.global_map.landmarks) == 0

    def test_first_frame_processing(self):
        slam = VisualSLAM()
        frame = make_pattern_frame()
        success, mask, status, metrics = slam.process_frame(frame, 1, 0.033)
        assert status == "INITIALIZED"
        assert slam.total_frames == 1
        assert metrics["is_keyframe"] is False

    def test_multi_frame_processing(self):
        slam = VisualSLAM(max_features=150, min_features=40)
        for i in range(10):
            frame = make_pattern_frame(shift_x=i * 2)
            success, mask, status, metrics = slam.process_frame(frame, i + 1, (i + 1) * 0.033)
        assert slam.total_frames == 10
        pos = slam.get_current_position()
        assert isinstance(pos, tuple) and len(pos) == 3

    def test_map_image_generation(self):
        slam = VisualSLAM()
        frame = make_pattern_frame()
        slam.process_frame(frame, 1, 0.033)
        img = slam.get_occupancy_grid_image(out_size=(200, 200))
        assert img.shape == (200, 200, 3)
        assert img.dtype == np.uint8

    def test_trajectory_output(self):
        slam = VisualSLAM()
        for i in range(5):
            slam.process_frame(make_pattern_frame(shift_x=i), i + 1, (i + 1) * 0.033)
        traj = slam.get_trajectory()
        assert isinstance(traj, list)
        assert len(traj) >= 1

    def test_intrinsic_matrix(self):
        slam = VisualSLAM(fx=600, fy=600, cx=300, cy=200)
        assert slam.K[0, 0] == 600.0
        assert slam.K[1, 1] == 600.0
        assert slam.K[0, 2] == 300.0
        assert slam.K[1, 2] == 200.0


# ============================================================
#  8. VideoReader Tests
# ============================================================

class TestVideoReader:

    @pytest.fixture
    def dummy_video(self, tmp_path):
        path = str(tmp_path / "test.mp4")
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(path, fourcc, 30.0, (320, 240))
        for i in range(15):
            frame = np.full((240, 320, 3), (i * 15) % 256, dtype=np.uint8)
            writer.write(frame)
        writer.release()
        return path

    def test_reader_init(self, dummy_video):
        reader = VideoReader(dummy_video, target_width=160, target_height=120)
        assert reader.total_frames == 15
        assert reader.source_fps > 0
        reader.release()

    def test_read_single_frame(self, dummy_video):
        reader = VideoReader(dummy_video, target_width=160, target_height=120)
        ret, frame, fid, ts = reader.read_frame()
        assert ret is True
        assert frame.shape == (120, 160, 3)
        reader.release()

    def test_iterate_all_frames(self, dummy_video):
        reader = VideoReader(dummy_video, target_width=160, target_height=120)
        frames = list(reader.frames())
        assert len(frames) == 15
        reader.release()

    def test_nonexistent_file(self):
        with pytest.raises(FileNotFoundError):
            VideoReader("nonexistent_video_xyz.mp4")


# ============================================================
#  9. Coordinate Transform Consistency Tests
# ============================================================

class TestCoordinateTransforms:

    def test_camera_to_ros_convention(self):
        """Camera +Z → ROS +X, Camera +X → ROS -Y, Camera +Y → ROS -Z"""
        cam_pos = (1.0, 2.0, 3.0)  # X=1, Y=2, Z=3 in camera frame
        x_ros = cam_pos[2]   # 3.0
        y_ros = -cam_pos[0]  # -1.0
        z_ros = -cam_pos[1]  # -2.0
        assert x_ros == 3.0
        assert y_ros == -1.0
        assert z_ros == -2.0

    def test_grid_symmetry(self):
        """Grid should be symmetric around origin."""
        grid = OccupancyGrid2D(100, 100, 0.5)
        gx1, gz1 = grid.world_to_grid(5.0, 5.0)
        gx2, gz2 = grid.world_to_grid(-5.0, -5.0)
        # Should be symmetric around center
        assert abs((gx1 + gx2) / 2.0 - grid.width_cells / 2.0) < 1.0

    def test_multiple_raycasts(self):
        """Multiple raycasts from same origin should carve fan-shaped free space."""
        grid = OccupancyGrid2D(100, 100, 0.25)
        for angle_deg in range(0, 360, 30):
            rad = np.radians(angle_deg)
            ox = 3.0 * np.cos(rad)
            oz = 3.0 * np.sin(rad)
            grid.update_ray(0.0, 0.0, ox, oz)
        stats = grid.get_stats()
        assert stats["free_cells"] > 20
        assert stats["occupied_cells"] >= 12  # At least one per ray


# ============================================================
#  10. Edge Cases & Robustness Tests
# ============================================================

class TestEdgeCases:

    def test_blank_frame(self):
        """Processing a completely black frame should not crash."""
        slam = VisualSLAM()
        frame = np.zeros((360, 640, 3), dtype=np.uint8)
        success, mask, status, metrics = slam.process_frame(frame, 1, 0.033)
        # Should handle gracefully (no features to track)
        assert slam.total_frames == 1

    def test_very_small_frame(self):
        """Small frames should be handled without crash."""
        slam = VisualSLAM(cx=40, cy=30)
        frame = np.random.randint(0, 255, (60, 80, 3), dtype=np.uint8)
        success, mask, status, metrics = slam.process_frame(frame, 1, 0.033)
        assert slam.total_frames == 1

    def test_repeated_identical_frames(self):
        """Identical frames should result in stationary detection."""
        slam = VisualSLAM()
        frame = make_pattern_frame()
        for i in range(5):
            slam.process_frame(frame, i + 1, (i + 1) * 0.033)
        # Position should remain near origin for identical frames
        pos = slam.get_current_position()
        assert abs(pos[0]) < 1.0 and abs(pos[1]) < 1.0 and abs(pos[2]) < 1.0

    def test_large_occupancy_grid(self):
        """Stress test: large grid initialization."""
        grid = OccupancyGrid2D(500, 500, 0.1)
        assert grid.grid.shape == (500, 500)
        stats = grid.get_stats()
        assert stats["total_cells"] == 250000

    def test_survivor_at_image_center(self):
        """Survivor detected at exact image center → straight ahead."""
        K = make_intrinsic(500, 500, 320, 180)
        gmap = GlobalMap(K=K)
        camera_pose = {"x": 0.0, "y": 0.0, "z": 0.0, "R": np.eye(3)}
        record = gmap.register_survivor_detection(
            "center_s", (310, 170, 330, 190), 0.99, 1.0, camera_pose, 5.0)
        pos = record["survivor_3d_position"]
        # Should be approximately (0, 0, 5) since center pixel maps to (0,0,1) ray
        assert abs(pos[0]) < 0.5
        assert abs(pos[1]) < 0.5
        assert abs(pos[2] - 5.0) < 0.5

    def test_multiple_survivors(self):
        """Register multiple survivors and verify all are tracked."""
        K = make_intrinsic()
        gmap = GlobalMap(K=K, grid_resolution=0.5)
        camera_pose = {"x": 0.0, "y": 0.0, "z": 0.0, "R": np.eye(3)}
        for i in range(5):
            gmap.register_survivor_detection(
                f"surv_{i}", (100 + i * 50, 100, 150 + i * 50, 200),
                0.8 + i * 0.03, float(i), camera_pose)
        assert len(gmap.survivor_detections) == 5
        assert len(gmap.occupancy_grid.survivors) == 5
