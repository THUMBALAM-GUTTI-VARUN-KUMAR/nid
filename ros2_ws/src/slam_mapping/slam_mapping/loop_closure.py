"""Visual Loop Closure Detection for NIDAR AirMouse.

Detects loop closures when the drone revisits a previously mapped area using
ORB visual descriptor matching and RANSAC geometric verification.
"""

from typing import List, Optional, Tuple, Dict, Any
import numpy as np
import cv2

from slam_mapping.keyframe import Keyframe


class LoopClosureDetector:
    """Lightweight visual loop closure detector with RANSAC verification."""

    def __init__(
        self,
        min_inlier_matches: int = 25,
        min_keyframe_gap: int = 12,
        hamming_threshold: int = 45,
    ):
        """Initialize Loop Closure Detector.

        Args:
            min_inlier_matches: Minimum geometric RANSAC inliers to confirm loop.
            min_keyframe_gap: Minimum keyframe index difference (avoids recent neighbors).
            hamming_threshold: Maximum ORB descriptor Hamming distance for a valid match.
        """
        self.min_inlier_matches = min_inlier_matches
        self.min_keyframe_gap = min_keyframe_gap
        self.hamming_threshold = hamming_threshold

        # Fast ORB extractor
        self.orb = cv2.ORB_create(nfeatures=250)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)

        self.detected_loops: List[Dict[str, Any]] = []

    def compute_descriptors(self, frame_gray: np.ndarray, points_2d: np.ndarray) -> np.ndarray:
        """Compute ORB descriptors at tracked keypoint coordinates."""
        if len(points_2d) == 0:
            return np.empty((0, 32), dtype=np.uint8)

        kps = [cv2.KeyPoint(x=float(pt[0]), y=float(pt[1]), size=15) for pt in points_2d]
        _, descs = self.orb.compute(frame_gray, kps)
        return descs if descs is not None else np.empty((0, 32), dtype=np.uint8)

    def detect_loop(
        self,
        current_kf: Keyframe,
        history_kfs: List[Keyframe],
        K: np.ndarray,
    ) -> Optional[Tuple[Keyframe, np.ndarray, np.ndarray]]:
        """Search history keyframes for a verified loop closure.

        Returns:
            Tuple of (matched_history_kf, R_rel, t_rel) if loop confirmed, else None.
        """
        if current_kf.descriptors is None or len(current_kf.descriptors) < self.min_inlier_matches:
            return None

        # Compare against past keyframes outside the temporal exclusion window
        num_kfs = len(history_kfs)
        candidate_end = num_kfs - self.min_keyframe_gap

        if candidate_end <= 0:
            return None

        best_candidate: Optional[Keyframe] = None
        best_inliers = 0
        best_R = np.eye(3)
        best_t = np.zeros((3, 1))

        for cand_kf in history_kfs[:candidate_end]:
            if cand_kf.descriptors is None or len(cand_kf.descriptors) < self.min_inlier_matches:
                continue

            # 1. Match ORB descriptors with Hamming distance
            matches = self.matcher.match(current_kf.descriptors, cand_kf.descriptors)
            good_matches = [m for m in matches if m.distance < self.hamming_threshold]

            if len(good_matches) < self.min_inlier_matches:
                continue

            pts_curr = np.array([current_kf.points_2d[m.queryIdx] for m in good_matches], dtype=np.float32)
            pts_cand = np.array([cand_kf.points_2d[m.trainIdx] for m in good_matches], dtype=np.float32)

            # 2. Geometric Verification with RANSAC Essential Matrix
            E, mask = cv2.findEssentialMat(pts_curr, pts_cand, K, method=cv2.RANSAC, prob=0.999, threshold=2.0)
            if E is None or mask is None:
                continue

            inliers = int(np.sum(mask == 1))
            if inliers > self.min_inlier_matches and inliers > best_inliers:
                _, R_rel, t_rel, _ = cv2.recoverPose(E, pts_curr, pts_cand, K, mask=mask)
                best_inliers = inliers
                best_candidate = cand_kf
                best_R = R_rel
                best_t = t_rel

        if best_candidate is not None:
            loop_record = {
                "current_kf_id": current_kf.frame_id,
                "matched_kf_id": best_candidate.frame_id,
                "inliers": best_inliers,
                "timestamp": current_kf.timestamp,
            }
            self.detected_loops.append(loop_record)
            return best_candidate, best_R, best_t

        return None
