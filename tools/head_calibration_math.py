"""A3 ArUco grid detection and geometry for the EX001 head cameras."""

from collections import Counter
from dataclasses import dataclass, field
from functools import partial

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation


RECTIFIED_HORIZONTAL_FOV_DEG = 100.0


class BoardDetector:
    columns, rows = 4, 6
    dictionary_name = "DICT_5X5_100"
    marker_m = 0.050
    gap_m = 0.015
    pitch_m = marker_m + gap_m

    def __init__(self):
        # IDs run left to right, then top to bottom. Point 4*ID + k follows
        # the marker's decoded corner order (top left, clockwise on the print).
        m = self.marker_m
        self.points = np.array([
            (col * self.pitch_m + dx, row * self.pitch_m + dy, 0.0)
            for row in range(self.rows)
            for col in range(self.columns)
            for dx, dy in ((0, 0), (m, 0), (m, m), (0, m))
        ], dtype=np.float64)

        aruco = cv2.aruco
        dictionary = aruco.getPredefinedDictionary(getattr(aruco, self.dictionary_name))
        detector = getattr(aruco, "ArucoDetector", None)
        params = aruco.DetectorParameters() if detector else aruco.DetectorParameters_create()
        params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 3
        if detector:
            self._detect_markers = detector(dictionary, params).detectMarkers
        else:
            self._detect_markers = partial(
                aruco.detectMarkers, dictionary=dictionary, parameters=params
            )

    def detect(self, image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        corners, ids, _ = self._detect_markers(gray)
        if ids is None:
            return {}
        marker_ids = ids.ravel().tolist()
        counts = Counter(marker_ids)
        return {
            4 * marker_id + k: point
            for marker_id, marker in zip(marker_ids, corners)
            if 0 <= marker_id < self.columns * self.rows and counts[marker_id] == 1
            for k, point in enumerate(marker.reshape(4, 2).astype(np.float64))
        }


def shared_ids(*observations):
    return sorted(set(observations[0]).intersection(*observations[1:]))


@dataclass
class Samples:
    min_corners: int
    stereo: list = field(default_factory=list)
    triples: list = field(default_factory=list)
    triple_skews_s: list = field(default_factory=list)

    def usable(self, ids, observations):
        if len(ids) < self.min_corners:
            return False
        # Require shared markers in at least two rows and two columns.
        rows, cols = np.divmod(np.asarray(ids) // 4, BoardDetector.columns)
        if np.ptp(rows) == 0 or np.ptp(cols) == 0:
            return False
        return all(
            cv2.contourArea(cv2.convexHull(np.float32([obs[i] for i in ids]))) >= 400
            for obs in observations
        )

    def repeated(self, views, previous):
        for prior in previous:
            for new, old in zip(views, prior):
                ids = shared_ids(new, old)
                if len(ids) < self.min_corners:
                    break
                displacement = np.array([new[i] - old[i] for i in ids])
                if np.sqrt(np.mean(np.sum(displacement**2, axis=1))) >= 12:
                    break
            else:
                return True
        return False

    def add(self, views, rgb_skew_s):
        left, right, rgb = views
        pair = (left, right)
        if not self.usable(shared_ids(*pair), pair):
            return False, "Need more shared L/R corners (or move closer)"
        triple_ok = rgb_skew_s is not None and self.usable(shared_ids(*views), views)
        novel_triple = triple_ok and not self.repeated(views, self.triples)
        if self.repeated(pair, self.stereo) and not novel_triple:
            return False, "Similar pose. Move or tilt the board"
        self.stereo.append(pair)
        if novel_triple:
            self.triples.append(views)
            self.triple_skews_s.append(rgb_skew_s)
            return True, "Accepted L/R + RGB"
        if rgb_skew_s is None:
            return True, "Accepted L/R only (RGB frame timing)"
        return True, "Accepted L/R only (shared RGB corners or repeated RGB pose)"


@dataclass
class Lens:
    matrix: np.ndarray
    distortion: np.ndarray
    size: tuple
    model: str

    def project(self, points):
        points = np.asarray(points, np.float64).reshape(-1, 1, 3)
        project = cv2.fisheye.projectPoints if self.model == "equidistant" else cv2.projectPoints
        pixels, _ = project(points, np.zeros(3), np.zeros(3), self.matrix, self.distortion)
        return pixels.reshape(-1, 2)

    def undistort(self, pixels, **kwargs):
        undistort = (
            cv2.fisheye.undistortPoints if self.model == "equidistant" else cv2.undistortPoints
        )
        pixels = np.asarray(pixels, np.float64).reshape(-1, 1, 2)
        return undistort(pixels, self.matrix, self.distortion, **kwargs).reshape(-1, 2)

    def parameters(self):
        return {
            "image_width": self.size[0],
            "image_height": self.size[1],
            "distortion_model": self.model,
            "camera_matrix": self.matrix.tolist(),
            "distortion_coefficients": self.distortion.ravel().tolist(),
        }


def fit_fisheye(points, views, size):
    ids = [sorted(view) for view in views]
    objects = [points[index].reshape(-1, 1, 3) for index in ids]
    pixels = [
        np.array([view[i] for i in index]).reshape(-1, 1, 2)
        for view, index in zip(views, ids)
    ]
    focal_guess = min(size) / 2
    width, height = size
    matrix = np.array([[focal_guess, 0, width / 2], [0, focal_guess, height / 2], [0, 0, 1]])
    flags = (
        cv2.fisheye.CALIB_USE_INTRINSIC_GUESS
        | cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC
        | cv2.fisheye.CALIB_FIX_SKEW
    )
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 100, 1e-8)
    rms, matrix, distortion, _, _ = cv2.fisheye.calibrate(
        objects, pixels, size, matrix, np.zeros(4), flags=flags, criteria=criteria
    )
    if (
        not np.isfinite(rms)
        or not np.isfinite(matrix).all()
        or not np.isfinite(distortion).all()
        or not (0.15 * height < min(matrix[0, 0], matrix[1, 1]) < 2 * width)
        or not (0.15 * width < matrix[0, 2] < 0.85 * width)
        or not (0.15 * height < matrix[1, 2] < 0.85 * height)
    ):
        raise ValueError("Unstable fisheye intrinsics. Add tilted views near the image edges")
    return Lens(matrix, distortion, size, "equidistant"), float(rms)


def board_pose(points, pixels, lens):
    ok, rotation, translation = cv2.solvePnP(
        points, lens.undistort(pixels), np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE
    )
    if not ok or translation[2, 0] <= 0:
        raise ValueError("Could not initialize a board pose. Add well-spread tilted views")
    return cv2.Rodrigues(rotation)[0], translation.ravel()


def fit_transform(points, observations, lenses, fixed):
    """Fit the last camera w.r.t. left while refining each board pose in all cameras."""
    data = []
    pose_seeds = []
    transform_seeds = []
    for views in observations:
        ids = shared_ids(*views)
        objects = points[ids]
        pixels = [np.array([view[i] for i in ids]) for view in views]
        data.append((objects, pixels))
        left_r, left_t = board_pose(objects, pixels[0], lenses[0])
        target_r, target_t = board_pose(objects, pixels[-1], lenses[-1])
        seed_r = target_r @ left_r.T
        transform_seeds.append((seed_r, target_t - seed_r @ left_t))
        pose_seeds.append(np.r_[Rotation.from_matrix(left_r).as_rotvec(), left_t])

    rig_r, rig_t = zip(*transform_seeds)
    initial = np.r_[
        Rotation.from_matrix(rig_r).mean().as_rotvec(),
        np.median(rig_t, axis=0),
        np.concatenate(pose_seeds),
    ]

    def residuals(parameters):
        rig_rotation = Rotation.from_rotvec(parameters[:3]).as_matrix()
        rig_translation = parameters[3:6]
        poses = parameters[6:].reshape(-1, 6)
        rotations = Rotation.from_rotvec(poses[:, :3]).as_matrix()
        errors = []
        for (objects, pixels), rotation, pose in zip(data, rotations, poses):
            in_left = objects @ rotation.T + pose[3:]
            clouds = [in_left]
            clouds.extend(in_left @ r.T + t for r, t in fixed)
            clouds.append(in_left @ rig_rotation.T + rig_translation)
            errors.extend(lens.project(cloud) - xy for lens, cloud, xy in zip(lenses, clouds, pixels))
        return np.concatenate(errors).ravel()

    row_count = sum(2 * len(objects) * len(lenses) for objects, _ in data)
    sparsity = lil_matrix((row_count, initial.size), dtype=np.int8)
    offset = 0
    for index, (objects, _) in enumerate(data):
        camera_rows = 2 * len(objects)
        end = offset + camera_rows * len(lenses)
        sparsity[offset:end, 6 + index * 6 : 12 + index * 6] = 1
        sparsity[end - camera_rows : end, :6] = 1
        offset = end

    result = least_squares(
        residuals, initial, jac_sparsity=sparsity.tocsr(),
        x_scale="jac", loss="soft_l1", f_scale=1.0, ftol=1e-6, max_nfev=200,
    )
    if not result.success or not np.isfinite(result.x).all() or not np.isfinite(result.fun).all():
        raise ValueError("Extrinsic fit did not converge. Add more varied board poses")
    rotation = Rotation.from_rotvec(result.x[:3]).as_matrix()
    translation = result.x[3:6]
    point_errors = np.linalg.norm(result.fun.reshape(-1, 2), axis=1)
    return rotation, translation, float(np.sqrt(np.mean(point_errors**2)))


def transform(rotation, translation):
    homogeneous = np.eye(4)
    homogeneous[:3, :3] = rotation
    homogeneous[:3, 3] = translation
    return {
        "rotation": rotation.tolist(),
        "translation_m": translation.tolist(),
        "matrix_4x4": homogeneous.tolist(),
    }


def stereo_rectification(size, right_r, right_t):
    # The fisheye covers rays near 90 degrees off axis. Estimating a pinhole
    # from its image boundary can collapse the focal length toward zero.
    width, height = size
    focal = width / (2 * np.tan(np.deg2rad(RECTIFIED_HORIZONTAL_FOV_DEG / 2)))
    virtual_matrix = np.array(
        [[focal, 0, (width - 1) / 2], [0, focal, (height - 1) / 2], [0, 0, 1]]
    )
    r_left, r_right, p_left, p_right, q, _, _ = cv2.stereoRectify(
        virtual_matrix, None, virtual_matrix, None, size,
        right_r, right_t, flags=cv2.CALIB_ZERO_DISPARITY, alpha=-1,
    )
    if p_right[0, 3] >= 0 or abs(p_right[1, 3]) >= abs(p_right[0, 3]):
        raise ValueError("Expected horizontal left-to-right stereo. Check the input eye order")
    if not all(np.isfinite(value).all() for value in (r_left, r_right, p_left, p_right, q)):
        raise ValueError("Non-finite stereo rectification")
    return r_left, r_right, p_left, p_right, q


def rectification_parameters(size, r_left, r_right, p_left, p_right, q):
    return {
        "image_size": list(size),
        "horizontal_fov_deg": RECTIFIED_HORIZONTAL_FOV_DEG,
        "R_left": r_left.tolist(),
        "R_right": r_right.tolist(),
        "P_left": p_left.tolist(),
        "P_right": p_right.tolist(),
        "Q": q.tolist(),
    }


def solve_calibration(board, samples, size, rgb):
    left_views, right_views = zip(*samples.stereo)
    left, left_rms = fit_fisheye(board.points, left_views, size)
    right, right_rms = fit_fisheye(board.points, right_views, size)
    right_r, right_t, stereo_rms = fit_transform(
        board.points, samples.stereo, (left, right), ()
    )
    rgb_r, rgb_t, rgb_rms = fit_transform(
        board.points, samples.triples, (left, right, rgb), ((right_r, right_t),)
    )
    r_left, r_right, p_left, p_right, q = stereo_rectification(size, right_r, right_t)
    vertical_errors = []
    for a, b in samples.stereo:
        ids = shared_ids(a, b)
        a_rect = left.undistort([a[i] for i in ids], R=r_left, P=p_left)
        b_rect = right.undistort([b[i] for i in ids], R=r_right, P=p_right)
        inside = ((0 <= a_rect) & (a_rect < size) & (0 <= b_rect) & (b_rect < size)).all(axis=1)
        vertical_errors.extend(abs(a_rect[inside, 1] - b_rect[inside, 1]))
    if len(vertical_errors) < 60:
        raise ValueError("Too few check points inside the rectified view. Add central board poses")
    median, p95 = np.percentile(vertical_errors, [50, 95])
    baseline = np.linalg.norm(right_t)
    if not np.isfinite([median, p95]).all() or baseline <= 0.001:
        raise ValueError("Invalid rectification or baseline. Add more varied board poses")
    quality = {
        "left_intrinsics_rms_px": left_rms,
        "right_intrinsics_rms_px": right_rms,
        "stereo_rms_px": stereo_rms,
        "rgb_rms_px": rgb_rms,
        "stereo_rectified_vertical_median_px": float(median),
        "stereo_rectified_vertical_p95_px": float(p95),
        "stereo_rectified_check_points": len(vertical_errors),
        "triple_max_estimated_capture_skew_ms": max(map(abs, samples.triple_skews_s)) * 1000,
    }
    if max(left_rms, right_rms, stereo_rms, rgb_rms) > 2.0 or p95 > 3.0:
        raise ValueError(
            f"Fit error too high (stereo {stereo_rms:.2f}px, RGB rig {rgb_rms:.2f}px, "
            f"rectified p95 {p95:.2f}px). Remove blurred/moving samples or add varied poses"
        )
    return {
        "format_version": 1,
        "length_unit": "m",
        "optical_axes": "x right, y down, z forward",
        "extrinsic_convention": "p_target = rotation @ p_source + translation_m",
        "board": {
            # Preserve the YAML keys. One grid cell spans one marker pitch.
            "squares_x": board.columns,
            "squares_y": board.rows,
            "square_length_m": board.pitch_m,
            "marker_length_m": board.marker_m,
            "dictionary": board.dictionary_name,
        },
        "samples": {"stereo": len(samples.stereo), "triple": len(samples.triples)},
        "cameras": {
            "left": left.parameters(), "right": right.parameters(), "rgb": rgb.parameters()
        },
        "baseline_m": float(baseline),
        "extrinsics": {
            "right_from_left": transform(right_r, right_t),
            "rgb_from_left": transform(rgb_r, rgb_t),
            "rgb_from_right": transform(rgb_r @ right_r.T, rgb_t - rgb_r @ right_r.T @ right_t),
            "rgb_from_rectified_left": transform(rgb_r @ r_left.T, rgb_t),
        },
        "rectification": rectification_parameters(size, r_left, r_right, p_left, p_right, q),
        "quality": quality,
    }
