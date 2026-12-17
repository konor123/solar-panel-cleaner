"""Camera calibration checks and a single inverse map for a panel-aligned ROI."""

from dataclasses import dataclass
import math

import numpy as np

from .masks import check_sampling


@dataclass(frozen=True)
class CalibrationErrors:
    p95_mm: float
    maximum_mm: float

    @property
    def accepted(self):
        return self.p95_mm <= 5 and self.maximum_mm <= 10


def holdout_errors(training_ids, residuals_by_image_mm):
    """Pool measured (dx, dy) residuals from independent holdout images."""
    training = set(training_ids)
    if len(training) < 30 or len(residuals_by_image_mm) < 10:
        raise ValueError("need 30 distinct training and 10 distinct holdout images")
    if training.intersection(residuals_by_image_mm):
        raise ValueError("training image in holdout")
    errors = []
    for residuals in residuals_by_image_mm.values():
        pairs = np.asarray(residuals, dtype=float)
        if (pairs.ndim != 2 or not pairs.size or pairs.shape[1] != 2
                or not np.isfinite(pairs).all()):
            raise ValueError("expected finite nonempty (dx, dy) residuals per image")
        errors.extend(np.hypot(pairs[:, 0], pairs[:, 1]))
    errors.sort()
    return CalibrationErrors(float(errors[math.ceil(.95 * len(errors)) - 1]), float(errors[-1]))


@dataclass(frozen=True)
class PanelMap:
    source_shape: tuple[int, int]
    metres_per_pixel: float
    u: np.ndarray
    v: np.ndarray

    def remap(self, gray, mask):
        """Bilinear sampling requires all four contributing pixels to be usable."""
        if (gray.shape != self.source_shape or gray.dtype != np.uint8
                or mask.shape != gray.shape or mask.dtype != np.bool_):
            raise ValueError("camera resolution or mask mismatch")
        h, w = gray.shape
        inside = (self.u >= 0) & (self.u < w - 1) & (self.v >= 0) & (self.v < h - 1)
        u, v = np.where(inside, self.u, 0), np.where(inside, self.v, 0)
        x, y = u.astype(int), v.astype(int)
        a, b = u - x, v - y
        valid = inside & mask[y, x] & mask[y, x+1] & mask[y+1, x] & mask[y+1, x+1]
        top = gray[y, x] * (1 - a) + gray[y, x+1] * a
        bottom = gray[y+1, x] * (1 - a) + gray[y+1, x+1] * a
        image = np.where(valid, top * (1 - b) + bottom * b, 0)
        return np.rint(image).astype(np.uint8), valid


def build_map(source_shape, roi_shape, width_m, pixel_to_ray, intrinsics, distortion):
    """Map rectified ROI pixels directly to distorted source pixels.

    pixel_to_ray maps (column, row, 1) to forward camera rays. Intrinsics are
    (fx, fy, cx, cy) and distortion is (k1, k2, p1, p2, k3).
    """
    if (len(source_shape) != 2 or len(roi_shape) != 2
            or any(type(n) is not int or n < 2 for n in (*source_shape, *roi_shape))):
        raise ValueError("expected (height, width) image shapes")
    scale = check_sampling(roi_shape[1], width_m)
    h = np.asarray(pixel_to_ray, dtype=float)
    if h.shape != (3, 3) or not np.isfinite(h).all() or np.linalg.matrix_rank(h) < 3:
        raise ValueError("invalid panel homography")
    fx, fy, cx, cy = intrinsics
    k1, k2, p1, p2, k3 = distortion
    if fx <= 0 or fy <= 0 or not all(map(math.isfinite, (*intrinsics, *distortion))):
        raise ValueError("invalid camera model")
    row, col = np.indices(roi_shape)
    rays = h @ np.stack((col.ravel(), row.ravel(), np.ones(col.size)))
    if (rays[2] <= 0).any():
        raise ValueError("ROI crosses camera horizon")
    x, y = rays[:2] / rays[2]
    r2 = x*x + y*y
    radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
    u = fx * (x * radial + 2*p1*x*y + p2*(r2 + 2*x*x)) + cx
    v = fy * (y * radial + 2*p2*x*y + p1*(r2 + 2*y*y)) + cy
    if not (np.isfinite(u).all() and np.isfinite(v).all()):
        raise ValueError("invalid projection")
    return PanelMap(tuple(source_shape), scale, u.reshape(roi_shape), v.reshape(roi_shape))
