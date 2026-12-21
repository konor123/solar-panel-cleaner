"""Seam-guarded real-time vision lane tracker and controller for vertical cleaning."""

from __future__ import annotations

import csv
import json
import math
import shutil
import statistics
import subprocess
import tempfile
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover - optional on lightweight hosts without OpenCV
    cv2 = None  # type: ignore

if cv2 is not None:
    from spc_localization.grid_phase import transverse_phase

from spc_localization.travel import PITCH_MM

STRIP_CANDIDATE_HALF_WIDTHS_MM = (168, 160, 152, 144, 136)
ACTIVE_CORRIDOR_HALF_WIDTH_MM = 105.0


@dataclass(frozen=True)
class LaneObservation:
    """Single-camera seam-guarded local grid observation."""

    camera: str
    valid: bool
    seam_detected: bool
    reason: str | None
    support: int
    offset_mm: float | None
    angle_deg: float | None
    cell_mid_mm: float | None
    timestamp_s: float
    processing_ms: float
    phase_mm: float | None = None


@dataclass(frozen=True)
class VisionControlDecision:
    """Closed-loop heading trim decision produced from live camera observations."""

    active: bool
    mode: str
    camera: str | None
    valid: bool
    seam_hold: bool
    reason: str | None
    trim_deg: float
    raw_trim_deg: float
    angle_err_deg: float | None
    lat_err_mm: float | None
    age_ms: float | None


def load_grid_marks(path: Path | str, camera: str, frame: int = 1) -> np.ndarray:
    """Load marked pixel corners for consecutive 160 mm panel rows from CSV."""
    csv_path = Path(path)
    marks: dict[tuple[int, int], tuple[float, float]] = {}
    with csv_path.open(newline="", encoding="utf-8-sig") as handle:
        for row in csv.DictReader(handle):
            if row.get("camera") != camera or int(row.get("frame", -1)) != frame:
                continue
            key = (int(row["row_index"]), int(row["boundary_index"]))
            if key in marks:
                raise ValueError(f"duplicate reference corner {key} for {camera} frame {frame}")
            marks[key] = (float(row["u_px"]), float(row["v_px"]))
    count = len(marks) // 2
    expected = {(r, c) for r in range(count) for c in (0, 1)}
    if count < 3 or set(marks) != expected:
        raise ValueError("expected both boundaries of at least three consecutive grid rows")
    return np.array([marks[k] for k in sorted(marks)], dtype=np.float64).reshape(count, 2, 2)


def _normalize_points(pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    mean = pts.mean(axis=0)
    shifted = pts - mean
    rms = float(np.sqrt(np.mean(np.sum(shifted * shifted, axis=1))))
    scale = math.sqrt(2.0) / rms if rms > 1e-12 else 1.0
    T = np.array(
        [
            [scale, 0.0, -scale * mean[0]],
            [0.0, scale, -scale * mean[1]],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    normed = shifted * scale
    return normed, T


def _compute_homography(src_pts: np.ndarray, dst_pts: np.ndarray) -> np.ndarray:
    """Compute 3x3 planar homography mapping *src_pts* (N, 2) -> *dst_pts* (N, 2)."""
    src = np.asarray(src_pts, dtype=np.float64).reshape(-1, 2)
    dst = np.asarray(dst_pts, dtype=np.float64).reshape(-1, 2)
    if src.shape[0] < 4 or src.shape != dst.shape:
        raise ValueError("expected >= 4 matching 2D points for homography")
    if cv2 is not None:
        H, _ = cv2.findHomography(src, dst)
        if H is None:
            raise ValueError("degenerate homography")
        return np.asarray(H, dtype=np.float64)

    s_norm, T_src = _normalize_points(src)
    d_norm, T_dst = _normalize_points(dst)
    n = src.shape[0]
    A = np.zeros((2 * n, 9), dtype=np.float64)
    for i in range(n):
        x, y = s_norm[i]
        u, v = d_norm[i]
        A[2 * i] = [-x, -y, -1.0, 0.0, 0.0, 0.0, u * x, u * y, u]
        A[2 * i + 1] = [0.0, 0.0, 0.0, -x, -y, -1.0, v * x, v * y, v]
    _, _, vt = np.linalg.svd(A)
    H_norm = vt[-1].reshape(3, 3)
    H = np.linalg.inv(T_dst) @ H_norm @ T_src
    if abs(H[2, 2]) < 1e-12:
        raise ValueError("degenerate homography")
    return H / H[2, 2]


def _project_points(xy: np.ndarray, H: np.ndarray) -> np.ndarray:
    """Project (..., 2) coordinates through 3x3 homography *H*."""
    arr = np.asarray(xy, dtype=np.float64)
    x = arr[..., 0]
    y = arr[..., 1]
    w = H[2, 0] * x + H[2, 1] * y + H[2, 2]
    u = (H[0, 0] * x + H[0, 1] * y + H[0, 2]) / w
    v = (H[1, 0] * x + H[1, 1] * y + H[1, 2]) / w
    return np.stack([u, v], axis=-1)


def _remap_bilinear(gray: np.ndarray, map_u: np.ndarray, map_v: np.ndarray) -> np.ndarray:
    """Sample single-channel uint8 *gray* at subpixel float maps (*map_u*, *map_v*)."""
    if cv2 is not None:
        return cv2.remap(gray, map_u, map_v, cv2.INTER_LINEAR)

    h, w = gray.shape
    u = np.clip(map_u.astype(np.float64), 0.0, max(0.0, w - 1.0 - 1e-6))
    v = np.clip(map_v.astype(np.float64), 0.0, max(0.0, h - 1.0 - 1e-6))
    x0 = np.floor(u).astype(np.intp)
    y0 = np.floor(v).astype(np.intp)
    x1 = np.minimum(x0 + 1, w - 1)
    y1 = np.minimum(y0 + 1, h - 1)
    fx = u - x0
    fy = v - y0
    g = gray.astype(np.float64)
    top = g[y0, x0] * (1.0 - fx) + g[y0, x1] * fx
    bot = g[y1, x0] * (1.0 - fx) + g[y1, x1] * fx
    out = top * (1.0 - fy) + bot * fy
    return np.clip(np.rint(out), 0.0, 255.0).astype(np.uint8)


def _morph_close_horizontal(mask: np.ndarray, radius: int) -> np.ndarray:
    """1D horizontal binary closing to bridge narrow inter-bezel gaps cleanly."""
    if radius <= 0:
        return mask
    _, width = mask.shape
    pad_d = np.pad(mask, ((0, 0), (radius, radius)), mode="constant", constant_values=False)
    dilated = np.zeros_like(mask, dtype=bool)
    for k in range(2 * radius + 1):
        dilated |= pad_d[:, k : k + width]
    pad_e = np.pad(dilated, ((0, 0), (radius, radius)), mode="constant", constant_values=False)
    closed = np.ones_like(mask, dtype=bool)
    for k in range(2 * radius + 1):
        closed &= pad_e[:, k : k + width]
    return closed


class SeamGuardedLaneDetector:
    """Wide-strip full-phase lane tracker that detects and holds off on panel seams."""

    def __init__(self, camera: str, marks: np.ndarray, shape: tuple[int, int] = (720, 1280)) -> None:
        self.camera = str(camera)
        h, w = int(shape[0]), int(shape[1])
        self.shape = (h, w)
        marks_arr = np.asarray(marks, dtype=np.float64)
        if len(marks_arr.shape) != 3 or marks_arr.shape[1:] != (2, 2) or len(marks_arr) < 3:
            raise ValueError("expected at least three paired grid rows")
        rows = len(marks_arr)
        if (
            not np.isfinite(marks_arr).all()
            or (marks_arr < 0).any()
            or (marks_arr >= [w, h]).any()
            or (marks_arr[:, 0, 0] >= marks_arr[:, 1, 0]).any()
            or (np.diff(marks_arr[:, :, 1], axis=0) >= 0).any()
        ):
            raise ValueError("expected visible left/right corners ordered from near to far")

        plane = np.array(
            [[(c - 0.5) * PITCH_MM, r * PITCH_MM] for r in range(rows) for c in (0, 1)],
            dtype=np.float64,
        )
        pixels = marks_arr.reshape(-1, 2)
        homography = _compute_homography(plane, pixels)
        projected = _project_points(plane, homography)
        if float(np.max(np.linalg.norm(projected - pixels, axis=1))) > 3.0:
            raise ValueError("reference corners do not fit the local plane")

        line = homography.T @ np.array([1.0, 0.0, -(w - 1) / 2.0], dtype=np.float64)
        if abs(float(line[0])) < 1e-9:
            raise ValueError("image centreline does not span the reference rows")
        self.axis_x = -float(line[2] / line[0])
        self.axis_angle = math.atan(-float(line[1] / line[0]))

        self.plane_to_image = homography
        # Keep the nearest three cells in view when the far edge leaves the panel.
        self.length = min(rows - 1, 3) * PITCH_MM
        near = 0.0
        if camera == "front" and np.mean(marks_arr[0, :, 1] - marks_arr[1, :, 1]) < 40:
            extent = max(STRIP_CANDIDATE_HALF_WIDTHS_MM)
            candidate = _project_points([[-extent, -2 * PITCH_MM], [extent, -2 * PITCH_MM]], homography)
            if (candidate >= 0).all() and (candidate < [w - 1, h - 1]).all():
                near = -2 * PITCH_MM
        self.depths = np.linspace(0.0, self.length, 65, dtype=np.float64)

        self.axis_x += near * math.tan(self.axis_angle)
        xy = np.stack(np.meshgrid(np.arange(-55, 56, 2), np.arange(self.length + 1) + near), axis=-1)
        phase_map = _project_points(xy, homography).astype(np.float32)
        self.phase_u, self.phase_v = (np.ascontiguousarray(phase_map[..., i]) for i in (0, 1))

        chosen_hw: int | None = None
        chosen_coords: np.ndarray | None = None
        chosen_cross: np.ndarray | None = None
        for hw in STRIP_CANDIDATE_HALF_WIDTHS_MM:
            cross = np.arange(-hw, hw + 1, dtype=np.float64)
            xy = np.stack(np.meshgrid(cross, self.depths + near), axis=-1)
            denominators = xy @ homography[2, :2] + homography[2, 2]
            if float(denominators.min()) * float(denominators.max()) <= 0.0:
                continue
            coords = _project_points(xy, homography)
            if (
                np.isfinite(coords).all()
                and (coords >= 0.0).all()
                and (coords[..., 0] < (w - 1)).all()
                and (coords[..., 1] < (h - 1)).all()
            ):
                chosen_hw = hw
                chosen_coords = coords
                chosen_cross = cross
                break

        if chosen_hw is None or chosen_coords is None or chosen_cross is None:
            raise ValueError("sampled region falls outside the source image")

        self.half_width_mm = chosen_hw
        self.cross = chosen_cross
        self.u = np.ascontiguousarray(chosen_coords[..., 0], dtype=np.float32)
        self.v = np.ascontiguousarray(chosen_coords[..., 1], dtype=np.float32)

    def detect_seam(
        self,
        strip: np.ndarray,
        active_center_mm: float = 0.0,
    ) -> tuple[bool, str | None]:
        """Return (seam_detected, reason) when wide bright panel bezels or washout appear."""
        dark = np.percentile(strip, 30, axis=1)
        global_dark = float(np.median(dark))
        if global_dark >= 165.0:
            return True, "bright_washout"
        bright_thresh = min(215.0, max(170.0, global_dark + 90.0))
        bright = strip >= bright_thresh

        if float(bright.mean()) >= 0.35:
            return True, "bright_washout"

        n_rows = strip.shape[0]
        row_step_mm = self.length / max(1, n_rows - 1)
        row_bright_frac = bright.mean(axis=1)
        bright_rows = np.flatnonzero(row_bright_frac >= 0.55)
        if len(bright_rows) >= 2:
            # Measure physical depth extent so blurred transverse cell lines
            # never false-trigger on oblique front views, whereas 40-60 mm
            # solid or double-bezel silver frames span >= 22 mm in depth.
            max_gap_rows = max(2, int(round(18.0 / row_step_mm)))
            cluster_start = int(bright_rows[0])
            cluster_end = int(bright_rows[0])
            cluster_cnt = 1
            for r in bright_rows[1:]:
                ri = int(r)
                if ri - cluster_end <= max_gap_rows:
                    cluster_end = ri
                    cluster_cnt += 1
                    span_mm = (cluster_end - cluster_start + 1) * row_step_mm
                    if cluster_cnt >= 2 and span_mm >= 22.0:
                        return True, "transverse_seam"
                else:
                    cluster_start = ri
                    cluster_end = ri
                    cluster_cnt = 1

        non_horiz = row_bright_frac < 0.45
        n_non_horiz = int(non_horiz.sum())
        corridor = np.abs(self.cross - active_center_mm) <= ACTIVE_CORRIDOR_HALF_WIDTH_MM
        if n_non_horiz > 0 and np.any(corridor):
            corr_bright = bright[non_horiz][:, corridor]
            corr_closed = _morph_close_horizontal(corr_bright, radius=6)
            wide_rows = np.zeros(n_non_horiz, dtype=bool)
            for mat in (corr_bright, corr_closed):
                padded = np.pad(mat.astype(np.int8), ((0, 0), (1, 1)))
                diff = np.diff(padded, axis=1)
                sr, sc = np.nonzero(diff == 1)
                er, ec = np.nonzero(diff == -1)
                if len(sr) and len(sr) == len(er):
                    widths = ec - sc
                    wide_rows[sr[widths >= 28]] = True
            if int(wide_rows.sum()) >= max(16, int(0.35 * n_non_horiz)):
                return True, "longitudinal_seam"

        return False, None

    def _candidates(self, strip: np.ndarray) -> list[list[float]]:
        """Detect narrow bright vertical cell border lines across all columns."""
        x = self.cross
        dark = np.percentile(strip, 30, axis=1)
        threshold = np.maximum(145.0, dark + np.maximum(65.0, 0.56 * (strip.max(axis=1) - dark)))
        lit = strip >= threshold[:, None]
        edges = np.diff(np.pad(lit.astype(np.int8), ((0, 0), (1, 1))), axis=1)
        rows, starts = np.nonzero(edges == 1)
        _, ends = np.nonzero(edges == -1)
        widths = ends - starts
        keep = (widths >= 2) & (widths <= 12) & (starts >= 4) & (ends + 4 <= len(x))
        rows, starts, ends = rows[keep], starts[keep], ends[keep]

        found: list[list[float]] = [[] for _ in range(strip.shape[0])]
        if not len(rows):
            return found

        indices = starts[:, None] + np.arange(12)
        band = strip[rows[:, None], np.minimum(indices, ends[:, None] - 1)]
        peak = band.max(axis=1)
        left = strip[rows[:, None], starts[:, None] + np.arange(-4, 0)].mean(axis=1)
        right = strip[rows[:, None], ends[:, None] + np.arange(4)].mean(axis=1)
        weights = np.maximum(0.0, band - dark[rows, None]) * (indices < ends[:, None])
        wsum = weights.sum(axis=1)
        valid_w = wsum > 1e-6
        positions = np.zeros_like(wsum)
        positions[valid_w] = x[0] + (indices[valid_w] * weights[valid_w]).sum(axis=1) / wsum[valid_w]
        good = valid_w & ((peak - np.maximum(left, right)) >= 50.0)
        for row_idx, pos in zip(rows[good], positions[good]):
            found[int(row_idx)].append(float(pos))
        return found

    def observe(
        self,
        gray: np.ndarray,
        *,
        expected_mid_mm: float | None = None,
        timestamp_s: float = 0.0,
    ) -> LaneObservation:
        """Observe local lane offset/angle unless a panel seam or washout is present."""
        t0 = time.perf_counter()
        if gray.shape != self.shape or gray.dtype != np.uint8:
            raise ValueError("image format or resolution differs from reference")

        strip = _remap_bilinear(gray, self.u, self.v).astype(np.float64)
        active_center = expected_mid_mm if expected_mid_mm is not None else 0.0
        seam, seam_reason = self.detect_seam(strip, active_center_mm=active_center)
        if seam:
            return LaneObservation(
                camera=self.camera,
                valid=False,
                seam_detected=True,
                reason=seam_reason,
                support=0,
                offset_mm=None,
                angle_deg=None,
                cell_mid_mm=None,
                timestamp_s=timestamp_s,
                processing_ms=(time.perf_counter() - t0) * 1000.0,
            )

        line_lists = self._candidates(strip)
        # Learn only a tightly clustered pitch supported across the strip.
        widths = [b - a for lines in line_lists for i, a in enumerate(lines)
                  for b in lines[i + 1:] if abs(b - a - PITCH_MM) <= 18]
        pitch = PITCH_MM
        if len(widths) >= 28:
            median = statistics.median(widths)
            if sum(abs(w - median) <= 4 for w in widths) >= 28:
                pitch = median
        row_mids: list[list[float]] = []
        for lines in line_lists:
            mids: list[float] = []
            for idx_a, a in enumerate(lines):
                for b in lines[idx_a + 1 :]:
                    if abs((b - a) - pitch) <= 10.0:
                        mids.append(0.5 * (a + b))
            row_mids.append(mids)

        if expected_mid_mm is not None:
            seed_mid = float(expected_mid_mm)
            win_mm = 35.0
        else:
            all_cands = [m for ms in row_mids for m in ms if abs(m) <= 85.0]
            if not all_cands:
                return LaneObservation(
                    camera=self.camera,
                    valid=False,
                    seam_detected=False,
                    reason="insufficient_pairs",
                    support=0,
                    offset_mm=None,
                    angle_deg=None,
                    cell_mid_mm=None,
                    timestamp_s=timestamp_s,
                    processing_ms=(time.perf_counter() - t0) * 1000.0,
                )
            best_score = (-1, -1e9)
            best_c = 0.0
            for c in all_cands:
                sup = sum(1 for ms in row_mids if any(abs(m - c) <= 18.0 for m in ms))
                score = (sup, -abs(c))
                if score > best_score:
                    best_score = score
                    best_c = c
            cluster_pts = [m for m in all_cands if abs(m - best_c) <= 18.0]
            seed_mid = float(statistics.median(cluster_pts)) if cluster_pts else best_c
            win_mm = 30.0

        samples: list[tuple[float, float]] = []
        ambiguous_rows = 0
        for depth, mids in zip(self.depths, row_mids):
            near = [m for m in mids if abs(m - seed_mid) <= win_mm]
            if len(near) == 1:
                samples.append((float(depth), near[0]))
            elif len(near) > 1:
                ambiguous_rows += 1

        if ambiguous_rows > 10:
            return LaneObservation(
                camera=self.camera,
                valid=False,
                seam_detected=False,
                reason="ambiguous_lines",
                support=len(samples),
                offset_mm=None,
                angle_deg=None,
                cell_mid_mm=None,
                timestamp_s=timestamp_s,
                processing_ms=(time.perf_counter() - t0) * 1000.0,
            )

        if len(samples) < 28:
            return LaneObservation(
                camera=self.camera,
                valid=False,
                seam_detected=False,
                reason="insufficient_pairs",
                support=len(samples),
                offset_mm=None,
                angle_deg=None,
                cell_mid_mm=None,
                timestamp_s=timestamp_s,
                processing_ms=(time.perf_counter() - t0) * 1000.0,
            )

        y_arr, mid_arr = np.asarray(samples, dtype=np.float64).T
        if float(np.ptp(y_arr)) < 0.5 * self.length:
            return LaneObservation(
                camera=self.camera,
                valid=False,
                seam_detected=False,
                reason="insufficient_span",
                support=len(samples),
                offset_mm=None,
                angle_deg=None,
                cell_mid_mm=None,
                timestamp_s=timestamp_s,
                processing_ms=(time.perf_counter() - t0) * 1000.0,
            )

        slope, intercept = np.polyfit(y_arr, mid_arr, 1)
        if float(np.max(np.abs(mid_arr - (intercept + y_arr * slope)))) > 5.0:
            return LaneObservation(
                camera=self.camera,
                valid=False,
                seam_detected=False,
                reason="inconsistent_pairs",
                support=len(samples),
                offset_mm=None,
                angle_deg=None,
                cell_mid_mm=None,
                timestamp_s=timestamp_s,
                processing_ms=(time.perf_counter() - t0) * 1000.0,
            )

        supported = list(y_arr)
        for depth, lines, mids in zip(self.depths, line_lists, row_mids):
            has_pair = any(abs(m - seed_mid) <= win_mm for m in mids)
            if has_pair or not lines:
                continue
            pred_mid = float(intercept + float(depth) * slope)
            single_cands: list[float] = []
            for pos in lines:
                for cand_mid in (pos + 0.5 * pitch, pos - 0.5 * pitch):
                    if abs(cand_mid - pred_mid) <= 5.0:
                        single_cands.append(cand_mid)
            if len(single_cands) == 1:
                supported.append(float(depth))

        support_y = np.asarray(supported, dtype=np.float64)
        if np.sum(support_y <= 0.2 * self.length) < 3 or np.sum(support_y >= 0.8 * self.length) < 3:
            return LaneObservation(
                camera=self.camera,
                valid=False,
                seam_detected=False,
                reason="insufficient_span",
                support=len(samples),
                offset_mm=None,
                angle_deg=None,
                cell_mid_mm=None,
                timestamp_s=timestamp_s,
                processing_ms=(time.perf_counter() - t0) * 1000.0,
            )

        offset_mm = float(self.axis_x - intercept)
        phase = None
        if cv2 is not None and abs(math.degrees(math.atan(float(slope)))) <= 5.0:
            phase = transverse_phase(_remap_bilinear(gray, self.phase_u, self.phase_v), fit_pitch=True)
        angle_deg = math.degrees(self.axis_angle - math.atan(float(slope)))
        return LaneObservation(
            camera=self.camera,
            valid=True,
            seam_detected=False,
            reason=None,
            support=len(samples),
            offset_mm=offset_mm,
            angle_deg=angle_deg,
            cell_mid_mm=float(intercept),
            phase_mm=phase,
            timestamp_s=timestamp_s,
            processing_ms=(time.perf_counter() - t0) * 1000.0,
        )


def _wrap_deg(deg: float) -> float:
    return math.remainder(deg, 360.0)


class VisionLaneController:
    """Seam-guarded closed-loop heading trim controller with IMU fallback."""

    def __init__(
        self,
        *,
        mode: str = "assist",
        k_angle: float = 0.70,
        k_lat_deg_per_mm: float = 0.05,
        max_trim_deg: float = 2.5,
        seam_cooldown_s: float = 1.5,
        min_clean_frames: int = 3,
        max_obs_age_s: float = 0.5,
        ema_alpha: float = 0.35,
        mount_angle_deg: dict[str, float] | None = None,
    ) -> None:
        if mode not in ("off", "shadow", "assist"):
            raise ValueError(f"vision mode must be off/shadow/assist, got {mode!r}")
        if not math.isfinite(max_trim_deg) or not (0.0 <= max_trim_deg <= 5.0):
            raise ValueError(f"max_trim_deg must be in 0..5, got {max_trim_deg}")
        if not math.isfinite(seam_cooldown_s) or not (0.0 <= seam_cooldown_s <= 10.0):
            raise ValueError(f"seam_cooldown_s must be in 0..10, got {seam_cooldown_s}")
        self.mode = mode
        self.k_angle = float(k_angle)
        self.k_lat_deg_per_mm = float(k_lat_deg_per_mm)
        self.max_trim_deg = float(max_trim_deg)
        self.seam_cooldown_s = float(seam_cooldown_s)
        self.min_clean_frames = max(1, int(min_clean_frames))
        self.max_obs_age_s = max(0.05, float(max_obs_age_s))
        self.ema_alpha = min(1.0, max(0.01, float(ema_alpha)))

        self.mount_angle_deg: dict[str, float | None] = {
            "front": float(mount_angle_deg["front"]) if mount_angle_deg and "front" in mount_angle_deg else None,
            "rear": float(mount_angle_deg["rear"]) if mount_angle_deg and "rear" in mount_angle_deg else None,
        }
        self.expected_mid_mm: dict[str, float | None] = {"front": None, "rear": None}
        self._leg_target_offset_mm: dict[str, float | None] = {"front": None, "rear": None}
        self._clean_streak: dict[str, int] = {"front": 0, "rear": 0}
        self._lock_offsets: dict[str, list[float]] = {"front": [], "rear": []}
        self._lock_mount_ests: dict[str, list[float]] = {"front": [], "rear": []}
        self._invalid_since: dict[str, float | None] = {"front": None, "rear": None}
        self._seam_cooldown_until = -1e9
        self._smoothed_trim_deg = 0.0
        self._last_obs_ts: dict[str, float | None] = {"front": None, "rear": None}

    def set_mount_angle(self, camera: str, angle_deg: float) -> None:
        self.mount_angle_deg[camera] = float(angle_deg)

    def calibrate_mount_angles(self, obs_by_cam: dict[str, LaneObservation | None]) -> None:
        """Record initial camera mounting angles from stationary dock observations."""
        for cam in ("front", "rear"):
            obs = obs_by_cam.get(cam)
            if obs is not None and obs.valid and not obs.seam_detected and obs.angle_deg is not None:
                self.mount_angle_deg[cam] = float(obs.angle_deg)
                self.expected_mid_mm[cam] = obs.cell_mid_mm

    def reset_leg(self, leg_action: str, *, reverse: bool = False) -> None:
        """Clear per-leg lateral lock state when starting a new leg."""
        del leg_action, reverse
        self.expected_mid_mm = {"front": None, "rear": None}
        self._leg_target_offset_mm = {"front": None, "rear": None}
        self._clean_streak = {"front": 0, "rear": 0}
        self._lock_offsets = {"front": [], "rear": []}
        self._lock_mount_ests = {"front": [], "rear": []}
        self._invalid_since = {"front": None, "rear": None}
        self._seam_cooldown_until = -1e9
        self._smoothed_trim_deg = 0.0
        self._last_obs_ts = {"front": None, "rear": None}

    def _clear_cam_lock(self, cam: str, *, clear_expected_mid: bool = True) -> None:
        self._clean_streak[cam] = 0
        self._lock_offsets[cam].clear()
        self._lock_mount_ests[cam].clear()
        self._leg_target_offset_mm[cam] = None
        if clear_expected_mid:
            self.expected_mid_mm[cam] = None

    def _select_camera(
        self,
        obs_by_cam: dict[str, LaneObservation | None],
        *,
        reverse: bool,
        remaining_m: float,
        dock_exit_m: float,
        now_s: float,
    ) -> str:
        if not reverse:
            primary, secondary = "front", "rear"
        elif remaining_m > dock_exit_m + 0.35:
            primary, secondary = "rear", "front"
        else:
            primary, secondary = "front", "rear"

        p_obs = obs_by_cam.get(primary)
        if p_obs is not None and p_obs.seam_detected and (now_s - p_obs.timestamp_s) <= self.max_obs_age_s:
            return primary
        if p_obs is not None and p_obs.valid and (now_s - p_obs.timestamp_s) <= self.max_obs_age_s:
            return primary

        s_obs = obs_by_cam.get(secondary)
        if s_obs is not None and s_obs.valid and not s_obs.seam_detected and (now_s - s_obs.timestamp_s) <= self.max_obs_age_s:
            return secondary
        return primary

    def update(
        self,
        obs_by_cam: dict[str, LaneObservation | None],
        *,
        leg_action: str,
        reverse: bool,
        remaining_m: float,
        dock_exit_m: float,
        yaw_deg: float,
        target_yaw_deg: float,
        now_s: float,
    ) -> VisionControlDecision:
        """Compute seam-safe trim angle (deg) to add to IMU target yaw."""
        if self.mode == "off" or leg_action.startswith("turn_"):
            self._smoothed_trim_deg = 0.0
            return VisionControlDecision(
                active=False,
                mode=self.mode,
                camera=None,
                valid=False,
                seam_hold=False,
                reason="disabled_for_leg",
                trim_deg=0.0,
                raw_trim_deg=0.0,
                angle_err_deg=None,
                lat_err_mm=None,
                age_ms=None,
            )

        cam = self._select_camera(
            obs_by_cam,
            reverse=reverse,
            remaining_m=remaining_m,
            dock_exit_m=dock_exit_m,
            now_s=now_s,
        )
        obs = obs_by_cam.get(cam)
        age_ms = round(max(0.0, (now_s - obs.timestamp_s) * 1000.0), 1) if obs is not None else None
        is_fresh = obs is not None and (now_s - obs.timestamp_s) <= self.max_obs_age_s

        if obs is not None and is_fresh and obs.seam_detected:
            self._clear_cam_lock(cam, clear_expected_mid=True)
            self._invalid_since[cam] = None
            self._seam_cooldown_until = now_s + self.seam_cooldown_s
            self._smoothed_trim_deg = 0.0
            return VisionControlDecision(
                active=False,
                mode="shadow" if leg_action == "exit_dock" else self.mode,
                camera=cam,
                valid=False,
                seam_hold=True,
                reason=obs.reason or "seam_detected",
                trim_deg=0.0,
                raw_trim_deg=0.0,
                angle_err_deg=None,
                lat_err_mm=None,
                age_ms=age_ms,
            )

        if now_s < self._seam_cooldown_until:
            self._clear_cam_lock(cam, clear_expected_mid=True)
            self._smoothed_trim_deg = 0.0
            return VisionControlDecision(
                active=False,
                mode="shadow" if leg_action == "exit_dock" else self.mode,
                camera=cam,
                valid=False,
                seam_hold=True,
                reason="seam_cooldown",
                trim_deg=0.0,
                raw_trim_deg=0.0,
                angle_err_deg=None,
                lat_err_mm=None,
                age_ms=age_ms,
            )

        if obs is None or not is_fresh or not obs.valid or obs.angle_deg is None or obs.offset_mm is None:
            self._clean_streak[cam] = 0
            self._lock_offsets[cam].clear()
            self._lock_mount_ests[cam].clear()
            self._smoothed_trim_deg = 0.0
            if self._invalid_since[cam] is None:
                self._invalid_since[cam] = now_s
            elif now_s - self._invalid_since[cam] >= max(1.0, self.seam_cooldown_s):
                self._clear_cam_lock(cam, clear_expected_mid=True)
            reason = "no_frame" if obs is None else ("stale_obs" if not is_fresh else (obs.reason or "invalid"))
            return VisionControlDecision(
                active=False,
                mode="shadow" if leg_action == "exit_dock" else self.mode,
                camera=cam,
                valid=False,
                seam_hold=False,
                reason=reason,
                trim_deg=0.0,
                raw_trim_deg=0.0,
                angle_err_deg=None,
                lat_err_mm=None,
                age_ms=age_ms,
            )

        self._invalid_since[cam] = None
        self.expected_mid_mm[cam] = obs.cell_mid_mm

        eff_mode = "shadow" if leg_action == "exit_dock" else self.mode
        is_new_frame = self._last_obs_ts[cam] != obs.timestamp_s
        if is_new_frame:
            self._last_obs_ts[cam] = obs.timestamp_s
            if self._clean_streak[cam] < self.min_clean_frames:
                self._clean_streak[cam] += 1
                self._lock_offsets[cam].append(float(obs.offset_mm))
                est_mount = float(obs.angle_deg) - _wrap_deg(target_yaw_deg - yaw_deg)
                self._lock_mount_ests[cam].append(est_mount)
                if self._clean_streak[cam] == self.min_clean_frames:
                    self._leg_target_offset_mm[cam] = float(statistics.median(self._lock_offsets[cam]))
                    if self.mount_angle_deg.get(cam) is None:
                        self.mount_angle_deg[cam] = float(statistics.median(self._lock_mount_ests[cam]))

        if self._clean_streak[cam] < self.min_clean_frames or self._leg_target_offset_mm[cam] is None:
            self._smoothed_trim_deg = 0.0
            return VisionControlDecision(
                active=False,
                mode=eff_mode,
                camera=cam,
                valid=True,
                seam_hold=False,
                reason="exit_dock_shadow" if leg_action == "exit_dock" else "locking",
                trim_deg=0.0,
                raw_trim_deg=0.0,
                angle_err_deg=None,
                lat_err_mm=None,
                age_ms=age_ms,
            )

        mount_deg = self.mount_angle_deg.get(cam)
        if mount_deg is None:
            mount_deg = float(obs.angle_deg) - _wrap_deg(target_yaw_deg - yaw_deg)
            self.mount_angle_deg[cam] = mount_deg

        angle_err_deg = float(obs.angle_deg) - mount_deg
        raw_lat_mm = float(obs.offset_mm) - float(self._leg_target_offset_mm[cam])
        robot_lat_mm = raw_lat_mm if cam == "front" else -raw_lat_mm
        lat_sign = 1.0 if not reverse else -1.0
        raw_trim = self.k_angle * angle_err_deg + lat_sign * self.k_lat_deg_per_mm * robot_lat_mm
        clamped = max(-self.max_trim_deg, min(self.max_trim_deg, raw_trim))

        if leg_action == "exit_dock" or eff_mode == "shadow":
            self._smoothed_trim_deg = 0.0
            return VisionControlDecision(
                active=False,
                mode=eff_mode,
                camera=cam,
                valid=True,
                seam_hold=False,
                reason="exit_dock_shadow" if leg_action == "exit_dock" else None,
                trim_deg=0.0,
                raw_trim_deg=round(raw_trim, 3),
                angle_err_deg=round(angle_err_deg, 3),
                lat_err_mm=round(robot_lat_mm, 2),
                age_ms=age_ms,
            )

        if is_new_frame:
            self._smoothed_trim_deg = (
                self.ema_alpha * clamped + (1.0 - self.ema_alpha) * self._smoothed_trim_deg
            )
        return VisionControlDecision(
            active=True,
            mode=eff_mode,
            camera=cam,
            valid=True,
            seam_hold=False,
            reason=None,
            trim_deg=round(self._smoothed_trim_deg, 3),
            raw_trim_deg=round(raw_trim, 3),
            angle_err_deg=round(angle_err_deg, 3),
            lat_err_mm=round(robot_lat_mm, 2),
            age_ms=age_ms,
        )


class LiveVisionFeed:
    """Thread-safe non-blocking MJPEG -> SeamGuardedLaneDetector worker bridge."""

    def __init__(self, ref_csv: Path | str, shape: tuple[int, int] = (720, 1280)) -> None:
        if cv2 is None:
            raise RuntimeError("OpenCV (cv2) is required to decode live JPEG camera streams")
        cv2.setNumThreads(1)
        self.ref_csv = Path(ref_csv)
        self.detectors: dict[str, SeamGuardedLaneDetector] = {
            cam: SeamGuardedLaneDetector(cam, load_grid_marks(self.ref_csv, cam, frame=1), shape=shape)
            for cam in ("front", "rear")
        }
        self._lock = threading.Lock()
        self._slots: dict[str, tuple[bytes, float] | None] = {"front": None, "rear": None}
        self._expected_mid: dict[str, float | None] = {"front": None, "rear": None}
        self._history = {cam: deque(maxlen=40) for cam in self.detectors}
        self._latest_obs: dict[str, LaneObservation | None] = {"front": None, "rear": None}
        self._invalid_since: dict[str, float | None] = {"front": None, "rear": None}
        self._stats: dict[str, dict[str, Any]] = {
            cam: {"received": 0, "decoded": 0, "valid": 0, "seam": 0, "proc_ms": []}
            for cam in ("front", "rear")
        }
        self._wakeup = threading.Event()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._worker, name="spc-vision-feed", daemon=True)
        self._thread.start()

    def on_jpeg(self, side: str, jpeg_bytes: bytes, mono_s: float) -> None:
        """Non-blocking latest-frame slot update called from RunVideo pipe threads."""
        if side not in self.detectors or self._stop.is_set():
            return
        with self._lock:
            self._slots[side] = (jpeg_bytes, mono_s)
            self._stats[side]["received"] += 1
        self._wakeup.set()

    def set_expected_mid(self, side: str, expected_mid_mm: float | None) -> None:
        with self._lock:
            self._expected_mid[side] = expected_mid_mm

    def latest_observations(self) -> dict[str, LaneObservation | None]:
        with self._lock:
            return dict(self._latest_obs)

    def travel_observations(self):
        with self._lock:
            return {cam: tuple(samples) for cam, samples in self._history.items()}

    def stats(self) -> dict[str, dict[str, Any]]:
        with self._lock:
            out: dict[str, dict[str, Any]] = {}
            for cam, st in self._stats.items():
                pms = list(st["proc_ms"])
                p95 = float(np.percentile(pms, 95)) if pms else None
                out[cam] = {
                    "received": st["received"],
                    "decoded": st["decoded"],
                    "valid": st["valid"],
                    "seam": st["seam"],
                    "p95_ms": round(p95, 2) if p95 is not None else None,
                }
            return out

    def _worker(self) -> None:
        while not self._stop.is_set():
            self._wakeup.wait(timeout=0.05)
            self._wakeup.clear()
            for cam in ("front", "rear"):
                if self._stop.is_set():
                    break
                with self._lock:
                    item = self._slots[cam]
                    self._slots[cam] = None
                    exp_mid = self._expected_mid[cam]
                if item is None:
                    continue
                jpeg_bytes, ts = item
                buf = np.frombuffer(jpeg_bytes, dtype=np.uint8)
                gray = cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
                if gray is None:
                    continue
                obs = self.detectors[cam].observe(gray, expected_mid_mm=exp_mid, timestamp_s=ts)
                with self._lock:
                    self._latest_obs[cam] = obs
                    self._history[cam].append(obs)
                    st = self._stats[cam]
                    st["decoded"] += 1
                    st["proc_ms"].append(obs.processing_ms)
                    if len(st["proc_ms"]) > 600:
                        st["proc_ms"] = st["proc_ms"][-600:]
                    if obs.seam_detected:
                        st["seam"] += 1
                        self._expected_mid[cam] = None
                        self._invalid_since[cam] = None
                    elif obs.valid:
                        st["valid"] += 1
                        self._expected_mid[cam] = obs.cell_mid_mm
                        self._invalid_since[cam] = None
                    else:
                        if self._invalid_since[cam] is None:
                            self._invalid_since[cam] = ts
                        elif ts - self._invalid_since[cam] >= 1.0:
                            self._expected_mid[cam] = None

    def close(self) -> None:
        self._stop.set()
        self._wakeup.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)


def run_stationary_vision_check(ref_csv: Path | str, duration_s: float = 3.5) -> dict[str, Any]:
    """Verify stationary dual-camera RunVideo pipe + SeamGuardedLaneDetector without moving motors."""
    from spc_control.run_video import RunVideo

    ref_path = Path(ref_csv)
    feed = LiveVisionFeed(ref_path)
    tmpdir = Path(tempfile.mkdtemp(prefix="spc_vision_check_"))
    t0 = time.monotonic()
    samples: dict[str, list[LaneObservation]] = {"front": [], "rear": []}
    last_ts: dict[str, float | None] = {"front": None, "rear": None}
    try:
        with RunVideo(tmpdir, "vcheck", time.time(), frame_callback=feed.on_jpeg) as video:
            while time.monotonic() - t0 < duration_s:
                obs_map = feed.latest_observations()
                for cam in ("front", "rear"):
                    obs = obs_map.get(cam)
                    if obs is not None and obs.timestamp_s != last_ts[cam]:
                        last_ts[cam] = obs.timestamp_s
                        samples[cam].append(obs)
                time.sleep(0.03)
        elapsed = time.monotonic() - t0
        feed_stats = feed.stats()
        mkv_results = video.results
    finally:
        feed.close()
        shutil.rmtree(tmpdir, ignore_errors=True)

    summary: dict[str, Any] = {
        "ref_csv": str(ref_path),
        "elapsed_s": round(elapsed, 2),
        "cameras": {},
        "mkv": mkv_results,
    }
    for cam in ("front", "rear"):
        cam_obs = samples[cam]
        valid = [o for o in cam_obs if o.valid]
        seams = [o for o in cam_obs if o.seam_detected]
        summary["cameras"][cam] = {
            "received": feed_stats[cam]["received"],
            "decoded": feed_stats[cam]["decoded"],
            "valid": len(valid),
            "seam": len(seams),
            "rate_hz": round(len(valid) / max(0.1, elapsed), 2),
            "p95_ms": feed_stats[cam]["p95_ms"],
            "median_offset_mm": round(statistics.median([o.offset_mm for o in valid if o.offset_mm is not None]), 2)
            if valid
            else None,
            "median_angle_deg": round(statistics.median([o.angle_deg for o in valid if o.angle_deg is not None]), 2)
            if valid
            else None,
            "last_reason": cam_obs[-1].reason if cam_obs else "no_frames",
        }
    return summary
