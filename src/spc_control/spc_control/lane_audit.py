"""Evaluate measured tool errors and coverage for one horizontal traverse."""

from dataclasses import dataclass
import math
from collections.abc import Sequence

from .lane_guard import check_coverage_inequality

P95_TOOL_LIMIT_M = 0.020
PEAK_YAW_LIMIT_DEG = 3.0
PEAK_TRIM_RATIO_LIMIT = 0.80


@dataclass(frozen=True, slots=True)
class TraverseMeasurements:
    """Tool-tip lateral error, yaw error, trim demand/limit, and crab samples."""

    tool_error_m: tuple[float, ...]
    yaw_error_deg: tuple[float, ...]
    trim_ratio: tuple[float, ...]
    crab_deg: tuple[float, ...]
    lane_spacing_m: float
    safety_trip: bool

    def __post_init__(self) -> None:
        for name in ("tool_error_m", "yaw_error_deg", "trim_ratio", "crab_deg"):
            object.__setattr__(self, name, tuple(getattr(self, name)))


@dataclass(frozen=True, slots=True)
class LaneAudit:
    accepted: bool
    reasons: tuple[str, ...]
    p95_tool_error_m: float
    peak_yaw_error_deg: float
    peak_abs_trim_ratio: float
    max_tool_error_m: float
    worst_crab_deg: float
    effective_brush_width_m: float
    coverage_margin_m: float


def nearest_rank_p95(values: Sequence[float]) -> float:
    """Nearest-rank p95: sorted[ceil(0.95*n)-1]; empty input is rejected."""
    if not values:
        raise ValueError("empty data")
    ordered = sorted(values)
    return ordered[math.ceil(0.95 * len(ordered)) - 1]


def _unavailable(reasons: tuple[str, ...]) -> LaneAudit:
    nan = float("nan")
    return LaneAudit(False, reasons, nan, nan, nan, nan, nan, nan, nan)


def audit_traverse(
    samples: TraverseMeasurements, *, brush_width_m: float = 0.60
) -> LaneAudit:
    """Accept only finite, non-empty, untripped traverses meeting every gate."""
    series = (
        samples.tool_error_m,
        samples.yaw_error_deg,
        samples.trim_ratio,
        samples.crab_deg,
    )
    reasons: list[str] = []
    if any(len(values) == 0 for values in series):
        reasons.append("EMPTY_DATA")
    elif len(set(map(len, series))) != 1:
        reasons.append("INCOMPLETE_DATA")
    if not all(math.isfinite(v) for values in series for v in values) or not all(
        map(math.isfinite, (samples.lane_spacing_m, brush_width_m))
    ):
        reasons.append("NONFINITE_MEASUREMENT")
    invalid = bool(reasons)
    if samples.safety_trip is not False:
        reasons.append("SAFETY_TRIP")
    if invalid:
        return _unavailable(tuple(reasons))

    tool_abs = tuple(abs(value) for value in samples.tool_error_m)
    p95 = nearest_rank_p95(tool_abs)
    peak_yaw = max(abs(value) for value in samples.yaw_error_deg)
    peak_trim = max(abs(value) for value in samples.trim_ratio)
    e_max = max(tool_abs)
    worst_crab = max(abs(value) for value in samples.crab_deg)

    coverage_ok, width_eff = check_coverage_inequality(
        samples.lane_spacing_m, e_max, brush_width_m, worst_crab
    )
    margin = width_eff - samples.lane_spacing_m - 2.0 * e_max
    if p95 > P95_TOOL_LIMIT_M:
        reasons.append("TOOL_P95_EXCEEDED")
    if peak_yaw > PEAK_YAW_LIMIT_DEG:
        reasons.append("YAW_PEAK_EXCEEDED")
    if peak_trim > PEAK_TRIM_RATIO_LIMIT:
        reasons.append("TRIM_PEAK_EXCEEDED")
    if not coverage_ok:
        reasons.append("COVERAGE_FAILED")
    return LaneAudit(
        not reasons,
        tuple(reasons),
        p95,
        peak_yaw,
        peak_trim,
        e_max,
        worst_crab,
        width_eff,
        margin,
    )
