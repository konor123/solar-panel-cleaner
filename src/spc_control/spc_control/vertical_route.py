"""Dock-relative reference trajectory for the vertical N-shape panel trial."""
import argparse
from dataclasses import asdict, dataclass
import json
import math


DEFAULT_DOCK_EXIT_M = 0.20
RETURN_EXTENSION_FACTOR = 1.2
MIN_RETURN_EXTRA_M = 1.50


@dataclass(frozen=True)
class Leg:
    action: str
    x_m: float
    y_m: float
    yaw_deg: int
    turn_deg: int = 0
    reverse: bool = False


def compute_even_lane_count(width_x_m: float, brush_width_m: float = 0.50) -> int:
    """Return an even lane count >= 2 covering *width_x_m* with *brush_width_m*."""
    if not math.isfinite(width_x_m) or width_x_m <= 0:
        raise ValueError("width_x_m must be finite and positive")
    if not math.isfinite(brush_width_m) or brush_width_m <= 0:
        raise ValueError("brush_width_m must be finite and positive")
    lanes = max(2, math.ceil(width_x_m / brush_width_m - 1e-9))
    if lanes % 2 != 0:
        lanes += 1
    return lanes


def vertical_route(
    dock_exit_m: float = DEFAULT_DOCK_EXIT_M,
    width_x_m: float = 3.0,
    length_y_m: float = 2.0,
    brush_width_m: float = 0.50,
) -> list[Leg]:
    """Return successive base_link targets in panel_map, starting at (0, 0, 180 deg).

    dock_exit_m is the surveyed distance to the centre of the first lane.
    The number of lanes scales dynamically with width_x_m and brush_width_m and
    is always rounded up to an even number so the final downhill lane turns right
    once and reverses straight back into the dock.
    """
    if not math.isfinite(dock_exit_m) or dock_exit_m <= 0:
        raise ValueError("dock exit distance must be finite and positive")
    if not math.isfinite(length_y_m) or length_y_m <= 0:
        raise ValueError("length_y_m must be finite and positive")

    n_lanes = compute_even_lane_count(width_x_m, brush_width_m)
    lane_span = max(0.0, width_x_m - brush_width_m)
    spacing = lane_span / (n_lanes - 1)
    x_first = -dock_exit_m

    # Start at the rightmost lane facing left. Right turns are negative.
    route = [
        Leg("exit_dock", x_first, 0.0, 180),
        Leg("turn_uphill", x_first, 0.0, 90, turn_deg=-90),
    ]
    for lane in range(n_lanes):
        uphill = lane % 2 == 0
        x = x_first - lane * spacing
        y = length_y_m if uphill else 0.0
        heading = 90 if uphill else -90
        route.append(Leg("uphill" if uphill else "downhill", x, y, heading))
        if lane < n_lanes - 1:
            turn = 90 if uphill else -90
            if spacing > 0.0:
                next_x = x_first - (lane + 1) * spacing
                route.extend([
                    Leg("turn_across", x, y, 180, turn_deg=turn),
                    Leg("shift_lane", next_x, y, 180),
                    Leg("turn_into_lane", next_x, y, -heading, turn_deg=turn),
                ])
            else:
                route.append(
                    Leg("turn_into_lane", x, y, -heading, turn_deg=180 if uphill else -180)
                )

    # Even lanes finish downhill at (x, 0, -90 deg). Turn right 90 deg and reverse straight to dock.
    reverse_limit_x = max(dock_exit_m + RETURN_EXTENSION_FACTOR * dock_exit_m, MIN_RETURN_EXTRA_M)
    route.extend([
        Leg("turn_for_reverse", x, 0.0, 180, turn_deg=-90),
        Leg("reverse_to_dock", reverse_limit_x, 0.0, 180, reverse=True),
    ])
    return route


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dock-exit-m",
        type=float,
        default=DEFAULT_DOCK_EXIT_M,
        help="Distance from the dock origin to the first turn (default: 0.20 m)",
    )
    parser.add_argument("--width-x-m", type=float, default=3.0, help="Target cleaning width (default: 3.0 m)")
    parser.add_argument("--length-y-m", type=float, default=2.0, help="Target lane length (default: 2.0 m)")
    parser.add_argument(
        "--brush-width-m",
        type=float,
        default=0.50,
        help="Effective cleaning roller width (default: 0.50 m)",
    )
    args = parser.parse_args()
    try:
        route = vertical_route(
            args.dock_exit_m,
            width_x_m=args.width_x_m,
            length_y_m=args.length_y_m,
            brush_width_m=args.brush_width_m,
        )
        n_lanes = compute_even_lane_count(args.width_x_m, args.brush_width_m)
        spacing = max(0.0, args.width_x_m - args.brush_width_m) / (n_lanes - 1)
    except ValueError as err:
        parser.error(str(err))
    print(
        json.dumps(
            {
                "frame": "panel_map",
                "start_xy_yaw_deg": [0, 0, 180],
                "width_x_m": args.width_x_m,
                "length_y_m": args.length_y_m,
                "brush_width_m": args.brush_width_m,
                "lanes": n_lanes,
                "lane_spacing_m": round(spacing, 6),
                "legs": [asdict(leg) for leg in route],
            },
            allow_nan=False,
        )
    )


if __name__ == "__main__":
    main()
