"""Camera-specific calibrated grid observations in rectified image coordinates."""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np

from .grid import grid_features
from .ipm import PanelMap, build_map, holdout_errors
from .lane import LaneReference, lane_error
from .masks import valid_mask


@dataclass(frozen=True)
class CameraGrid:
    frame_id: str
    calibration_id: str
    panel_map: PanelMap
    width_m: float
    line_threshold: int
    vibration_px: int
    lane: LaneReference

    @classmethod
    def load(cls, path, expected_frame):
        config = json.loads(Path(path).read_text(encoding="utf-8"))
        if config["frame_id"] != expected_frame:
            raise ValueError("calibration frame does not match camera")
        version = config["calibration_id"]
        if not isinstance(version, str) or not version.strip():
            raise ValueError("missing calibration ID")
        training = config["training_ids"]
        holdout = config["residuals_by_image_mm"]
        if (not isinstance(training, list) or not isinstance(holdout, dict)
                or not all(isinstance(i, str) and i.strip() for i in [*training, *holdout])):
            raise ValueError("expected training and holdout image IDs")
        if not holdout_errors(training, holdout).accepted:
            raise ValueError("holdout projection errors exceed limits")
        threshold, vibration = config["line_threshold"], config["vibration_px"]
        if type(threshold) is not int or not 0 < threshold < 245:
            raise ValueError("line threshold must be below glare threshold")
        if type(vibration) is not int or vibration < 0:
            raise ValueError("invalid roller mask margin")
        mapping = build_map(config["source_shape"], config["roi_shape"], config["width_m"],
                            config["pixel_to_ray"], config["intrinsics"], config["distortion"])
        lane = LaneReference(**config["lane"])
        lane.validate(mapping.u.shape, mapping.metres_per_pixel)
        return cls(expected_frame, version, mapping, config["width_m"], threshold, vibration, lane)

    def observe(self, msg):
        if msg.encoding != "rgb8":
            raise ValueError("expected an rgb8 source image")
        if (msg.height, msg.width) != self.panel_map.source_shape:
            raise ValueError("capture resolution differs from calibration")
        packed = msg.width * 3
        if msg.step < packed or len(msg.data) != msg.step * msg.height:
            raise ValueError("invalid RGB row layout")
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        rgb = rows[:, :packed].reshape(msg.height, msg.width, 3).astype(np.uint16)
        red, green, blue = rgb.transpose(2, 0, 1)
        gray = ((77 * red + 150 * green + 29 * blue + 128) >> 8).astype(np.uint8)
        raw_mask = valid_mask(gray, vibration_px=self.vibration_px)
        roi, mask = self.panel_map.remap(gray, raw_mask)
        x, y = grid_features(roi, mask, width_m=self.width_m, line_threshold=self.line_threshold)
        lane = lane_error(roi, mask, self.panel_map.metres_per_pixel, self.line_threshold, self.lane)
        return x, y, float(mask.mean()), lane
