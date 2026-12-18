"""RGB view of a raw camera image, excluding row padding."""

import numpy as np


def rgb8_view(msg):
    if msg.encoding != "rgb8":
        raise ValueError("expected an rgb8 source image")
    packed = msg.width * 3
    if min(msg.width, msg.height) < 1 or msg.step < packed or len(msg.data) != msg.step * msg.height:
        raise ValueError("invalid RGB row layout")
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    return rows[:, :packed].reshape(msg.height, msg.width, 3)
