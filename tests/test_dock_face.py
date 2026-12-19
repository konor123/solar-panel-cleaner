import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
from spc_vision.dock_face import detect_dock_face


def scene(pads=2, body=True):
    image = np.full((250, 360, 3), 160, np.uint8)
    if body:
        image[65:153, 80:281] = 32
    for x in (164, 197)[:pads]:
        cv2.ellipse(image, (x, 121), (11, 7), 0, 0, 360, (55, 110, 149), -1)
    return image


@pytest.mark.parametrize("scale,tilt,dx", [(1, 0, 0), (.55, 12, -42), (1.3, -9, 10)])
def test_transformed_face_geometry(scale, tilt, dx):
    image = scene()
    matrix = cv2.getRotationMatrix2D((180, 120), tilt, scale)
    matrix[0, 2] += dx
    warped = cv2.warpAffine(image, matrix, (360, 250), borderValue=(160, 160, 160))
    face = detect_dock_face(warped)
    assert face is not None
    centres = np.array([[164, 121, 1], [197, 121, 1]]) @ matrix.T
    np.testing.assert_allclose([face.left_contact_px, face.right_contact_px], centres, atol=1)
    corners = np.array([[x, y, 1] for x in (80, 280) for y in (65, 152)]) @ matrix.T
    x, y, w, h = face.bbox_px
    np.testing.assert_allclose([x, y], corners.min(axis=0), atol=5)
    np.testing.assert_allclose([x+w-1, y+h-1], corners.max(axis=0), atol=5)


def test_missing_partial_and_ambiguous():
    for image in (scene(0), scene(1), scene(body=False), scene()[:, 100:], scene()[:145],
                  np.tile(scene(), (1, 2, 1)), np.full((80, 120, 3), 255, np.uint8)):
        assert detect_dock_face(image) is None


def test_pale_contacts_and_panel_grid():
    image = scene(0)
    for x, color in ((164, (75, 101, 90)), (197, (79, 106, 102))):
        cv2.ellipse(image, (x, 121), (11, 7), 0, 0, 360, color, -1)
    assert detect_dock_face(image) is not None
    image[:] = 30
    for x in range(0, image.shape[1], 40):
        image[:, x:x+2] = 180
    for y in range(0, image.shape[0], 40):
        image[y:y+2] = 180
    assert detect_dock_face(image) is None


def test_backlit_enclosure_needs_strong_pad_contrast():
    image = scene(0)
    image[65:153, 80:281] = 109
    for brightness, expected in ((220, True), (150, False)):
        for x in (164, 197):
            cv2.ellipse(image, (x, 121), (11, 7), 0, 0, 360, (100, brightness, brightness + 20), -1)
        assert (detect_dock_face(image) is not None) == expected


def _close_range_scene(width, height, left_cx, right_cx, cy, rx, ry, top_y, left_x, right_x, *, include_top=True):
    image = np.full((height, width, 3), 185, np.uint8)
    y0 = top_y if include_top else 0
    image[y0:height, max(0, left_x):min(width, right_x)] = 28
    # Dim warm glare halos nearly touching between the two contacts.
    for cx in (left_cx, right_cx):
        cv2.ellipse(image, (cx, cy), (rx + 18, ry + 7), 0, 0, 360, (44, 62, 72), -1)
    for cx in (left_cx, right_cx):
        cv2.ellipse(image, (cx, cy), (rx, ry), 0, 0, 360, (100, 195, 225), -1)
    return image


def test_close_range_glare_halo_and_clipped_enclosure():
    # Bottom-clipped close-range view (span ~0.13) with nearly touching glare halos.
    bottom_clipped = _close_range_scene(
        1280, 720, 520, 686, 540, 58, 34, top_y=190, left_x=40, right_x=1120, include_top=True
    )
    face = detect_dock_face(bottom_clipped)
    assert face is not None
    np.testing.assert_allclose([face.left_contact_px, face.right_contact_px], [[520, 540], [686, 540]], atol=2)

    # Bottom + side-clipped ultra-close view (span ~0.18).
    both_clipped = _close_range_scene(
        1280, 720, 525, 755, 560, 78, 46, top_y=120, left_x=0, right_x=1280, include_top=True
    )
    face2 = detect_dock_face(both_clipped)
    assert face2 is not None
    np.testing.assert_allclose([face2.left_contact_px, face2.right_contact_px], [[525, 560], [755, 560]], atol=2)

    # Removing the top enclosure boundary must still be rejected.
    no_top = _close_range_scene(
        1280, 720, 520, 686, 540, 58, 34, top_y=190, left_x=40, right_x=1120, include_top=False
    )
    assert detect_dock_face(no_top) is None
