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
