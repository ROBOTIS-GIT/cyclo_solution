import cv2
import numpy as np

from ffw_vision.overlay import FONT, put_text_cw


def test_put_text_cw_reads_upright_in_ccw_view():
    text, org, thickness = '#1 0.92', (300, 200), 1
    image = np.zeros((480, 640, 3), np.uint8)
    put_text_cw(image, text, org, FONT, 0.8, (0, 255, 0), thickness)
    (_, height), baseline = cv2.getTextSize(text, FONT, 0.8, thickness)
    pad = thickness + 1
    tall = height + baseline + 2 * pad
    expected = np.zeros((640, 480, 3), np.uint8)
    cv2.putText(expected, text, (org[1] + pad, 639 - org[0] - (tall - 1) + height + pad),
                FONT, 0.8, (0, 255, 0), thickness)
    assert np.array_equal(cv2.rotate(image, cv2.ROTATE_90_COUNTERCLOCKWISE), expected)


def test_put_text_cw_stays_inside_image():
    image = np.zeros((480, 640, 3), np.uint8)
    for org in [(-50, -50), (10_000, 10_000)]:
        put_text_cw(image, 'x' * 200, org, FONT, 0.9, (255, 255, 255), 1)
    assert image.any()
