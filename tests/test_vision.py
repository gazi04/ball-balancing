import pytest

from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.vision import make_transform, pixels_to_mm

CORNERS = [[39, 45], [596, 35], [600, 392], [22, 394]]  # TL, TR, BR, BL


def cfg_with(corners):
    return {**DEFAULT_CONFIG, "corners_px": corners}


def test_no_transform_without_four_corners():
    assert make_transform(cfg_with(CORNERS[:3])) is None


@pytest.mark.parametrize(
    "corner, expected",
    list(zip(CORNERS, [(-125, -125), (125, -125), (125, 125), (-125, 125)])),
)
def test_corners_map_to_plate_edges(corner, expected):
    t = make_transform(cfg_with(CORNERS))
    assert pixels_to_mm(t, *corner) == pytest.approx(expected, abs=1e-3)


def test_axis_directions():
    t = make_transform(cfg_with(CORNERS))
    x0, y0 = pixels_to_mm(t, 300, 220)
    x_right, _ = pixels_to_mm(t, 400, 220)
    _, y_down = pixels_to_mm(t, 300, 300)
    assert x_right > x0  # +X toward the right edge
    assert y_down > y0  # +Y toward the image bottom (plate front)
