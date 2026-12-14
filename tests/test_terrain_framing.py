import math

import pytest

from scripts.terrain_framing import calculate_top_down_framing


def test_symmetric_fov_frames_larger_horizontal_extent():
    result = calculate_top_down_framing(
        size_x=20.0,
        size_y=10.0,
        size_z=3.0,
        max_z=4.0,
        horizontal_fov=math.radians(90.0),
        vertical_fov=math.radians(90.0),
        margin=1.15,
    )
    assert result.camera_z == pytest.approx(15.5)
    assert result.near_clip == pytest.approx(0.115)
    assert result.far_clip == pytest.approx(15.65)


def test_narrow_vertical_fov_can_limit_camera_distance():
    result = calculate_top_down_framing(
        size_x=10.0,
        size_y=20.0,
        size_z=2.0,
        max_z=7.0,
        horizontal_fov=math.radians(90.0),
        vertical_fov=math.radians(60.0),
        margin=1.0,
    )
    expected_distance = 10.0 / math.tan(math.radians(30.0))
    assert result.camera_z == pytest.approx(7.0 + expected_distance)


@pytest.mark.parametrize(
    "overrides",
    [
        {"size_x": 0.0},
        {"size_y": -1.0},
        {"size_z": 0.0},
        {"horizontal_fov": 0.0},
        {"vertical_fov": math.pi},
        {"margin": 0.9},
    ],
)
def test_invalid_framing_inputs_are_rejected(overrides):
    values = {
        "size_x": 10.0,
        "size_y": 10.0,
        "size_z": 2.0,
        "max_z": 2.0,
        "horizontal_fov": math.radians(90.0),
        "vertical_fov": math.radians(60.0),
        "margin": 1.15,
    }
    values.update(overrides)
    with pytest.raises(ValueError):
        calculate_top_down_framing(**values)
