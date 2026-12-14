import math

import pytest

from scripts.lighting import sun_ray_direction


def test_overhead_sun_rays_point_down():
    assert sun_ray_direction(90.0, 0.0) == pytest.approx((0.0, 0.0, -1.0))


def test_horizon_north_sun_rays_point_south():
    assert sun_ray_direction(0.0, 0.0) == pytest.approx((0.0, -1.0, 0.0))


def test_antarctic_sun_direction_is_normalized():
    direction = sun_ray_direction(35.0, 30.0)
    length = math.sqrt(sum(component * component for component in direction))
    assert length == pytest.approx(1.0)
    assert direction[2] == pytest.approx(-math.sin(math.radians(35.0)))
