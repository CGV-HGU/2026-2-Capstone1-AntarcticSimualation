import numpy as np

from scripts.lateral_traction import bounded_lateral_damping_force


def test_lateral_damper_leaves_forward_velocity_unforced_at_identity():
    force, lateral_speed = bounded_lateral_damping_force(
        (4.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), 1800.0, 1400.0
    )
    assert lateral_speed == 0.0
    assert np.allclose(force, (0.0, 0.0, 0.0))


def test_lateral_damper_opposes_and_caps_only_lateral_velocity():
    force, lateral_speed = bounded_lateral_damping_force(
        (3.0, 2.0, 0.0), (1.0, 0.0, 0.0, 0.0), 1800.0, 1400.0
    )
    assert lateral_speed == 2.0
    assert np.allclose(force, (0.0, -1400.0, 0.0))
