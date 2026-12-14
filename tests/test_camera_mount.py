import pytest

from scripts.camera_mount import camera_look_at_quaternion, euler_xyz_quaternion
from scripts.warthog_config import WARTHOG_RUNTIME_CAMERA_ORIENTATION_XYZ


def test_third_person_euler_uses_isaac_sim_xyz_orient_order():
    quaternion = euler_xyz_quaternion(0.0, -95.0, -90.0)
    assert quaternion == pytest.approx(
        (
            0.4777144171082609,
            0.5213338044735969,
            -0.5213338044735969,
            -0.47771441710826085,
        )
    )


def test_zero_euler_is_identity_orientation():
    assert euler_xyz_quaternion(0.0, 0.0, 0.0) == pytest.approx((1.0, 0.0, 0.0, 0.0))


def test_warthog_runtime_camera_euler_matches_completed_camera_view():
    quaternion = euler_xyz_quaternion(*WARTHOG_RUNTIME_CAMERA_ORIENTATION_XYZ)
    assert quaternion == pytest.approx(
        (
            0.4777144171082609,
            0.5213338044735969,
            -0.5213338044735969,
            -0.47771441710826085,
        )
    )


def test_chase_camera_look_at_maps_its_negative_z_axis_to_the_target():
    # Looking from -X to the origin with world +Z up maps local camera -Z to
    # world +X while preserving an upright image plane.
    assert camera_look_at_quaternion((-7.0, 0.0, 0.0), (0.0, 0.0, 0.0)) == pytest.approx(
        (-0.5, -0.5, 0.5, 0.5)
    )
