import numpy as np

from scripts.rgbd_obstacle_gate import RgbdObstacleGate, RgbdObstacleGateConfig


def _gate(confirm_frames=2):
    return RgbdObstacleGate(
        RgbdObstacleGateConfig(
            near_clip_m=0.3,
            stop_distance_m=8.0,
            roi_column_fraction=0.5,
            roi_row_start_fraction=0.12,
            roi_row_end_fraction=0.62,
            min_pixel_fraction=0.02,
            confirm_frames=confirm_frames,
        )
    )


INTRINSICS = np.array(((80.0, 0.0, 50.0), (0.0, 80.0, 50.0), (0.0, 0.0, 1.0)))


def test_depth_gate_ignores_distant_snow_and_near_bottom_pixels():
    gate = _gate()
    depth = np.full((100, 100), 20.0, dtype=np.float32)
    # Near snow below the ROI must not look like a vertical obstacle.
    depth[70:95, 35:65] = 2.0
    assert not gate.update(depth, INTRINSICS)
    assert not gate.detected


def test_depth_gate_removes_a_close_sloped_ground_plane():
    gate = _gate(confirm_frames=1)
    depth = np.full((100, 100), np.inf, dtype=np.float32)
    # Camera-coordinate plane y=1 m.  It becomes close in the lower image on
    # a slope but is still one coherent ground plane, not a container.
    rows = np.arange(54, 100)
    depth[54:, :] = (80.0 / (rows - 50.0))[:, None]
    assert not gate.update(depth, INTRINSICS)
    assert gate.ground_plane_available


def test_depth_gate_requires_a_coherent_close_object_in_two_frames():
    gate = _gate(confirm_frames=2)
    depth = np.full((100, 100), 20.0, dtype=np.float32)
    # A container-like vertical patch lies inside the centre ROI.
    depth[25:45, 40:60] = 5.0
    assert not gate.update(depth, INTRINSICS)
    assert gate.update(depth, INTRINSICS)
    assert gate.detected
    assert gate.nearest_distance_m == 5.0


def test_depth_gate_resets_when_the_close_object_leaves_view():
    gate = _gate(confirm_frames=1)
    depth = np.full((100, 100), 20.0, dtype=np.float32)
    depth[25:45, 40:60] = 5.0
    assert gate.update(depth, INTRINSICS)
    assert not gate.update(np.full((100, 100), 20.0, dtype=np.float32), INTRINSICS)
    assert gate.nearest_distance_m is None
