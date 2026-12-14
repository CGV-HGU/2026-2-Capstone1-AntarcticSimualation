from pathlib import Path

from scripts.warthog_config import (
    WARTHOG_RUNTIME_CAMERA_ORIENTATION_XYZ,
    WARTHOG_CONFIG,
)


def test_warthog_uses_its_separate_scene_and_articulation_root():
    assert WARTHOG_CONFIG.terrain_relative_path == (
        "assets/ROS_terrain/testing_warthog.usd"
    )
    assert WARTHOG_CONFIG.robot_relative_path == "assets/warthog/warthog.usd"
    assert WARTHOG_CONFIG.robot_prim_path == "/World/Robots/Warthog"
    assert WARTHOG_CONFIG.articulation_prim_path == (
        "/World/Robots/Warthog/base_link"
    )


def test_warthog_has_the_complete_ros_sensor_suite():
    assert WARTHOG_CONFIG.image_topic == "/camera/color/image_raw"
    assert WARTHOG_CONFIG.depth_image_topic == "/camera/depth/image_raw"
    assert WARTHOG_CONFIG.imu_topic == "/imu/data"
    assert WARTHOG_CONFIG.joint_state_topic == "/joint_states"
    assert WARTHOG_CONFIG.camera_translation == (0.75, 0.0, 0.62)
    assert WARTHOG_CONFIG.depth_camera_translation == (0.75, 0.0, 0.62)
    assert WARTHOG_CONFIG.focal_length == 10.0
    assert WARTHOG_CONFIG.depth_focal_length == 10.0
    assert WARTHOG_CONFIG.camera_orientation_xyz == (0.0, -95.0, -90.0)
    assert (
        WARTHOG_CONFIG.depth_camera_orientation_xyz
        == WARTHOG_CONFIG.camera_orientation_xyz
    )
    assert (
        WARTHOG_CONFIG.camera_orientation_xyz
        == WARTHOG_RUNTIME_CAMERA_ORIENTATION_XYZ
    )
    assert (WARTHOG_CONFIG.spawn_x, WARTHOG_CONFIG.spawn_y) == (
        211.737,
        947.251,
    )
    assert WARTHOG_CONFIG.spawn_z == 182.77


def test_crevasse_fan_scan_profile_returns_the_head_forward():
    assert WARTHOG_CONFIG.crevasse_probe_scan_angles_degrees[0] < 0.0
    assert WARTHOG_CONFIG.crevasse_probe_scan_angles_degrees[-1] == 0.0
    assert max(WARTHOG_CONFIG.crevasse_probe_scan_angles_degrees) == 45.0
    assert WARTHOG_CONFIG.crevasse_probe_scan_dwell_seconds == 0.25


def test_warthog_launcher_selects_full_ros_runtime():
    launcher = Path("scripts/run_warthog_scene.sh").read_text()
    runtime = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    assert 'exec "${script_dir}/run_rgb_camera.sh"' in launcher
    assert 'exec "${script_dir}/run_rgb_camera.sh"' in launcher
    assert "_create_robot_cameras" in runtime
    assert "_create_imu_sensor" in runtime
    assert "_create_joint_state_graph" in runtime
    assert "_create_transform_tree_graph" in runtime
    assert "Drive reversal check passed:" in runtime


def test_runtime_reuses_the_authored_spawn_transform_and_robot_reference():
    runtime = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    assert "robot_was_composed = warthog_prim.IsValid()" in runtime
    assert "if not robot_was_composed:" in runtime
    assert 'spawn_op_name = "xformOp:translate:spawn"' in runtime
    assert "warthog_xform.GetOrderedXformOps()" in runtime
    assert "if spawn_op is None:" in runtime
