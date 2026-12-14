from pathlib import Path

from scripts.warthog_config import DEFAULT_CONFIG


def test_rviz_profile_uses_default_image_topics():
    rgb_depth_profile = Path("rviz/rgb_depth_camera.rviz").read_text()
    assert DEFAULT_CONFIG.image_topic in rgb_depth_profile
    assert DEFAULT_CONFIG.depth_image_topic in rgb_depth_profile
    assert "rviz_default_plugins/Image" in rgb_depth_profile
    assert "Isaac Sim Depth" in rgb_depth_profile
    assert "rviz_imu_plugin/Imu" in rgb_depth_profile
    assert "/imu/data" in rgb_depth_profile
    assert "Warthog Wheel Status" in rgb_depth_profile
    assert "rviz_2d_overlay_plugins/TextOverlay" in rgb_depth_profile
    assert "/warthog/wheel_status_overlay" in rgb_depth_profile


def test_hdr_sky_asset_is_packaged():
    assert Path(DEFAULT_CONFIG.hdr_relative_path).is_file()


def test_warthog_usd_is_the_active_robot_asset():
    assert Path(DEFAULT_CONFIG.robot_relative_path).is_file()


def test_warthog_experiment_assets_are_packaged_separately():
    assert Path("assets/warthog/warthog.urdf").is_file()
    assert Path("assets/warthog/warthog.usd").is_file()
    assert Path("assets/ROS_terrain/testing_warthog.usd").is_file()
    launcher = Path("scripts/open_warthog_scene.py").read_text()
    assert '"open_usd": str(SCENE_PATH)' in launcher
    assert '"create_new_stage": False' in launcher
    assert 'WARTHOG_PATH = "/World/Robots/Warthog"' in launcher
    assert "set_camera_view(" in launcher


def test_readme_contains_launch_and_verification_commands():
    readme = Path("README.md").read_text()
    assert "scripts/run_rgb_camera.sh" in readme
    assert "ros2 topic hz /camera/color/image_raw" in readme
    assert "ros2 topic hz /camera/depth/image_raw" in readme
    assert "scripts/run_rviz.sh" in readme
    assert "assets/ROS_terrain/testing_warthog.usd" in readme
    assert "Terrain bounds:" in readme
    assert "로봇 전방" in readme
    assert "assets/hdri/snowscape-with-clouds-skydome_2K_1fe0b7fa-a3ab-4ad5-a141-2210689aee08.exr" in readme
    assert "/World/light/SunLight" in readme
    assert "35" in readme
    assert "assets/warthog/warthog.usd" in readme
    assert "W/A/S/D" in readme
    assert "/World/Robots/Warthog/base_link" in readme
