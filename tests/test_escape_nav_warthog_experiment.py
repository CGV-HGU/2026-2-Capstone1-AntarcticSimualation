from pathlib import Path


def test_escape_nav_experiment_is_isolated_from_scenario_runtime():
    launcher = Path("scripts/run_warthog_escape_nav_test.sh").read_text()
    runtime = Path("scripts/warthog_escape_nav_test.py").read_text()
    assert "tile_stream_warthog_ros2" not in launcher
    assert "CREVASSE_" not in launcher
    assert 'terrain_relative_path="assets/escape_nav/warthog_escape_nav_test.usda"' in runtime


def test_escape_nav_contract_topics_and_single_command_authority():
    adapter = Path("scripts/escape_nav_sensor_adapter.py").read_text()
    wrapper = Path("scripts/run_escape_nav_scratch.py").read_text()
    assert '"/camera/front/image_raw"' in adapter
    assert '"/livo/cloud"' in adapter
    assert '"/localization_pose"' in Path(
        "scripts/warthog_escape_nav_test.py"
    ).read_text()
    assert "module.HAS_UNITREE_API = False" in wrapper
    assert '"ESCAPE_NAV_EXP_ROOT"' in wrapper
    assert 'str(PROJECT_ROOT / "outputs" / "escape_nav_warthog")' in wrapper


def test_escape_nav_launcher_disables_vlm_but_keeps_geometric_control():
    launcher = Path("scripts/run_warthog_escape_nav_test.sh").read_text()
    wrapper = Path("scripts/run_escape_nav_scratch.py").read_text()
    assert "--no-vlm" in launcher
    assert "--timeout 40" in launcher
    assert "module.AutonomousNavigator.vlm_decision_loop = no_vlm_decision_loop" in wrapper
    assert "self.subgoal_u = 640" in wrapper
    assert "requests.post" not in wrapper


def test_escape_nav_usd_declares_integration_contract():
    usd = Path("assets/escape_nav/warthog_escape_nav_test.usda").read_text()
    assert "../ROS_terrain/testing_warthog.usd" in usd
    assert 'string commandTopic = "/cmd_vel"' in usd
    assert 'string controlAuthority = "ROS2 /cmd_vel only"' in usd


def test_tile_stream_escape_nav_copy_keeps_original_runtime_untouched():
    runtime_copy = Path("scripts/tile_stream_escape_nav.py").read_text()
    launcher = Path("scripts/run_tile_stream_escape_nav_2km.sh").read_text()
    goals = Path("config/escape_nav_warthog_2km_goals.yaml").read_text()
    assert "import tile_stream_warthog_ros2 as tile_runtime" in runtime_copy
    assert "tile_runtime._global_xy" in runtime_copy
    assert "_TILE_STREAM_DRIVE(warthog, wheel_indices, pressed_keys)" in runtime_copy
    assert 'TILE_STREAM_SPAWN_GLOBAL_X:-14500.0' in launcher
    assert 'TILE_STREAM_SPAWN_GLOBAL_Y:-4500.0' in launcher
    assert "--no-vlm" in launcher
    assert "ESCAPE_NAV_EXP_ROOT" in launcher
    assert "external/go2_ws_antarctica" in launcher
    assert "-u CREVASSE_AVOIDANCE_TEST" in launcher
    assert "-u CREVASSE_LONG_RUN" in launcher
    assert "-u SCENARIO_EVALUATION" in launcher
    assert "x_m: 2000.0" in goals
