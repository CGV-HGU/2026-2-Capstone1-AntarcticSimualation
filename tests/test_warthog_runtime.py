from pathlib import Path

from scripts.warthog_config import DEFAULT_CONFIG


def test_warthog_is_the_default_main_scene_and_robot_profile():
    assert DEFAULT_CONFIG.terrain_relative_path == "assets/ROS_terrain/testing_warthog.usd"
    assert DEFAULT_CONFIG.robot_relative_path == "assets/warthog/warthog.usd"
    assert DEFAULT_CONFIG.robot_prim_path == "/World/Robots/Warthog"
    assert DEFAULT_CONFIG.physics_scene_prim_path == "/World/physicScene"
    assert (
        DEFAULT_CONFIG.terrain_prim_path == "/World/environment/terrain"
    )
    assert DEFAULT_CONFIG.ros2_prim_path == "/World/ROS2"
    assert DEFAULT_CONFIG.chassis_relative_path == "base_link"
    assert DEFAULT_CONFIG.robot_name == "Warthog"
    assert DEFAULT_CONFIG.camera_translation == (0.75, 0.0, 0.62)
    assert DEFAULT_CONFIG.depth_camera_translation == (0.75, 0.0, 0.62)
    assert DEFAULT_CONFIG.focal_length == 10.0
    assert DEFAULT_CONFIG.depth_focal_length == 10.0
    assert DEFAULT_CONFIG.camera_orientation_xyz == (0.0, -95.0, -90.0)
    assert DEFAULT_CONFIG.depth_camera_orientation_xyz == (
        DEFAULT_CONFIG.camera_orientation_xyz
    )
    assert DEFAULT_CONFIG.imu_topic == "/imu/data"
    assert DEFAULT_CONFIG.imu_frame_id == "imu_link"
    assert DEFAULT_CONFIG.joint_state_topic == "/joint_states"
    assert DEFAULT_CONFIG.crevasse_detected_topic == "/crevasse/detected"
    assert DEFAULT_CONFIG.crevasse_scan_active_topic == "/crevasse/scan_active"
    assert DEFAULT_CONFIG.crevasse_scan_yaw_topic == "/crevasse/scan_yaw_degrees"


def test_warthog_has_four_differential_drive_wheels():
    assert DEFAULT_CONFIG.wheel_joint_names == (
        "front_left_wheel_joint",
        "front_right_wheel_joint",
        "rear_left_wheel_joint",
        "rear_right_wheel_joint",
    )


def test_warthog_drive_profile_has_a_sub_hardware_manual_speed_cap():
    assert DEFAULT_CONFIG.linear_speed == 4.0
    assert DEFAULT_CONFIG.terrain_static_friction == 0.50
    assert DEFAULT_CONFIG.terrain_dynamic_friction == 0.50
    assert DEFAULT_CONFIG.track_width == 1.6875
    assert DEFAULT_CONFIG.wheel_static_friction == 0.50
    assert DEFAULT_CONFIG.wheel_dynamic_friction == 0.50
    assert DEFAULT_CONFIG.wheel_turning_static_friction == 0.70
    assert DEFAULT_CONFIG.wheel_turning_dynamic_friction == 0.55
    assert DEFAULT_CONFIG.drive_acceleration_mps2 == 1.8
    assert DEFAULT_CONFIG.drive_braking_mps2 == 2.5
    assert DEFAULT_CONFIG.wheel_drive_damping == 10000.0
    assert DEFAULT_CONFIG.wheel_drive_max_torque_nm == 300.0
    assert DEFAULT_CONFIG.lateral_traction_damping_ns_per_m == 1800.0
    assert DEFAULT_CONFIG.lateral_traction_max_force_newtons == 1400.0
    assert DEFAULT_CONFIG.angular_speed_degrees == 34.0
    assert DEFAULT_CONFIG.high_speed_turn_degrees == 25.0
    assert DEFAULT_CONFIG.turn_in_place_activation_degrees_per_s == 2.0
    assert DEFAULT_CONFIG.turn_in_place_entry_speed_mps == 0.15
    assert DEFAULT_CONFIG.immediate_brake_on_stop is True
    assert DEFAULT_CONFIG.chassis_linear_damping == 0.35
    assert DEFAULT_CONFIG.chassis_angular_damping == 2.0
    assert DEFAULT_CONFIG.chassis_max_depenetration_velocity_mps == 2.0


def test_tile_stream_starts_on_the_container_and_crevasse_tile():
    assert DEFAULT_CONFIG.tile_stream_visual_load_radius_tiles == 2.2
    assert DEFAULT_CONFIG.tile_stream_visual_unload_radius_tiles == 2.4
    assert DEFAULT_CONFIG.tile_stream_visual_operations_per_update == 1
    assert DEFAULT_CONFIG.tile_stream_collision_window_width == 2
    assert (DEFAULT_CONFIG.tile_stream_spawn_x, DEFAULT_CONFIG.tile_stream_spawn_y) == (
        14500.0,
        4500.0,
    )


def test_warthog_runtime_applies_chassis_stability_limits():
    source = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    assert "PhysxSchema.PhysxRigidBodyAPI.Apply(chassis)" in source
    assert "CreateAngularDampingAttr" in source
    assert "CreateMaxAngularVelocityAttr" in source
    assert "CreateMaxDepenetrationVelocityAttr" in source
    assert "CreateEnableGyroscopicForcesAttr().Set(True)" in source


def test_warthog_runtime_limits_wheel_motors_and_tire_binding_scope():
    source = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    assert "def _configure_warthog_wheel_drives" in source
    assert "drive.CreateMaxForceAttr().Set(DEFAULT_CONFIG.wheel_drive_max_torque_nm)" in source
    assert "drive.CreateDampingAttr().Set(DEFAULT_CONFIG.wheel_drive_damping)" in source
    assert "for wheel_joint in DEFAULT_CONFIG.wheel_joint_names" in source
    assert "wheel_joint.removesuffix('_joint')}_link" in source
    assert "_configure_warthog_wheel_drives(stage)" in source
    assert "TERRAIN_TRACTION_MATERIAL_PATH" in source
    assert "WHEEL_TRACTION_MATERIAL_PATH" in source
    assert "def _ensure_terrain_traction_material" in source
    assert "def _ensure_wheel_traction_material" in source


def test_warthog_runtime_keeps_autonomous_turns_out_of_contact_mutation():
    source = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    tile_source = Path("scripts/tile_stream_warthog_ros2.py").read_text()
    assert "def _set_warthog_turning_traction" in source
    assert "wheel_turning_static_friction" in source
    assert "wheel_turning_dynamic_friction" in source
    # The optional material helper remains available for manual experiments,
    # but autonomous pivots must not rewrite contact friction mid-simulation.
    assert "runtime._set_warthog_turning_traction(" not in tile_source
    assert "_AUTONOMOUS_DRIVE_COMMAND.update_twist(" in tile_source


def test_crevasse_probe_keeps_its_down_angle_gravity_stabilized_on_slopes():
    source = Path("scripts/tile_stream_warthog_ros2.py").read_text()
    config = Path("scripts/warthog_config.py").read_text()
    assert "Keep the downward angle gravity-stabilized" in source
    assert "base_forward = transform.TransformDir(Gf.Vec3d(1.0, 0.0, 0.0))" in source
    assert "Gf.Vec3d(0.0, 0.0, -math.sin(down_angle))" in source
    assert "outer_guard_indices=(0, len(distances) - 1)" in source
    assert "downhill_pitch = math.atan2(" in source
    assert "crevasse_probe_downhill_compensation_gain" in config
    assert "crevasse_probe_max_down_angle_degrees" in config


def test_warthog_runtime_hides_only_stock_sensor_visuals():
    source = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    assert "_hide_warthog_builtin_sensor_visuals" in source
    assert 'sensor_terms = ("lidar", "laser", "camera", "realsense", "imu")' in source
    assert "imageable.MakeInvisible()" in source
    assert 'prim.GetAttribute("drawLines")' in source
    assert "draw_lines.Set(False)" in source


def test_warthog_runtime_binds_and_verifies_the_restored_tire_contacts():
    source = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    create_scene = source[source.index("def _create_scene()") : source.index("def _create_clock_graph")]
    assert "_restore_warthog_wheel_colliders(stage)" in create_scene
    assert "_apply_warthog_traction(stage)" in create_scene
    assert "_verify_warthog_tire_contacts(stage)" in create_scene
    assert 'material:binding:physics' in source
    assert "overlapping tire colliders produce nonphysical side forces" in source
    assert "len(colliders) != 1" in source


def test_straight_diagnostic_bypasses_avoidance_and_turn_commands():
    source = Path("scripts/tile_stream_warthog_ros2.py").read_text()
    assert "class WheelStraightDiagnostic" in source
    assert "equal-wheel forward 8 m -> hold -> equal-wheel reverse 8 m" in source
    assert "return 1.40, 1.40" in source
    assert "return -1.40, -1.40" in source


def test_warthog_runtime_creates_and_publishes_body_fixed_imu():
    source = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    assert "IMUSensor" in source
    assert '"imu_ros"' in source
    assert '"isaacsim.sensors.physics.IsaacReadIMU"' in source
    assert '"isaacsim.ros2.bridge.ROS2PublishImu"' in source
    assert "DEFAULT_CONFIG.imu_topic" in source
    assert "DEFAULT_CONFIG.imu_frame_id" in source


def test_warthog_runtime_publishes_wheel_joint_states():
    source = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    assert "_create_joint_state_graph" in source
    assert '"isaacsim.ros2.bridge.ROS2PublishJointState"' in source
    assert "DEFAULT_CONFIG.joint_state_topic" in source


def test_crevasse_detector_uses_robot_tf_for_detection():
    detector = Path("scripts/crevasse_detector.py").read_text()
    exporter = Path("scripts/export_crevasse_danger_zone.py").read_text()
    runtime = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    assert '"/crevasse/detected"' in detector
    assert "in_buffered_crevasse" in detector
    assert "DurabilityPolicy.TRANSIENT_LOCAL" in detector
    assert "self.map_publisher" not in detector
    assert 'COLLISION_PRIM = "/World/environment/terrain/Collision"' in exporter
    assert "ROS2PublishTransformTree" in runtime
    assert "_create_transform_tree_graph" in runtime


def test_tile_stream_probe_uses_event_driven_head_fan_scan():
    source = Path("scripts/tile_stream_warthog_ros2.py").read_text()
    assert "sensor_head_pivot" in source
    assert "AddRotateZOp" in source
    assert "def _begin_scan" in source
    assert "def _finish_scan_step" in source
    assert "scan_heading = forward_xy * math.cos(yaw) + left_xy * math.sin(yaw)" in source
    assert "scan_heading * math.cos(down_angle)" in source
    assert "crevasse_scan_active_topic" in source
    assert "crevasse_scan_yaw_topic" in source


def test_tile_stream_has_an_opt_in_sensor_gated_avoidance_demonstration():
    source = Path("scripts/tile_stream_warthog_ros2.py").read_text()
    launcher = Path("scripts/run_crevasse_avoidance_test.sh").read_text()
    assert 'os.environ.get("CREVASSE_AVOIDANCE_TEST") == "1"' in source
    assert "_apply_crevasse_avoidance_test_drive" in source
    assert "probe_detected=_CREVASSE_RAY_PROBE.detected" in source
    assert "probe_scanning=_CREVASSE_RAY_PROBE.scanning" in source
    assert "probe_scan_confirmed=_CREVASSE_RAY_PROBE.scan_confirmed" in source
    assert "CrevasseAvoidanceRunLogger" in source
    assert "CrevasseFallDetector" in source
    assert '"crevasse_fall"' in source
    assert "CREVASSE_AVOIDANCE_TEST=1" in launcher
    assert "plot_crevasse_avoidance_run.py" in launcher


def test_imu_debug_rviz_uses_the_imu_frame_without_map_or_tf_dependencies():
    config = Path("rviz/imu_only.rviz").read_text()
    launcher = Path("scripts/run_imu_rviz.sh").read_text()
    assert "Fixed Frame: imu_link" in config
    assert "Value: /imu/data" in config
    assert "rviz_imu_plugin/Imu" in config
    assert "imu_only.rviz" in launcher


def test_terrain_replacement_uses_visual_collision_and_container_assets():
    source = Path("scripts/replace_terrain_with_ver4.py").read_text()
    assert 'VISUAL_ASSET = PROJECT_ROOT / "assets/no_cre_visual_mesh.usdc"' in source
    assert "assets/collision_mesh.usdc" in source
    assert "assets/container_mesh.usdc" in source
    assert 'terrain.SetChildrenReorder(["Visual", "Collision", "Containers"])' in source
    assert "UsdPhysics.CollisionAPI.Apply(mesh)" in source
    assert "UsdGeom.Imageable(collision).MakeInvisible()" in source
    assert "COLLISION_TRANSLATION = Gf.Vec3d(0.0, 0.0, 0.0)" in source
    assert ").Set(COLLISION_TRANSLATION)" in source
    assert "UsdGeom.Imageable(containers).MakeVisible()" in source
    assert 'VISUAL_MATERIAL_PATH = "/World/materials/TerrainOmniPBR"' in source
    assert 'shader.SetSourceAsset(Sdf.AssetPath("OmniPBR.mdl"), "mdl")' in source
    assert "UsdShade.MaterialBindingAPI.Apply(visual).Bind(" in source
    assert "UsdShade.Tokens.strongerThanDescendants" in source
    assert 'legacy_render_path = "/World/environment/render"' in source
    assert "_apply_container_material_fallback" in source
    assert "_disable_embedded_environment_lights" in source
    assert 'prim.GetName().lower() == "env_light"' in source
    assert '"Container_Mat"' in source




def test_runtime_uses_the_isaac_visible_in_primary_ray_attribute_for_hdr_sky():
    source = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    assert '"visibleInPrimaryRay", Sdf.ValueTypeNames.Bool' in source
    assert '"inputs:visibleInPrimaryRay"' in source
    assert "dome.GetTextureFileAttr().Set" in source
    assert "dome.GetTextureFormatAttr().Set(UsdLux.Tokens.latlong)" in source
    assert '"/rtx/post/backgroundZeroAlpha/enabled", False' in source
    assert '"/rtx/background/source/type", 0' in source
    assert '"/rtx/materialDb/syncLoads", True' in source


def test_wheel_status_relay_publishes_rviz_2d_overlay_text():
    source = Path("scripts/wheel_status_rviz.py").read_text()
    assert "rviz_2d_overlay_msgs.msg import OverlayText" in source
    assert '"/warthog/wheel_status_overlay"' in source
    assert "OverlayText.TOP" in source


def test_robot_camera_viewport_transform_is_locked():
    source = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    assert '"omni:kit:cameraLock"' in source
    assert "GetFocalLengthAttr().Set(focal_length)" in source
    assert "UsdGeom.Imageable(camera_prim).MakeVisible()" in source


def test_startup_view_frames_warthog_in_standard_perspective():
    source = Path("scripts/warthog_rgb_depth_ros2.py").read_text()
    config = Path("scripts/warthog_config.py").read_text()
    assert "def _set_startup_perspective_view" in source
    assert "def _create_third_person_camera" in source
    assert "camera_third_person" in source
    assert 'viewport.camera_path = "/OmniverseKit_Persp"' in source
    assert "set_camera_view(" in source
    assert "warthog.get_world_pose()" in source
    assert "third_person_camera_target" in config
    assert "camera_look_at_quaternion" in source
    assert "def _create_cinematic_camera" in source
    assert "camera_cinematic_rear_right" in source
    assert "cinematic_camera_translation" in config


def test_static_sensor_tf_publishes_all_sensor_frames():
    source = Path("scripts/static_sensor_tf.py").read_text()
    assert "StaticTransformBroadcaster" in source
    assert 'transform.header.frame_id = "base_link"' in source
    assert "DEFAULT_CONFIG.frame_id" in source
    assert "DEFAULT_CONFIG.depth_frame_id" in source
    assert "DEFAULT_CONFIG.depth_camera_orientation_xyz" in source
    assert "DEFAULT_CONFIG.imu_frame_id" in source
    assert "WHEEL_FRAMES" in source
    assert "TransformBroadcaster" in source
    assert 'DEFAULT_CONFIG.joint_state_topic' in source
