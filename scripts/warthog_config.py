"""Robot profiles for the Isaac Sim RGB/depth ROS 2 runtime."""

from dataclasses import dataclass


WARTHOG_RUNTIME_CAMERA_ORIENTATION_XYZ = (0.0, -95.0, -90.0)


@dataclass(frozen=True)
class CameraConfig:
    """Settings shared by the Isaac Sim runtime and local tests."""

    image_topic: str = "/camera/color/image_raw"
    camera_info_topic: str = "/camera/color/camera_info"
    depth_image_topic: str = "/camera/depth/image_raw"
    depth_camera_info_topic: str = "/camera/depth/camera_info"
    imu_topic: str = "/imu/data"
    joint_state_topic: str = "/joint_states"
    clock_topic: str = "/clock"
    crevasse_detected_topic: str = "/crevasse/detected"
    crevasse_range_topic: str = "/crevasse/raycast_distance"
    crevasse_scan_active_topic: str = "/crevasse/scan_active"
    crevasse_scan_yaw_topic: str = "/crevasse/scan_yaw_degrees"
    crevasse_probe_arm_length_m: float = 1.25
    crevasse_probe_mount_height_m: float = 0.48
    crevasse_probe_down_angle_degrees: float = 35.0
    # Uphill pitch never lifts the gravity-stabilized rays.  On a downhill
    # grade only, add a bounded downward tilt so a continuous slope is not
    # mistaken for a max-range void.
    crevasse_probe_downhill_compensation_gain: float = 0.80
    crevasse_probe_max_down_angle_degrees: float = 65.0
    # The long-run driver must have enough time to brake and reverse before a
    # loss of support.  This remains a short-range ground probe, not lidar.
    crevasse_probe_max_distance_m: float = 15.0
    crevasse_probe_jump_threshold_m: float = 0.9
    # A wheel-edge guard must change abruptly in one forward sample; gradual
    # range growth is a continuous downhill grade, not a one-wheel void.
    crevasse_probe_outer_guard_step_threshold_m: float = 0.30
    # Five parallel ground rays span the wheel envelope.  The outer pair sits
    # outside the +/-0.57 m wheel-centre track so an edge under one wheel is
    # seen before that wheel can enter the crevasse.
    crevasse_probe_lateral_offsets_m: tuple[float, ...] = (-0.75, -0.38, 0.0, 0.38, 0.75)
    # A safety event pans the head from left to right and returns it to its
    # normal forward-looking pose.  The same five physical rays are used at
    # each heading; this is deliberately not a permanent spinning lidar.
    crevasse_probe_scan_angles_degrees: tuple[float, ...] = (
        -45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0, 30.0, 15.0, 0.0,
    )
    crevasse_probe_scan_dwell_seconds: float = 0.25
    frame_id: str = "camera_rgb"
    depth_frame_id: str = "camera_depth"
    imu_frame_id: str = "imu_link"
    # Production ROS RGB and depth streams.  720p materially improves visual
    # detail while remaining a practical first step before considering 1080p.
    width: int = 1280
    height: int = 720
    publish_hz: int = 30
    focal_length: float = 10.0
    depth_focal_length: float = 10.0
    depth_near_clip_m: float = 0.3
    depth_far_clip_m: float = 40.0
    # RGB-D obstacle gate for autonomous runs.  Only the central upper/middle
    # part of the forward image is evaluated, excluding the near snow in the
    # lower image.  A container must occupy a small coherent area in at least
    # two depth frames before it can stop the rover.
    rgbd_obstacle_stop_distance_m: float = 8.0
    rgbd_obstacle_roi_column_fraction: float = 0.50
    rgbd_obstacle_roi_row_start_fraction: float = 0.12
    rgbd_obstacle_roi_row_end_fraction: float = 0.62
    rgbd_obstacle_min_pixel_fraction: float = 0.008
    rgbd_obstacle_confirm_frames: int = 2
    headless: bool = False
    terrain_relative_path: str = "assets/ROS_terrain/testing_warthog.usd"
    framing_margin: float = 1.15
    tile_stream_relative_path: str = "tile_stream_50km"
    tile_stream_start_x: int = 1
    tile_stream_start_y: int = 1
    # Visual terrain is selected by intersection with this robot-centred circle,
    # expressed in tile lengths rather than a fixed world-metre threshold.
    tile_stream_visual_load_radius_tiles: float = 2.2
    # Keep a small outer hysteresis ring so minor steering or position jitter
    # cannot repeatedly load/unload the same visual tile.
    tile_stream_visual_unload_radius_tiles: float = 2.4
    tile_stream_visual_operations_per_update: int = 1
    tile_stream_tile_size_m: float = 1000.0
    tile_stream_collision_window_width: int = 2
    tile_stream_collision_prefetch_m: float = 150.0
    # x0001_y0001: a ~9 degree approach surface, 30 m before its interior
    # crevasse rim.  This is the normal interactive tile-stream start, not an
    # autonomous-run route.
    tile_stream_spawn_x: float = 400.3
    tile_stream_spawn_y: float = 204.6
    # This finite, compressed 4K equirectangular EXR is safe for RTX Realtime.
    hdr_relative_path: str = "assets/hdri/snowscape-with-clouds-skydome_2K_1fe0b7fa-a3ab-4ad5-a141-2210689aee08.exr"
    dome_intensity: float = 500.0
    sun_intensity: float = 500.0
    sun_angular_diameter_degrees: float = 0.5
    sun_elevation_degrees: float = 35.0
    sun_azimuth_degrees: float = 30.0
    # Resolved below the project root at runtime.
    robot_relative_path: str = "assets/warthog/warthog.usd"
    world_prim_path: str = "/World"
    physics_scene_prim_path: str = "/World/physicScene"
    terrain_prim_path: str = "/World/environment/terrain"
    terrain_tiles_prim_path: str = "/World/environment/tiles"
    robots_prim_path: str = "/World/Robots"
    ros2_prim_path: str = "/World/ROS2"
    cmd_vel_topic: str = "/cmd_vel"
    cmd_vel_timeout_s: float = 0.5
    materials_prim_path: str = "/World/materials"
    light_prim_path: str = "/World/light"
    # The terrain USD contains a legacy /World/Robots/Warthog.  Use a clean
    # sibling so the packaged robot can be referenced without inheriting it.
    robot_prim_path: str = "/World/Robots/WarthogFresh"
    chassis_relative_path: str = "base_link"
    wheel_joint_names: tuple[str, ...] = (
        "front_left_wheel_joint",
        "front_right_wheel_joint",
        "rear_left_wheel_joint",
        "rear_right_wheel_joint",
    )
    wheel_radius: float = 0.3
    # This is the calibrated effective separation used by Clearpath's own
    # Warthog diff-drive controller: 1.5 m × 1.125 multiplier.  The physical
    # rocker-pivot spacing is 1.13642 m, but it underestimates the yaw moment
    # of a four-wheel skid-steer platform with passive articulation.
    track_width: float = 1.6875
    spawn_x: float = 211.737
    spawn_y: float = 947.251
    spawn_z: float = 182.77
    # Face the nearby x0001_y0001 crevasse rim from the default start point.
    spawn_yaw_degrees: float = -45.0
    # Move both sensors slightly forward/up from the chassis; orientation is unchanged.
    camera_translation: tuple[float, float, float] = (0.75, 0.0, 0.62)
    depth_camera_translation: tuple[float, float, float] = (0.75, 0.0, 0.62)
    # GUI-only chase view: behind and above the chassis, aimed along its
    # forward direction and slightly down toward the immediate terrain.
    third_person_camera_translation: tuple[float, float, float] = (-7.0, 0.0, 3.5)
    third_person_camera_target: tuple[float, float, float] = (1.0, 0.0, 0.55)
    third_person_camera_focal_length: float = 18.0
    # Separate viewport-only shot for screen recording: rear-right and high
    # enough to show both terrain grade and the panning crevasse probe.
    # Lower and farther out on the right side so the under-chassis sensor head
    # and its green/amber/red indicator remain visible during a slope climb.
    cinematic_camera_translation: tuple[float, float, float] = (-8.0, -11.0, 2.4)
    cinematic_camera_target: tuple[float, float, float] = (1.45, 0.0, -0.05)
    cinematic_camera_focal_length: float = 16.0
    # Matches the completed Warthog ROS RGB/depth runtime camera view.
    camera_orientation_xyz: tuple[
        float, float, float
    ] = WARTHOG_RUNTIME_CAMERA_ORIENTATION_XYZ
    depth_camera_orientation_xyz: tuple[
        float, float, float
    ] = WARTHOG_RUNTIME_CAMERA_ORIENTATION_XYZ
    # Clearpath rates the physical Warthog at 18 km/h (5.0 m/s).  The manual
    # simulator cap is set to 4.0 m/s (14.4 km/h), below that hardware limit.
    # Autonomous controllers retain their separate 2.0 m/s cruise speed.
    linear_speed: float = 4.0
    drive_acceleration_mps2: float = 1.8
    drive_braking_mps2: float = 2.5
    # On level terrain the previous 120 N m cap repeatedly saturated during
    # a pivot, leaving all four measured wheel velocities different even
    # under one common command.  This made the simulated skid-steer vehicle
    # continue with a lateral component after a turn.  A 300 N m finite cap
    # per 0.30 m wheel is still below an unbounded servo and lets tyre/snow
    # traction, rather than motor starvation, limit the motion.
    wheel_drive_damping: float = 10000.0
    wheel_drive_max_torque_nm: float = 300.0
    # The physical platform is a 4x4 skid-steer vehicle: it must retain some
    # lateral tyre slip to rotate.  At the 2 m/s autonomy limit, 0.60 rad/s
    # at low speed and 0.45 rad/s while rolling are controllable rather than
    # pivot-turn impulses.
    angular_speed_degrees: float = 34.0
    high_speed_turn_degrees: float = 25.0
    angular_acceleration_degrees_per_s2: float = 45.0
    # The rover never combines intentional forward/reverse motion with a
    # steering request.  A low threshold catches even modest heading errors;
    # the command layer waits for residual yaw to decay before moving again.
    turn_in_place_activation_degrees_per_s: float = 2.0
    turn_in_place_entry_speed_mps: float = 0.15
    # Stop or stop-turn requests send zero wheel targets in the same physics
    # frame.  The finite motor torque still governs the physical stop length.
    immediate_brake_on_stop: bool = True
    # Chassis-body PhysX stabilization.  These do not change the commanded
    # top speed; they dissipate the excessive spin and contact rebound that
    # otherwise keep an overturned rover tumbling on sloped terrain.
    chassis_linear_damping: float = 0.35
    chassis_angular_damping: float = 2.0
    chassis_max_angular_velocity_degrees: float = 100.0
    chassis_max_depenetration_velocity_mps: float = 2.0
    # Packed-snow terrain contact stays high and fixed.  It is intentionally
    # distinct from the wheel material: reducing terrain friction for a pivot
    # previously turned the entire slope into an ice surface.
    # The x0001 demonstration approach is about a 9 degree packed-snow
    # grade.  The previous 0.50/0.50 ground material allowed the original
    # Warthog tyre material to lose longitudinal traction before its motors
    # could climb it.  This raises *ground* grip only; wheel geometry,
    # commands and turn logic are unchanged.
    terrain_static_friction: float = 0.85
    terrain_dynamic_friction: float = 0.70
    # Normal straight-running tyre contact.  Firmer than the former
    # 0.90/0.75 pair so the rover cannot crab on nearly level snow after a
    # pivot.
    wheel_static_friction: float = 0.50
    wheel_dynamic_friction: float = 0.50
    # PhysX material friction is isotropic, while skid steering requires some
    # lateral tyre scrub.  This must remain close to normal packed-snow grip:
    # the former 0.70/0.55 setting let a completed pivot retain an old
    # sideways contact direction, so the next straight command crabbed across
    # the snow.  Turning is slowed in the autonomy controller instead of
    # simulating an ice surface.
    wheel_turning_static_friction: float = 0.70
    wheel_turning_dynamic_friction: float = 0.55
    # A stationary crevasse survey pivots considerably more slowly than a
    # normal manoeuvre.  Retain more longitudinal hold on a slope while still
    # allowing the lateral tyre scrub required by skid steering.
    wheel_survey_static_friction: float = 0.90
    wheel_survey_dynamic_friction: float = 0.75
    wheel_turning_activation_degrees_per_s: float = 2.0
    # Extra anisotropic tyre behaviour.  PhysX material friction is isotropic,
    # so a bounded chassis-local lateral damper suppresses residual crab motion
    # without overwriting forward/reverse velocity or yaw dynamics.
    lateral_traction_damping_ns_per_m: float = 10000.0
    lateral_traction_max_force_newtons: float = 5000.0
    robot_name: str = "Warthog"
    articulation_relative_path: str = "base_link"
    wheel_frames: tuple[tuple[str, str, float, float, float], ...] = (
        ("front_left_wheel_joint", "front_left_wheel", 0.457367, 0.56821, 0.012023),
        ("front_right_wheel_joint", "front_right_wheel", 0.457367, -0.56821, 0.012023),
        ("rear_left_wheel_joint", "rear_left_wheel", -0.457367, 0.56821, 0.012023),
        ("rear_right_wheel_joint", "rear_right_wheel", -0.457367, -0.56821, 0.012023),
    )

    @property
    def articulation_prim_path(self) -> str:
        if not self.articulation_relative_path:
            return self.robot_prim_path
        return f"{self.robot_prim_path}/{self.articulation_relative_path}"

    def validate(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("camera width and height must be positive")
        if self.publish_hz <= 0 or 60 % self.publish_hz != 0:
            raise ValueError("publish_hz must be a positive divisor of 60")
        if self.focal_length <= 0 or self.depth_focal_length <= 0:
            raise ValueError("camera focal lengths must be positive")
        if not 0 < self.depth_near_clip_m < self.depth_far_clip_m:
            raise ValueError("depth clip range must satisfy 0 < near < far")
        if not self.depth_near_clip_m < self.rgbd_obstacle_stop_distance_m <= self.depth_far_clip_m:
            raise ValueError("RGB-D obstacle stop distance must lie within depth clipping range")
        if not 0 < self.rgbd_obstacle_roi_column_fraction <= 1.0:
            raise ValueError("RGB-D obstacle ROI column fraction must be in (0, 1]")
        if not 0 <= self.rgbd_obstacle_roi_row_start_fraction < self.rgbd_obstacle_roi_row_end_fraction <= 1.0:
            raise ValueError("RGB-D obstacle ROI row fractions must satisfy 0 <= start < end <= 1")
        if not 0 < self.rgbd_obstacle_min_pixel_fraction <= 1.0:
            raise ValueError("RGB-D obstacle minimum pixel fraction must be in (0, 1]")
        if self.rgbd_obstacle_confirm_frames <= 0:
            raise ValueError("RGB-D obstacle confirmation frames must be positive")

        for name, topic in (
            ("image_topic", self.image_topic),
            ("camera_info_topic", self.camera_info_topic),
            ("depth_image_topic", self.depth_image_topic),
            ("depth_camera_info_topic", self.depth_camera_info_topic),
            ("imu_topic", self.imu_topic),
            ("joint_state_topic", self.joint_state_topic),
            ("clock_topic", self.clock_topic),
            ("crevasse_detected_topic", self.crevasse_detected_topic),
            ("crevasse_range_topic", self.crevasse_range_topic),
            ("crevasse_scan_active_topic", self.crevasse_scan_active_topic),
            ("crevasse_scan_yaw_topic", self.crevasse_scan_yaw_topic),
        ):
            if not topic.startswith("/") or topic == "/":
                raise ValueError(f"{name} must be an absolute ROS 2 topic")

        if not self.frame_id or self.frame_id.startswith("/"):
            raise ValueError("frame_id must be non-empty and must not start with '/'")
        if not self.depth_frame_id or self.depth_frame_id.startswith("/"):
            raise ValueError(
                "depth_frame_id must be non-empty and must not start with '/'"
            )
        if not self.imu_frame_id or self.imu_frame_id.startswith("/"):
            raise ValueError("imu_frame_id must be non-empty and must not start with '/'")
        if self.crevasse_probe_arm_length_m <= 0 or self.crevasse_probe_mount_height_m <= 0:
            raise ValueError("crevasse probe dimensions must be positive")
        if not 1.0 <= self.crevasse_probe_down_angle_degrees < 89.0:
            raise ValueError("crevasse probe angle must be between 1 and 89 degrees")
        if not 0.0 <= self.crevasse_probe_downhill_compensation_gain <= 1.0:
            raise ValueError("crevasse downhill compensation gain must be in [0, 1]")
        if not self.crevasse_probe_down_angle_degrees <= self.crevasse_probe_max_down_angle_degrees < 89.0:
            raise ValueError("crevasse maximum down angle must fit within [base angle, 89)")
        if not 0 < self.crevasse_probe_jump_threshold_m < self.crevasse_probe_max_distance_m:
            raise ValueError("crevasse probe jump threshold must fit within its range")
        if self.crevasse_probe_outer_guard_step_threshold_m <= 0:
            raise ValueError("crevasse outer guard step threshold must be positive")
        if len(self.crevasse_probe_lateral_offsets_m) < 3 or len(self.crevasse_probe_lateral_offsets_m) % 2 == 0:
            raise ValueError("crevasse probe requires an odd left/center/right ray bundle")
        if not self.crevasse_probe_scan_angles_degrees:
            raise ValueError("crevasse probe scan must contain at least one heading")
        if any(abs(angle) > 90.0 for angle in self.crevasse_probe_scan_angles_degrees):
            raise ValueError("crevasse probe scan headings must be within +/- 90 degrees")
        if self.crevasse_probe_scan_angles_degrees[-1] != 0.0:
            raise ValueError("crevasse probe scan must return to its forward heading")
        if self.crevasse_probe_scan_dwell_seconds <= 0:
            raise ValueError("crevasse probe scan dwell must be positive")
        if not self.terrain_relative_path:
            raise ValueError("terrain_relative_path must be non-empty")
        if not self.tile_stream_relative_path:
            raise ValueError("tile_stream_relative_path must be non-empty")
        if self.tile_stream_start_x <= 0 or self.tile_stream_start_y <= 0:
            raise ValueError("tile stream start coordinates must be positive")
        if self.tile_stream_visual_load_radius_tiles < 2.2:
            raise ValueError("visual load radius must cover the 2x2 collision window")
        if self.tile_stream_visual_unload_radius_tiles < self.tile_stream_visual_load_radius_tiles:
            raise ValueError("visual unload radius must be at least the load radius")
        if self.tile_stream_visual_operations_per_update <= 0:
            raise ValueError("visual operations per update must be positive")
        if self.tile_stream_tile_size_m <= 0:
            raise ValueError("tile_stream_tile_size_m must be positive")
        if self.tile_stream_collision_window_width != 2:
            raise ValueError("tile-stream collision window must remain 2x2")
        if not 0 < self.tile_stream_collision_prefetch_m < self.tile_stream_tile_size_m:
            raise ValueError("collision prefetch distance must be within one tile")
        if self.framing_margin < 1.0:
            raise ValueError("framing_margin must be at least 1.0")
        if not self.hdr_relative_path:
            raise ValueError("hdr_relative_path must be non-empty")
        if self.dome_intensity <= 0 or self.sun_intensity <= 0:
            raise ValueError("light intensities must be positive")
        if not 0.0 <= self.sun_angular_diameter_degrees <= 180.0:
            raise ValueError("sun angular diameter must be between 0 and 180")
        if not -90.0 <= self.sun_elevation_degrees <= 90.0:
            raise ValueError("sun elevation must be between -90 and 90")
        if not 0.0 <= self.sun_azimuth_degrees < 360.0:
            raise ValueError("sun azimuth must be in [0, 360)")
        if not self.robot_relative_path:
            raise ValueError("robot_relative_path must be non-empty")
        for name, prim_path in (
            ("world_prim_path", self.world_prim_path),
            ("physics_scene_prim_path", self.physics_scene_prim_path),
            ("terrain_prim_path", self.terrain_prim_path),
            ("terrain_tiles_prim_path", self.terrain_tiles_prim_path),
            ("robots_prim_path", self.robots_prim_path),
            ("ros2_prim_path", self.ros2_prim_path),
            ("materials_prim_path", self.materials_prim_path),
            ("light_prim_path", self.light_prim_path),
            ("robot_prim_path", self.robot_prim_path),
        ):
            if not prim_path.startswith("/"):
                raise ValueError(f"{name} must be an absolute prim path")
        if not self.chassis_relative_path:
            raise ValueError("robot chassis path must be non-empty")
        if not self.cmd_vel_topic.startswith("/"):
            raise ValueError("cmd_vel_topic must be an absolute ROS topic")
        if self.cmd_vel_timeout_s <= 0.0:
            raise ValueError("cmd_vel_timeout_s must be positive")
        if len(self.wheel_joint_names) != 4 or not all(
            self.wheel_joint_names
        ):
            raise ValueError("exactly four wheel joint names are required")
        if self.wheel_radius <= 0 or self.track_width <= 0:
            raise ValueError("wheel dimensions must be positive")
        if self.linear_speed <= 0 or self.angular_speed_degrees <= 0:
            raise ValueError("drive speeds must be positive")
        if self.drive_acceleration_mps2 <= 0 or self.drive_braking_mps2 <= 0:
            raise ValueError("drive acceleration and braking must be positive")
        if self.wheel_drive_damping <= 0 or self.wheel_drive_max_torque_nm <= 0:
            raise ValueError("wheel drive damping and torque limit must be positive")
        if self.lateral_traction_damping_ns_per_m <= 0 or self.lateral_traction_max_force_newtons <= 0:
            raise ValueError("lateral traction damping and force limit must be positive")
        if not 0 < self.high_speed_turn_degrees <= self.angular_speed_degrees:
            raise ValueError("high-speed turn limit must be within the low-speed turn limit")
        if self.angular_acceleration_degrees_per_s2 <= 0:
            raise ValueError("angular acceleration must be positive")
        if self.turn_in_place_activation_degrees_per_s <= 0:
            raise ValueError("turn-in-place activation rate must be positive")
        if self.turn_in_place_entry_speed_mps < 0:
            raise ValueError("turn-in-place entry speed must be non-negative")
        if self.chassis_linear_damping < 0 or self.chassis_angular_damping < 0:
            raise ValueError("chassis damping must be non-negative")
        if self.chassis_max_angular_velocity_degrees <= 0:
            raise ValueError("chassis maximum angular velocity must be positive")
        if self.chassis_max_depenetration_velocity_mps <= 0:
            raise ValueError("chassis maximum depenetration velocity must be positive")
        if not 0 < self.wheel_dynamic_friction <= self.wheel_static_friction:
            raise ValueError(
                "wheel friction must satisfy 0 < dynamic <= static"
            )
        if not 0 < self.terrain_dynamic_friction <= self.terrain_static_friction:
            raise ValueError(
                "terrain friction must satisfy 0 < dynamic <= static"
            )
        if not 0 < self.wheel_turning_dynamic_friction <= self.wheel_turning_static_friction:
            raise ValueError(
                "turning wheel friction must satisfy 0 < dynamic <= static"
            )
        if not 0 < self.wheel_survey_dynamic_friction <= self.wheel_survey_static_friction:
            raise ValueError(
                "survey wheel friction must satisfy 0 < dynamic <= static"
            )
        if self.wheel_turning_activation_degrees_per_s <= 0:
            raise ValueError("turning traction activation rate must be positive")
        if not self.robot_name:
            raise ValueError("robot_name must be non-empty")
        if len(self.wheel_frames) != 4:
            raise ValueError("exactly four wheel frame definitions are required")
        if tuple(frame[0] for frame in self.wheel_frames) != (
            self.wheel_joint_names
        ):
            raise ValueError("wheel frame joint names must match wheel joint names")


WARTHOG_CONFIG = CameraConfig()
DEFAULT_CONFIG = WARTHOG_CONFIG

DEFAULT_CONFIG.validate()
