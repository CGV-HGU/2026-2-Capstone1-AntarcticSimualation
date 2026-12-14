#!/usr/bin/env python3
"""Publish independent Isaac Sim RGB and depth cameras to ROS 2 Jazzy.

Run this file with Isaac Sim 5.1's ``python.sh``, not system Python.
All ROS publishers are created here; no GUI-authored Action Graph is needed.
"""

from warthog_config import DEFAULT_CONFIG
from camera_mount import camera_look_at_quaternion, euler_xyz_quaternion
from lighting import sun_ray_direction
from differential_drive import (
    ExclusiveDriveArbiter,
    StableDriveCommand,
    keyboard_input_name,
    wheel_angular_velocities,
)
from lateral_traction import bounded_lateral_damping_force
from isaacsim import SimulationApp
import os
import sys
import time
from datetime import datetime


DEFAULT_CONFIG.validate()
HEADLESS_CHECK = "--headless-check" in sys.argv
if HEADLESS_CHECK:
    sys.argv.remove("--headless-check")
# Chrono mode advances the *same* 60 Hz physics frames without waiting for a
# viewport or camera render.  It is deliberately opt-in: interactive launches
# retain their normal RGB/depth/ROS behaviour.
CHRONO_MODE = os.environ.get("ISAAC_CHRONO_MODE") == "1"
# This is deliberately an opt-in, RGB-camera-only recording path for the
# floating-origin validation.  Normal simulator launches never enable it.
ORIGIN_SHIFT_VIDEO_CAPTURE_ENABLED = (
    os.environ.get("ORIGIN_SHIFT_VIDEO_CAPTURE_ENABLED") == "1"
)
ORIGIN_SHIFT_VIDEO_CAPTURE_FRAMES = int(
    os.environ.get("ORIGIN_SHIFT_VIDEO_CAPTURE_FRAMES", "3660")
)
simulation_app = SimulationApp(
    {
        "renderer": "RayTracedLighting",
        "headless": DEFAULT_CONFIG.headless or HEADLESS_CHECK or CHRONO_MODE,
        "disable_viewport_updates": CHRONO_MODE,
    }
)

# Isaac/Kit modules must be imported only after SimulationApp exists.
import numpy as np
import math
from pathlib import Path
import carb.input
import carb.settings
import omni.graph.core as og
import omni.appwindow
import omni.replicator.core as rep
import omni.syntheticdata._syntheticdata as sd
import omni.timeline
import omni.usd
from isaacsim.core.api import SimulationContext
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.sensors.camera import Camera
from isaacsim.sensors.physics import IMUSensor
import omni.physx
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade


SIMULATION_HZ = 60
TERRAIN_TRACTION_MATERIAL_PATH = "/World/materials/PackedSnowTerrainTraction"
WHEEL_TRACTION_MATERIAL_PATH = "/World/materials/WarthogWheelTraction"
_DRIVE_COMMAND = StableDriveCommand()
_DRIVE_ARBITER = ExclusiveDriveArbiter(DEFAULT_CONFIG.cmd_vel_timeout_s)
_LAST_DRIVE_SOURCE = None
_TRACTION_MODE = "drive"
_LATERAL_TRACTION_DAMPER = None
# The tile-stream autonomous controller consumes this same RGB-D camera frame;
# it does not subscribe back through ROS or create a second render product.
AUTONOMY_DEPTH_CAMERA: Camera | None = None
AUTONOMY_RGB_CAMERA: Camera | None = None


class _RosCmdVelSubscriber:
    """Small non-blocking rclpy subscriber owned by the simulation thread."""

    def __init__(self, topic: str) -> None:
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node

        self._context = Context()
        self._context.init(args=[])
        self._node = Node("warthog_cmd_vel_bridge", context=self._context)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)

        def receive(message: Twist) -> None:
            try:
                _DRIVE_ARBITER.receive_cmd_vel(
                    float(message.linear.x),
                    float(message.angular.z),
                    time.monotonic(),
                )
            except ValueError as error:
                self._node.get_logger().warning(f"Rejected invalid cmd_vel: {error}")

        self._subscription = self._node.create_subscription(Twist, topic, receive, 10)

    def spin_once(self) -> None:
        self._executor.spin_once(timeout_sec=0.0)

    def close(self) -> None:
        _DRIVE_ARBITER.clear_cmd_vel()
        self._executor.remove_node(self._node)
        self._node.destroy_node()
        self._executor.shutdown(timeout_sec=0.0)
        self._context.shutdown()


def _start_origin_shift_rgb_capture(camera_path: str) -> Path | None:
    """Record an opt-in fixed window from the *actual* mounted RGB sensor.

    The capture is used only by the origin-shift verification launcher.  It
    uses the existing RGB camera path, rather than a viewport screenshot, so
    every recorded frame is the same image stream published on the ROS RGB
    topic during an interactive launch.
    """
    if not ORIGIN_SHIFT_VIDEO_CAPTURE_ENABLED:
        return None
    if CHRONO_MODE:
        raise RuntimeError("Origin-shift RGB recording requires rendered (non-Chrono) mode")
    if ORIGIN_SHIFT_VIDEO_CAPTURE_FRAMES <= 0:
        raise ValueError("ORIGIN_SHIFT_VIDEO_CAPTURE_FRAMES must be positive")

    # The Isaac Sim Python launcher registers ``exts`` but not every optional
    # package in ``extscache``.  Register its cache explicitly before loading
    # Kit's optional capture and encoder extensions.
    kit_root = Path(sys.executable).resolve().parents[3]
    ext_manager = omni.kit.app.get_app().get_extension_manager()
    ext_manager.add_path(str(kit_root / "extscache"))
    ext_manager.set_extension_enabled_immediate("omni.videoencoding", True)
    ext_manager.set_extension_enabled_immediate("omni.kit.capture.viewport", True)
    simulation_app.update()
    from omni.kit.capture.viewport import CaptureExtension, CaptureOptions, CaptureRangeType

    output_dir = (
        Path(__file__).resolve().parents[1]
        / "outputs"
        / "origin_shift_sensor_video"
        / datetime.now().strftime("%Y%m%d_%H%M%S")
    )
    output_dir.mkdir(parents=True, exist_ok=True)
    options = CaptureOptions()
    options.camera = camera_path
    options.output_folder = str(output_dir)
    options.file_name = "rgb_origin_shift_61s"
    options.file_type = ".mp4"
    options.range_type = CaptureRangeType.FRAMES
    options.start_frame = 1
    options.end_frame = ORIGIN_SHIFT_VIDEO_CAPTURE_FRAMES
    # The simulation runs at 60 Hz.  Keep every second rendered frame and
    # encode at 30 fps: 3660 source steps become a 61-second sensor video.
    options.capture_every_Nth_frames = 2
    options.fps = 30
    options.overwrite_existing_frames = True
    capture = CaptureExtension.get_instance()
    capture.options = options
    if not capture.start():
        raise RuntimeError("Isaac Sim RGB capture refused to start")
    print(
        "Origin-shift RGB capture started: "
        f"camera={camera_path}; frames={ORIGIN_SHIFT_VIDEO_CAPTURE_FRAMES}; "
        f"output={output_dir}",
        flush=True,
    )
    return output_dir


def get_autonomy_depth_frame():
    """Return the latest forward depth image for local autonomy, if rendered."""
    if AUTONOMY_DEPTH_CAMERA is None:
        return None


def get_autonomy_rgb_frame():
    """Return the current rendered RGB sensor frame without ROS round-tripping."""
    if AUTONOMY_RGB_CAMERA is None:
        return None
    try:
        return AUTONOMY_RGB_CAMERA.get_rgba()
    except Exception as error:
        carb.log_warn(f"Autonomy RGB frame unavailable: {error}")
        return None


def get_autonomy_depth_intrinsics():
    """Return the calibration matrix for the same depth frame, if available."""
    if AUTONOMY_DEPTH_CAMERA is None:
        return None
    try:
        return AUTONOMY_DEPTH_CAMERA.get_intrinsics_matrix(device="cpu")
    except Exception as error:
        carb.log_warn(f"Autonomy depth intrinsics unavailable: {error}")
        return None
    try:
        return AUTONOMY_DEPTH_CAMERA.get_depth(device="cpu")
    except Exception as error:
        # The camera can legitimately have no first rendered frame during
        # startup.  Autonomy treats that as unavailable rather than stopping
        # on stale/invalid image data.
        carb.log_warn(f"Autonomy depth frame unavailable: {error}")
        return None


def _resolve_terrain_path() -> Path:
    project_root = Path(__file__).resolve().parents[1]
    terrain_path = project_root / DEFAULT_CONFIG.terrain_relative_path
    if not terrain_path.is_file():
        raise FileNotFoundError(f"Terrain USD not found: {terrain_path}")
    return terrain_path


def _resolve_hdr_path() -> Path:
    project_root = Path(__file__).resolve().parents[1]
    hdr_path = project_root / DEFAULT_CONFIG.hdr_relative_path
    if not hdr_path.is_file():
        raise FileNotFoundError(f"HDR sky texture not found: {hdr_path}")
    return hdr_path


def _resolve_warthog_path() -> Path:
    """Resolve the selected project-local robot asset for offline use."""
    project_root = Path(__file__).resolve().parents[1]
    warthog_path = project_root / DEFAULT_CONFIG.robot_relative_path
    if not warthog_path.is_file():
        raise FileNotFoundError(
            f"{DEFAULT_CONFIG.robot_name} USD not found: {warthog_path}"
        )
    return warthog_path


def _load_terrain(stage, terrain_path: Path):
    """Compose the organized terrain layer and return its mesh bounds."""
    terrain_stage = Usd.Stage.Open(str(terrain_path), load=Usd.Stage.LoadNone)
    if terrain_stage is None:
        raise RuntimeError(f"Unable to open terrain USD: {terrain_path}")
    if not terrain_stage.GetDefaultPrim():
        raise RuntimeError("Terrain USD must define a default prim")

    terrain_default_prim_path = terrain_stage.GetDefaultPrim().GetPath()
    if terrain_default_prim_path != Sdf.Path(DEFAULT_CONFIG.world_prim_path):
        raise RuntimeError(
            "Terrain USD must first be organized with "
            "scripts/reorganize_final_usd.py"
        )
    terrain_up_axis = UsdGeom.GetStageUpAxis(terrain_stage)
    if terrain_up_axis not in (UsdGeom.Tokens.y, UsdGeom.Tokens.z):
        raise RuntimeError(f"Unsupported terrain up axis: {terrain_up_axis}")
    terrain_meters_per_unit = UsdGeom.GetStageMetersPerUnit(terrain_stage)
    if terrain_meters_per_unit <= 0:
        raise RuntimeError("Terrain metersPerUnit must be positive")
    terrain_stage = None

    stage.GetRootLayer().subLayerPaths.append(str(terrain_path))
    while omni.usd.get_context().get_stage_loading_status()[2] > 0:
        if not simulation_app.is_running():
            raise RuntimeError("Isaac Sim closed while terrain was loading")
        simulation_app.update()

    terrain_prim = stage.GetPrimAtPath(DEFAULT_CONFIG.terrain_prim_path)
    if not terrain_prim.IsValid():
        raise RuntimeError(
            "Terrain prim did not compose: "
            f"{DEFAULT_CONFIG.terrain_prim_path}"
        )
    terrain_xform = UsdGeom.Xformable(terrain_prim)
    if not terrain_xform:
        raise RuntimeError("Terrain default prim must be transformable")
    if terrain_up_axis == UsdGeom.Tokens.y:
        terrain_xform.AddRotateXOp(opSuffix="terrainNormalization").Set(90.0)
    terrain_xform.AddScaleOp(opSuffix="terrainNormalization").Set(
        Gf.Vec3d(
            terrain_meters_per_unit,
            terrain_meters_per_unit,
            terrain_meters_per_unit,
        )
    )

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
    )
    bounds = cache.ComputeWorldBound(terrain_prim).ComputeAlignedRange()
    minimum = np.array(bounds.GetMin(), dtype=float)
    maximum = np.array(bounds.GetMax(), dtype=float)
    size = maximum - minimum
    if not np.all(np.isfinite(minimum)) or not np.all(np.isfinite(maximum)):
        raise RuntimeError("Terrain has no finite renderable bounds")
    if np.any(size <= 0):
        raise RuntimeError(f"Terrain has invalid renderable bounds: size={size}")
    return bounds


def _disable_legacy_jetbot_controller(stage) -> bool:
    """Disable the obsolete embedded Jetbot graph, never a Warthog controller."""
    legacy_path = f"{DEFAULT_CONFIG.ros2_prim_path}/differential_controller"
    legacy_graph = stage.GetPrimAtPath(legacy_path)
    if not legacy_graph.IsValid() or not legacy_graph.IsActive():
        return False
    legacy_graph.SetActive(False)
    print(
        f"Disabled obsolete embedded ROS2 controller: {legacy_path} "
        "(its authored target is the absent Jetbot, not Warthog)",
        flush=True,
    )
    return True


def _normalize_physics_scene(stage) -> None:
    """Repair invalid physics authored by the legacy terrain USD."""
    scene = UsdPhysics.Scene.Define(stage, DEFAULT_CONFIG.physics_scene_prim_path)
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(9.81)
    print("Physics scene normalized: gravity=(0,0,-1), magnitude=9.81 m/s²", flush=True)


class LateralTractionDamper:
    """Apply a centre-of-mass force opposing only chassis-local lateral drift."""

    def __init__(self, chassis_path: str) -> None:
        # Do not construct a RigidPrim tensor view for a link inside an
        # articulation: Isaac 5.1 invalidates the articulation's tensor view
        # in that case.  PhysxForceAPI authors a force on this already-existing
        # rigid link without creating another physics/tensor wrapper.
        chassis = omni.usd.get_context().get_stage().GetPrimAtPath(chassis_path)
        if not chassis.IsValid():
            raise RuntimeError(f"Missing Warthog chassis for lateral traction: {chassis_path}")
        self._force_api = PhysxSchema.PhysxForceAPI.Apply(chassis)
        self._force_api.CreateForceEnabledAttr().Set(True)
        self._force_api.CreateWorldFrameEnabledAttr().Set(True)
        self._force_api.CreateModeAttr().Set("force")
        self._force_attr = self._force_api.CreateForceAttr()
        self._force_attr.Set(Gf.Vec3f(0.0, 0.0, 0.0))
        self.last_lateral_speed_mps = 0.0

    def apply(self, warthog: SingleArticulation) -> None:
        position, orientation = warthog.get_world_pose()
        velocity = warthog.get_linear_velocity()
        force, lateral_speed = bounded_lateral_damping_force(
            velocity,
            orientation,
            DEFAULT_CONFIG.lateral_traction_damping_ns_per_m,
            DEFAULT_CONFIG.lateral_traction_max_force_newtons,
        )
        self.last_lateral_speed_mps = lateral_speed
        # The force schema acts at the body's centre of mass, so it has no
        # artificial yaw torque.  ``position`` is intentionally unused.
        del position
        self._force_attr.Set(Gf.Vec3f(*(float(value) for value in force)))


def _create_lateral_traction_damper() -> LateralTractionDamper:
    chassis_path = f"{DEFAULT_CONFIG.robot_prim_path}/{DEFAULT_CONFIG.chassis_relative_path}"
    damper = LateralTractionDamper(chassis_path)
    print(
        "Warthog lateral traction enabled: local-Y damping="
        f"{DEFAULT_CONFIG.lateral_traction_damping_ns_per_m:.0f} N·s/m, "
        f"cap={DEFAULT_CONFIG.lateral_traction_max_force_newtons:.0f} N; "
        "local-X drive and yaw are untouched",
        flush=True,
    )
    return damper


def _configure_lighting(stage, hdr_path: Path) -> None:
    """Apply the packaged HDR sky and deterministic Antarctic sunlight."""
    # Render products can otherwise preserve a transparent environment alpha;
    # ROS image consumers then composite that transparent sky as black.
    settings = carb.settings.get_settings()
    settings.set_bool("/rtx/post/backgroundZeroAlpha/enabled", False)
    # A persisted RTX preference from the legacy scene forced a 1x1 texture as
    # the background.  ``0`` means no override: render the visible DomeLight.
    settings.set_int("/rtx/background/source/type", 0)
    # The dome texture is a finite, compressed 4K HDRI.  Synchronous
    # material/texture loading
    # prevents the viewport from retaining a black placeholder background
    # while its HDR texture is still being streamed.
    settings.set_bool("/rtx/materialDb/syncLoads", True)
    settings.set_bool("/rtx/hydra/materialSyncLoads", True)
    dome = UsdLux.DomeLight.Define(
        stage, f"{DEFAULT_CONFIG.light_prim_path}/DomeLight"
    )
    UsdGeom.Imageable(dome.GetPrim()).MakeVisible()
    dome.GetIntensityAttr().Set(DEFAULT_CONFIG.dome_intensity)
    dome.GetColorAttr().Set(Gf.Vec3f(1.0, 1.0, 1.0))
    dome.GetSpecularAttr().Set(1.0)
    dome.GetExposureAttr().Set(1.0)
    dome.GetTextureFileAttr().Set(Sdf.AssetPath(str(hdr_path)))
    # EXR skies are equirectangular HDRIs.  Without this explicit format RTX
    # can sample them as an invalid texture and leave the background black.
    dome.GetTextureFormatAttr().Set(UsdLux.Tokens.latlong)
    # This is an Isaac/RTX prim attribute, not a UsdLux input.  Authoring it
    # as ``inputs:visibleInPrimaryRay`` leaves the HDR dome out of the camera.
    dome.GetPrim().RemoveProperty("inputs:visibleInPrimaryRay")
    dome.GetPrim().CreateAttribute(
        "visibleInPrimaryRay", Sdf.ValueTypeNames.Bool
    ).Set(True)

    sun = UsdLux.DistantLight.Define(
        stage, f"{DEFAULT_CONFIG.light_prim_path}/SunLight"
    )
    UsdGeom.Imageable(sun.GetPrim()).MakeVisible()
    sun.GetIntensityAttr().Set(DEFAULT_CONFIG.sun_intensity)
    sun.GetColorAttr().Set(Gf.Vec3f(1.0, 1.0, 1.0))
    sun.GetDiffuseAttr().Set(1.0)
    sun.GetSpecularAttr().Set(1.0)
    sun.GetAngleAttr().Set(DEFAULT_CONFIG.sun_angular_diameter_degrees)
    direction = sun_ray_direction(
        DEFAULT_CONFIG.sun_elevation_degrees,
        DEFAULT_CONFIG.sun_azimuth_degrees,
    )
    rotation = Gf.Rotation(
        Gf.Vec3d(0.0, 0.0, -1.0),
        Gf.Vec3d(*direction),
    )
    sun_xform = UsdGeom.Xformable(sun.GetPrim())
    sun_xform.ClearXformOpOrder()
    sun_xform.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
        rotation.GetQuat()
    )


def _add_warthog_reference(stage, warthog_path: Path) -> None:
    """Use the scene robot when present, otherwise add its packaged asset."""
    warthog_prim = stage.GetPrimAtPath(DEFAULT_CONFIG.robot_prim_path)
    robot_was_composed = warthog_prim.IsValid()
    if os.environ.get("WARTHOG_ASSERT_FRESH_REFERENCE") == "1" and robot_was_composed:
        raise RuntimeError(
            "Fresh-reference audit failed: /World/Robots/Warthog was already "
            "composed before the packaged Warthog USD could be referenced"
        )
    if not robot_was_composed:
        warthog_prim = stage.DefinePrim(DEFAULT_CONFIG.robot_prim_path, "Xform")
        warthog_prim.GetReferences().AddReference(str(warthog_path))
    references = warthog_prim.GetMetadata("references")
    print(
        f"Warthog composition source={'existing scene prim' if robot_was_composed else 'packaged asset reference'}; "
        f"path={warthog_prim.GetPath()}; references={references}",
        flush=True,
    )

    warthog_xform = UsdGeom.Xformable(warthog_prim)
    spawn_op_name = "xformOp:translate:spawn"
    spawn_op = next(
        (
            operation
            for operation in warthog_xform.GetOrderedXformOps()
            if operation.GetOpName() == spawn_op_name
        ),
        None,
    )
    if spawn_op is None:
        spawn_op = warthog_xform.AddTranslateOp(
            precision=UsdGeom.XformOp.PrecisionDouble,
            opSuffix="spawn",
        )
    spawn_op.Set(
        Gf.Vec3d(
            DEFAULT_CONFIG.spawn_x,
            DEFAULT_CONFIG.spawn_y,
            DEFAULT_CONFIG.spawn_z,
        )
    )
    heading_op_name = "xformOp:orient:spawnHeading"
    heading_op = next(
        (
            operation
            for operation in warthog_xform.GetOrderedXformOps()
            if operation.GetOpName() == heading_op_name
        ),
        None,
    )
    if heading_op is None:
        heading_op = warthog_xform.AddOrientOp(
            precision=UsdGeom.XformOp.PrecisionDouble,
            opSuffix="spawnHeading",
        )
    heading_op.Set(
        Gf.Rotation(
            Gf.Vec3d(0.0, 0.0, 1.0), DEFAULT_CONFIG.spawn_yaw_degrees
        ).GetQuat()
    )

    while omni.usd.get_context().get_stage_loading_status()[2] > 0:
        if not simulation_app.is_running():
            raise RuntimeError(
                f"Isaac Sim closed while {DEFAULT_CONFIG.robot_name} was loading"
            )
        simulation_app.update()

    chassis_path = (
        f"{DEFAULT_CONFIG.robot_prim_path}/"
        f"{DEFAULT_CONFIG.chassis_relative_path}"
    )
    if not stage.GetPrimAtPath(chassis_path).IsValid():
        source = "scene" if robot_was_composed else str(warthog_path)
        raise RuntimeError(
            f"{DEFAULT_CONFIG.robot_name} chassis prim not found after loading "
            f"{source}: {chassis_path}"
        )


def _disable_legacy_warthog(stage) -> bool:
    """Remove the terrain-authored rover before adding the clean sibling."""
    legacy = stage.GetPrimAtPath("/World/Robots/Warthog")
    if not legacy.IsValid() or not legacy.IsActive():
        return False
    legacy.SetActive(False)
    print("Disabled terrain-authored legacy Warthog; using WarthogFresh", flush=True)
    return True


def _ensure_terrain_traction_material(stage):
    """Return the fixed high-grip packed-snow material for terrain colliders."""
    material = UsdShade.Material.Define(stage, TERRAIN_TRACTION_MATERIAL_PATH)
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr().Set(DEFAULT_CONFIG.terrain_static_friction)
    physics.CreateDynamicFrictionAttr().Set(DEFAULT_CONFIG.terrain_dynamic_friction)
    physics.CreateRestitutionAttr().Set(0.0)
    return material


def _ensure_wheel_traction_material(stage):
    """Return the mutable tyre material bound only to the four wheels."""
    material = UsdShade.Material.Define(stage, WHEEL_TRACTION_MATERIAL_PATH)
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr().Set(DEFAULT_CONFIG.wheel_static_friction)
    physics.CreateDynamicFrictionAttr().Set(DEFAULT_CONFIG.wheel_dynamic_friction)
    physics.CreateRestitutionAttr().Set(0.0)
    return material


def _wheel_collision_prims(stage, wheel_link: str) -> list[Usd.Prim]:
    """Return the composed wheel contact shapes, exposing one instance group.

    The packaged asset's ``collisions`` group is instanceable.  Traversing the
    wheel link does not enter that instance proxy, which previously made the
    diagnostic falsely report that the URDF cylinder was absent.  De-instance
    only this group, then use the authored collision child rather than adding
    a second overlapping cylinder.
    """
    group_path = f"{DEFAULT_CONFIG.robot_prim_path}/{wheel_link}/collisions"
    group = stage.GetPrimAtPath(group_path)
    if not group.IsValid():
        raise RuntimeError(f"Missing Warthog collision group: {group_path}")
    if group.IsInstanceable():
        group.SetInstanceable(False)
    return [
        prim for prim in Usd.PrimRange(group)
        if prim.HasAPI(UsdPhysics.CollisionAPI)
    ]


def _restore_warthog_wheel_colliders(stage) -> None:
    """Use the packaged URDF tire cylinders; author one only as a fallback.

    The source URDF uses one radius-0.30 m, width-0.25 m cylinder per wheel.
    Recent live-stage inspection proves that these authored cylinders are
    present below the instance proxy as ``mesh_0/cylinder``.  They must not be
    duplicated: overlapping tire colliders produce nonphysical side forces.
    """
    for wheel_joint in DEFAULT_CONFIG.wheel_joint_names:
        wheel_link = f"{wheel_joint.removesuffix('_joint')}_link"
        colliders = _wheel_collision_prims(stage, wheel_link)
        if colliders:
            continue
        # Defensive fallback for a genuinely stripped future asset.
        group_path = f"{DEFAULT_CONFIG.robot_prim_path}/{wheel_link}/collisions"
        tire = UsdGeom.Cylinder.Define(stage, f"{group_path}/tire")
        tire.CreateAxisAttr().Set(UsdGeom.Tokens.y)
        tire.CreateRadiusAttr().Set(DEFAULT_CONFIG.wheel_radius)
        tire.CreateHeightAttr().Set(0.25)
        collision = UsdPhysics.CollisionAPI.Apply(tire.GetPrim())
        collision.CreateCollisionEnabledAttr().Set(True)
        UsdGeom.Imageable(tire).MakeInvisible()


def _bind_terrain_traction_material(stage, collision_root) -> None:
    """Bind fixed packed-snow contact to an invisible terrain collider root."""
    material = _ensure_terrain_traction_material(stage)
    UsdShade.MaterialBindingAPI.Apply(collision_root).Bind(
        material,
        bindingStrength=UsdShade.Tokens.strongerThanDescendants,
        materialPurpose="physics",
    )


def _apply_warthog_traction(stage) -> None:
    """Bind traction to only the four restored tire contact shapes.

    The former Warthog-root binding also made fenders and the chassis use tire
    friction.  When one of those shapes skimmed the ground it could create a
    lateral snag.  Each wheel link contains its own collision hierarchy, so a
    strong binding there gives tires traction without changing body contacts.
    """
    material = _ensure_wheel_traction_material(stage)
    for wheel_joint in DEFAULT_CONFIG.wheel_joint_names:
        # ROS wheel-frame aliases omit ``_link``; the packaged USD physics
        # links use the canonical joint-name-derived spelling instead.
        wheel_link = f"{wheel_joint.removesuffix('_joint')}_link"
        colliders = _wheel_collision_prims(stage, wheel_link)
        if not colliders:
            raise RuntimeError(f"Missing Warthog tire collider under: {wheel_link}")
        for collider in colliders:
            UsdShade.MaterialBindingAPI.Apply(collider).Bind(
                material,
                bindingStrength=UsdShade.Tokens.strongerThanDescendants,
                materialPurpose="physics",
            )


def _verify_warthog_tire_contacts(stage) -> None:
    """Fail early unless all four authored tire contacts are live and bound.

    This is deliberately executed after composition, not inferred from the
    source USD.  A referenced/instanceable asset can silently omit a child
    collider or material binding even when the authoring helper succeeded.
    """
    material_path = Sdf.Path(WHEEL_TRACTION_MATERIAL_PATH)
    material = stage.GetPrimAtPath(material_path)
    if not material.IsValid():
        raise RuntimeError("Warthog wheel traction material was not authored")
    material_api = UsdPhysics.MaterialAPI(material)
    static = material_api.GetStaticFrictionAttr().Get()
    dynamic = material_api.GetDynamicFrictionAttr().Get()
    if static is None or dynamic is None:
        raise RuntimeError("Warthog wheel traction material has no friction values")

    verified: list[str] = []
    for wheel_joint in DEFAULT_CONFIG.wheel_joint_names:
        wheel_link = f"{wheel_joint.removesuffix('_joint')}_link"
        colliders = _wheel_collision_prims(stage, wheel_link)
        if len(colliders) != 1:
            paths = ", ".join(str(item.GetPath()) for item in colliders)
            raise RuntimeError(
                f"Warthog wheel requires exactly one tire collider ({wheel_link}): {paths}"
            )
        tire = colliders[0]
        if not tire.IsA(UsdGeom.Cylinder):
            raise RuntimeError(f"Warthog tire is not a cylinder: {tire.GetPath()}")
        binding = tire.GetRelationship("material:binding:physics")
        targets = binding.GetTargets() if binding.IsValid() else []
        if material_path not in targets:
            raise RuntimeError(f"Warthog tire lacks physics material binding: {tire.GetPath()}")
        verified.append(f"{wheel_link}={tire.GetName()}")
    print(
        "Warthog tire contacts verified: "
        f"{', '.join(verified)}; static={float(static):.2f}, dynamic={float(dynamic):.2f}",
        flush=True,
    )


def _set_warthog_turning_traction(turning: bool, *, survey: bool = False) -> None:
    """Approximate Warthog tyre anisotropy with a turn-only contact mode.

    PhysX's simple material model has one friction value in every tangent
    direction.  Leaving all tyre friction high during a skid-steer turn locks
    the four tyres laterally and prevents yaw.  This changes only the wheel
    material; packed-snow terrain contact is never lowered during a turn.
    """
    global _TRACTION_MODE
    requested_mode = "survey" if turning and survey else "turn" if turning else "drive"
    if requested_mode == _TRACTION_MODE:
        return
    stage = omni.usd.get_context().get_stage()
    material_prim = stage.GetPrimAtPath(WHEEL_TRACTION_MATERIAL_PATH)
    if not material_prim.IsValid():
        raise RuntimeError("Warthog wheel traction material has not been created")
    physics = UsdPhysics.MaterialAPI.Apply(material_prim)
    if requested_mode == "survey":
        static = DEFAULT_CONFIG.wheel_survey_static_friction
        dynamic = DEFAULT_CONFIG.wheel_survey_dynamic_friction
        mode = "survey"
    elif turning:
        static = DEFAULT_CONFIG.wheel_turning_static_friction
        dynamic = DEFAULT_CONFIG.wheel_turning_dynamic_friction
        mode = "turn"
    else:
        static = DEFAULT_CONFIG.wheel_static_friction
        dynamic = DEFAULT_CONFIG.wheel_dynamic_friction
        mode = "drive"
    physics.CreateStaticFrictionAttr().Set(static)
    physics.CreateDynamicFrictionAttr().Set(dynamic)
    _TRACTION_MODE = requested_mode
    print(
        f"Warthog traction mode: {mode} (static={static:.2f}, dynamic={dynamic:.2f})",
        flush=True,
    )


def _configure_warthog_wheel_drives(stage) -> None:
    """Replace the asset's infinite wheel velocity servos with finite motors."""
    warthog = stage.GetPrimAtPath(DEFAULT_CONFIG.robot_prim_path)
    joints_by_name = {
        prim.GetName(): prim
        for prim in Usd.PrimRange(warthog)
        if prim.GetName() in DEFAULT_CONFIG.wheel_joint_names
    }
    missing = set(DEFAULT_CONFIG.wheel_joint_names).difference(joints_by_name)
    if missing:
        raise RuntimeError(f"Missing Warthog wheel drive joints: {sorted(missing)}")
    for joint_name in DEFAULT_CONFIG.wheel_joint_names:
        drive = UsdPhysics.DriveAPI.Get(joints_by_name[joint_name], "angular")
        if not drive.GetPrim().IsValid():
            raise RuntimeError(f"Missing angular drive on {joint_name}")
        # Retain the asset's acceleration-drive model, but make it finite.
        drive.CreateStiffnessAttr().Set(0.0)
        drive.CreateDampingAttr().Set(DEFAULT_CONFIG.wheel_drive_damping)
        drive.CreateMaxForceAttr().Set(DEFAULT_CONFIG.wheel_drive_max_torque_nm)


def _apply_warthog_stability(stage) -> None:
    """Damp excessive chassis tumble without reducing its drive-speed target."""
    chassis_path = (
        f"{DEFAULT_CONFIG.robot_prim_path}/"
        f"{DEFAULT_CONFIG.chassis_relative_path}"
    )
    chassis = stage.GetPrimAtPath(chassis_path)
    if not chassis.IsValid():
        raise RuntimeError(f"Cannot stabilize missing Warthog chassis: {chassis_path}")
    body = PhysxSchema.PhysxRigidBodyAPI.Apply(chassis)
    body.CreateLinearDampingAttr().Set(DEFAULT_CONFIG.chassis_linear_damping)
    body.CreateAngularDampingAttr().Set(DEFAULT_CONFIG.chassis_angular_damping)
    body.CreateMaxAngularVelocityAttr().Set(
        DEFAULT_CONFIG.chassis_max_angular_velocity_degrees
    )
    body.CreateMaxDepenetrationVelocityAttr().Set(
        DEFAULT_CONFIG.chassis_max_depenetration_velocity_mps
    )
    body.CreateEnableGyroscopicForcesAttr().Set(True)


def _hide_warthog_builtin_sensor_visuals(stage) -> int:
    """Hide only the stock Warthog sensor meshes/debug visuals.

    Our RGB and depth cameras are created later, so their rendering and ROS
    publishers are unaffected.
    """
    sensor_terms = ("lidar", "laser", "camera", "realsense", "imu")
    hidden = 0
    disabled_ray_draw = 0
    warthog_prim = stage.GetPrimAtPath(DEFAULT_CONFIG.robot_prim_path)
    for prim in Usd.PrimRange(warthog_prim):
        if prim == warthog_prim:
            continue
        # RangeSensor debug rays are renderer overlays, not USD geometry.  They
        # remain visible after MakeInvisible(), so disable their authoring flag.
        draw_lines = prim.GetAttribute("drawLines")
        if draw_lines.IsValid():
            draw_lines.Set(False)
            disabled_ray_draw += 1
        draw_points = prim.GetAttribute("drawPoints")
        if draw_points.IsValid():
            draw_points.Set(False)
        if not any(term in prim.GetName().lower() for term in sensor_terms):
            continue
        imageable = UsdGeom.Imageable(prim)
        if imageable:
            imageable.MakeInvisible()
            hidden += 1
    print(f"Disabled Warthog lidar ray drawing: {disabled_ray_draw}")
    return hidden


def _create_scene():
    """Create a fresh metric stage and reference the configured terrain."""
    global _LATERAL_TRACTION_DAMPER
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    # Referenced terrain layers may author a one-second timeline. Keep the
    # standalone simulation alive until the user closes it.
    stage.SetStartTimeCode(0.0)
    stage.SetEndTimeCode(1_000_000_000.0)

    world = UsdGeom.Xform.Define(stage, DEFAULT_CONFIG.world_prim_path)
    stage.SetDefaultPrim(world.GetPrim())
    stage.DefinePrim(DEFAULT_CONFIG.robots_prim_path, "Scope")
    stage.DefinePrim(DEFAULT_CONFIG.ros2_prim_path, "Scope")
    stage.DefinePrim(DEFAULT_CONFIG.materials_prim_path, "Scope")
    stage.DefinePrim(DEFAULT_CONFIG.light_prim_path, "Scope")
    world.GetPrim().SetChildrenReorder(
        ["physicScene", "environment", "Robots", "ROS2", "materials", "light"]
    )

    terrain_path = _resolve_terrain_path()
    hdr_path = _resolve_hdr_path()
    warthog_path = _resolve_warthog_path()
    bounds = _load_terrain(stage, terrain_path)
    _normalize_physics_scene(stage)
    _disable_legacy_jetbot_controller(stage)
    _configure_lighting(stage, hdr_path)
    _disable_legacy_warthog(stage)
    _add_warthog_reference(stage, warthog_path)
    # Preserve the original Warthog USD's colliders, materials, drives, and
    # rigid-body settings. Cameras, IMU and Raycast sensors are added later
    # below base_link, so their local pose remains unchanged.
    _LATERAL_TRACTION_DAMPER = None
    hidden_sensor_visuals = _hide_warthog_builtin_sensor_visuals(stage)
    return terrain_path, hdr_path, warthog_path, bounds, hidden_sensor_visuals


def _create_clock_graph(topic_name: str) -> None:
    """Programmatically publish Isaac simulation time on /clock."""
    og.Controller.edit(
        {
            "graph_path": f"{DEFAULT_CONFIG.ros2_prim_path}/Clock",
            "evaluator_name": "execution",
            "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_SIMULATION,
        },
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnTick"),
                ("IsaacClock", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("RosPublisher", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("RosPublisher.inputs:topicName", topic_name),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnTick.outputs:tick", "RosPublisher.inputs:execIn"),
                (
                    "IsaacClock.outputs:simulationTime",
                    "RosPublisher.inputs:timeStamp",
                ),
            ],
        },
    )


def _create_imu_graph(imu_prim_path: str) -> None:
    """Read the body-fixed IMU and publish sensor_msgs/Imu on ROS 2."""
    og.Controller.edit(
        {
            "graph_path": f"{DEFAULT_CONFIG.ros2_prim_path}/IMU",
            "evaluator_name": "execution",
            "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_SIMULATION,
        },
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnTick"),
                ("ReadIMU", "isaacsim.sensors.physics.IsaacReadIMU"),
                ("IsaacClock", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("RosPublisher", "isaacsim.ros2.bridge.ROS2PublishImu"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("RosPublisher.inputs:topicName", DEFAULT_CONFIG.imu_topic),
                ("RosPublisher.inputs:frameId", DEFAULT_CONFIG.imu_frame_id),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnTick.outputs:tick", "ReadIMU.inputs:execIn"),
                ("ReadIMU.outputs:execOut", "RosPublisher.inputs:execIn"),
                ("ReadIMU.outputs:orientation", "RosPublisher.inputs:orientation"),
                ("ReadIMU.outputs:linAcc", "RosPublisher.inputs:linearAcceleration"),
                ("ReadIMU.outputs:angVel", "RosPublisher.inputs:angularVelocity"),
                ("IsaacClock.outputs:simulationTime", "RosPublisher.inputs:timeStamp"),
            ],
        },
    )
    import usdrt

    og.Controller.set(
        og.Controller.attribute(
            f"{DEFAULT_CONFIG.ros2_prim_path}/IMU/ReadIMU.inputs:imuPrim"
        ),
        [usdrt.Sdf.Path(imu_prim_path)],
    )


def _create_joint_state_graph(articulation_prim_path: str) -> None:
    """Publish all selected robot joint states, including its four wheels."""
    og.Controller.edit(
        {
            "graph_path": f"{DEFAULT_CONFIG.ros2_prim_path}/JointState",
            "evaluator_name": "execution",
            "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_SIMULATION,
        },
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnTick"),
                ("IsaacClock", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("RosPublisher", "isaacsim.ros2.bridge.ROS2PublishJointState"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("RosPublisher.inputs:topicName", DEFAULT_CONFIG.joint_state_topic),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnTick.outputs:tick", "RosPublisher.inputs:execIn"),
                ("IsaacClock.outputs:simulationTime", "RosPublisher.inputs:timeStamp"),
            ],
        },
    )
    import usdrt

    og.Controller.set(
        og.Controller.attribute(
            f"{DEFAULT_CONFIG.ros2_prim_path}/"
            "JointState/RosPublisher.inputs:targetPrim"
        ),
        [usdrt.Sdf.Path(articulation_prim_path)],
    )


def _create_transform_tree_graph(chassis_path: str) -> None:
    """Publish the moving World -> base_link TF used by the Crevasse detector."""
    og.Controller.edit(
        {
            "graph_path": f"{DEFAULT_CONFIG.ros2_prim_path}/TransformTree",
            "evaluator_name": "execution",
            "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_SIMULATION,
        },
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnTick"),
                ("IsaacClock", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("RosPublisher", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("RosPublisher.inputs:topicName", "tf"),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnTick.outputs:tick", "RosPublisher.inputs:execIn"),
                (
                    "IsaacClock.outputs:simulationTime",
                    "RosPublisher.inputs:timeStamp",
                ),
            ],
        },
    )
    import usdrt

    graph_path = f"{DEFAULT_CONFIG.ros2_prim_path}/TransformTree/RosPublisher"
    og.Controller.set(
        og.Controller.attribute(f"{graph_path}.inputs:parentPrim"),
        [usdrt.Sdf.Path(DEFAULT_CONFIG.world_prim_path)],
    )
    og.Controller.set(
        og.Controller.attribute(f"{graph_path}.inputs:targetPrims"),
        [usdrt.Sdf.Path(chassis_path)],
    )


def _create_camera(
    stage,
    camera_path: str,
    camera_name: str,
    translation: tuple[float, float, float],
    orientation_xyz: tuple[float, float, float],
    focal_length: float,
) -> Camera:
    """Create a forward camera rigidly parented below the robot chassis."""
    camera = Camera(
        prim_path=camera_path,
        name=camera_name,
        frequency=DEFAULT_CONFIG.publish_hz,
        resolution=(DEFAULT_CONFIG.width, DEFAULT_CONFIG.height),
    )
    camera.initialize()
    camera_prim = stage.GetPrimAtPath(camera_path)
    UsdGeom.Imageable(camera_prim).MakeVisible()
    camera_xform = UsdGeom.Xformable(camera_prim)
    camera_xform.ClearXformOpOrder()
    camera_prim.RemoveProperty("xformOp:translate")
    camera_prim.RemoveProperty("xformOp:rotateXYZ")
    camera_prim.RemoveProperty("xformOp:orient")
    camera_prim.RemoveProperty("xformOp:scale")
    camera_xform.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
        Gf.Vec3d(*translation)
    )
    orientation = euler_xyz_quaternion(*orientation_xyz)
    camera_xform.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
        Gf.Quatd(orientation[0], Gf.Vec3d(*orientation[1:]))
    )
    camera_xform.AddScaleOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
        Gf.Vec3d(1.0, 1.0, 1.0)
    )
    UsdGeom.Camera(camera_prim).GetFocalLengthAttr().Set(focal_length)
    # Isaac Sim's viewport camera menu recognizes this attribute.  When this
    # camera is the active viewport camera, mouse navigation cannot alter its
    # mounted transform; it remains fixed to the Warthog chassis.
    camera_prim.CreateAttribute(
        "omni:kit:cameraLock", Sdf.ValueTypeNames.Bool
    ).Set(True)
    simulation_app.update()

    camera.set_clipping_range(near_distance=0.01, far_distance=10000.0)

    if not camera._render_product_path:
        raise RuntimeError(f"{camera_name} render product was not created")
    return camera


def _create_robot_cameras(stage) -> tuple[Camera, Camera]:
    chassis_path = (
        f"{DEFAULT_CONFIG.robot_prim_path}/"
        f"{DEFAULT_CONFIG.chassis_relative_path}"
    )
    rgb_camera = _create_camera(
        stage,
        f"{chassis_path}/camera_rgb",
        "camera_rgb",
        DEFAULT_CONFIG.camera_translation,
        DEFAULT_CONFIG.camera_orientation_xyz,
        DEFAULT_CONFIG.focal_length,
    )
    depth_camera = _create_camera(
        stage,
        f"{chassis_path}/camera_depth",
        "camera_depth",
        DEFAULT_CONFIG.depth_camera_translation,
        DEFAULT_CONFIG.depth_camera_orientation_xyz,
        DEFAULT_CONFIG.depth_focal_length,
    )
    depth_camera.set_clipping_range(
        near_distance=DEFAULT_CONFIG.depth_near_clip_m,
        far_distance=DEFAULT_CONFIG.depth_far_clip_m,
    )
    return rgb_camera, depth_camera


def _create_locked_viewport_camera(
    stage,
    camera_name: str,
    translation: tuple[float, float, float],
    target: tuple[float, float, float],
    focal_length: float,
) -> str:
    """Create a locked, chassis-following USD camera without ROS rendering.

    This is a plain USD camera, intentionally without a render product or ROS
    writer.  It therefore provides a GUI inspection view without appearing in
    RGB/RGBD streams or adding sensor-render workload.
    """
    chassis_path = (
        f"{DEFAULT_CONFIG.robot_prim_path}/"
        f"{DEFAULT_CONFIG.chassis_relative_path}"
    )
    camera_path = f"{chassis_path}/{camera_name}"
    camera = UsdGeom.Camera.Define(stage, camera_path)
    camera_prim = camera.GetPrim()
    UsdGeom.Imageable(camera_prim).MakeVisible()
    camera_xform = UsdGeom.Xformable(camera_prim)
    camera_xform.ClearXformOpOrder()
    for property_name in (
        "xformOp:translate", "xformOp:rotateXYZ", "xformOp:orient", "xformOp:scale"
    ):
        camera_prim.RemoveProperty(property_name)
    camera_xform.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
        Gf.Vec3d(*translation)
    )
    orientation = camera_look_at_quaternion(translation, target)
    camera_xform.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
        Gf.Quatd(orientation[0], Gf.Vec3d(*orientation[1:]))
    )
    camera_xform.AddScaleOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
        Gf.Vec3d(1.0, 1.0, 1.0)
    )
    camera.GetFocalLengthAttr().Set(focal_length)
    camera_prim.CreateAttribute(
        "omni:kit:cameraLock", Sdf.ValueTypeNames.Bool
    ).Set(True)
    return camera_path


def _create_third_person_camera(stage) -> str:
    """Create the default rear chase view used at GUI startup."""
    return _create_locked_viewport_camera(
        stage,
        "camera_third_person",
        DEFAULT_CONFIG.third_person_camera_translation,
        DEFAULT_CONFIG.third_person_camera_target,
        DEFAULT_CONFIG.third_person_camera_focal_length,
    )


def _create_cinematic_camera(stage) -> str:
    """Create the rear-right recording view; user selects it in Camera menu."""
    return _create_locked_viewport_camera(
        stage,
        "camera_cinematic_rear_right",
        DEFAULT_CONFIG.cinematic_camera_translation,
        DEFAULT_CONFIG.cinematic_camera_target,
        DEFAULT_CONFIG.cinematic_camera_focal_length,
    )


def _set_startup_perspective_view(warthog: SingleArticulation) -> None:
    """Frame the Warthog in the ordinary, freely navigable Perspective view."""
    if DEFAULT_CONFIG.headless:
        return

    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import get_active_viewport

    viewport = get_active_viewport()
    if viewport is None:
        return
    robot_position, _ = warthog.get_world_pose()
    target = np.asarray(robot_position, dtype=float) + np.array((0.0, 0.0, 0.6))
    # This generous diagonal offset shows both the chassis and the terrain in
    # front of it, but leaves the user in normal Perspective navigation.
    eye = np.asarray(robot_position, dtype=float) + np.array((-10.0, -10.0, 6.0))
    viewport.camera_path = "/OmniverseKit_Persp"
    set_camera_view(
        eye=eye.tolist(),
        target=target.tolist(),
        camera_prim_path="/OmniverseKit_Persp",
        viewport_api=viewport,
    )


def _create_imu_sensor() -> IMUSensor:
    """Create the ROS IMU as a child of the selected robot chassis."""
    imu_path = (
        f"{DEFAULT_CONFIG.robot_prim_path}/"
        f"{DEFAULT_CONFIG.chassis_relative_path}/imu_ros"
    )
    return IMUSensor(
        prim_path=imu_path,
        name="imu_ros",
        frequency=DEFAULT_CONFIG.publish_hz,
        translation=np.zeros(3),
        orientation=np.array([1.0, 0.0, 0.0, 0.0]),
    )


def _place_warthog(warthog: SingleArticulation) -> None:
    """Clear motion after the authored spawn transform enters physics."""
    warthog.set_linear_velocity(np.zeros(3))
    warthog.set_angular_velocity(np.zeros(3))


def _resolve_wheel_dof_indices(warthog: SingleArticulation) -> tuple[int, ...]:
    indices = []
    for joint_name in DEFAULT_CONFIG.wheel_joint_names:
        index = warthog.get_dof_index(joint_name)
        if index < 0:
            raise RuntimeError(
                f"{DEFAULT_CONFIG.robot_name} wheel joint not found: {joint_name}"
            )
        indices.append(index)
    return tuple(indices)


def _subscribe_keyboard(pressed_keys: set[str]):
    app_window = omni.appwindow.get_default_app_window()
    input_interface = carb.input.acquire_input_interface()
    keyboard = app_window.get_keyboard()
    key_aliases = {
        "W": "W", "UP": "W", "UP_ARROW": "W",
        "A": "A", "LEFT": "A", "LEFT_ARROW": "A",
        "S": "S", "DOWN": "S", "DOWN_ARROW": "S",
        "D": "D", "RIGHT": "D", "RIGHT_ARROW": "D",
    }

    def on_keyboard_event(event, *_args, **_kwargs):
        raw_key_name = keyboard_input_name(event.input)
        key_name = key_aliases.get(raw_key_name)
        if key_name is None:
            return True
        if event.type in (
            carb.input.KeyboardEventType.KEY_PRESS,
            carb.input.KeyboardEventType.KEY_REPEAT,
        ):
            pressed_keys.add(key_name)
            print(f"Drive input: {raw_key_name} -> {key_name} pressed", flush=True)
        elif event.type == carb.input.KeyboardEventType.KEY_RELEASE:
            pressed_keys.discard(key_name)
            print(f"Drive input: {raw_key_name} -> {key_name} released", flush=True)
        return True

    subscription = input_interface.subscribe_to_keyboard_events(
        keyboard, on_keyboard_event
    )
    return app_window, input_interface, keyboard, subscription


def _apply_drive_command(
    warthog: SingleArticulation,
    wheel_indices: tuple[int, ...],
    pressed_keys: set[str],
) -> None:
    global _LAST_DRIVE_SOURCE
    selection = _DRIVE_ARBITER.select(
        pressed=frozenset(pressed_keys),
        now=time.monotonic(),
        manual_linear_speed=DEFAULT_CONFIG.linear_speed,
        manual_angular_speed=math.radians(DEFAULT_CONFIG.angular_speed_degrees),
    )
    if selection.source != _LAST_DRIVE_SOURCE:
        print(f"Drive source: {selection.source}", flush=True)
        _LAST_DRIVE_SOURCE = selection.source
    linear, angular = _DRIVE_COMMAND.update_twist(
        requested_linear=selection.linear,
        requested_angular=selection.angular,
        max_linear_speed=DEFAULT_CONFIG.linear_speed,
        low_speed_angular_speed=math.radians(DEFAULT_CONFIG.angular_speed_degrees),
        high_speed_angular_speed=math.radians(DEFAULT_CONFIG.high_speed_turn_degrees),
        linear_acceleration=DEFAULT_CONFIG.drive_acceleration_mps2,
        braking_acceleration=DEFAULT_CONFIG.drive_braking_mps2,
        angular_acceleration=math.radians(DEFAULT_CONFIG.angular_acceleration_degrees_per_s2),
        dt=1.0 / SIMULATION_HZ,
        turn_in_place_angular_speed=math.radians(
            DEFAULT_CONFIG.turn_in_place_activation_degrees_per_s
        ),
        turn_in_place_entry_speed=DEFAULT_CONFIG.turn_in_place_entry_speed_mps,
        immediate_brake_on_stop=DEFAULT_CONFIG.immediate_brake_on_stop,
    )
    left, right = wheel_angular_velocities(
        linear,
        angular,
        DEFAULT_CONFIG.wheel_radius,
        DEFAULT_CONFIG.track_width,
    )
    warthog._articulation_view.set_joint_velocity_targets(
        velocities=np.array([left, right, left, right]),
        joint_indices=list(wheel_indices),
    )


def _ensure_warthog_physics(warthog: SingleArticulation) -> bool:
    """Restore the PhysX articulation handle after a stage/timeline refresh."""
    if warthog._articulation_view.is_physics_handle_valid():
        return True
    if SimulationManager.get_physics_sim_view() is None:
        return False
    print(
        f"{DEFAULT_CONFIG.robot_name} physics view was invalid; reinitializing...",
        flush=True,
    )
    warthog.initialize()
    return warthog._articulation_view.is_physics_handle_valid()


def _stop_warthog(warthog: SingleArticulation, wheel_indices: tuple[int, ...]) -> None:
    warthog._articulation_view.set_joint_velocity_targets(
        velocities=np.zeros(4),
        joint_indices=list(wheel_indices),
    )


def _attach_camera_info_writer(
    render_product: str,
    frame_id: str,
    topic_name: str,
    step_size: int,
):
    from isaacsim.ros2.bridge import read_camera_info

    camera_info, _ = read_camera_info(render_product_path=render_product)
    info_writer = rep.writers.get("ROS2PublishCameraInfo")
    info_writer.initialize(
        frameId=frame_id,
        nodeNamespace="",
        queueSize=1,
        topicName=topic_name,
        width=camera_info.width,
        height=camera_info.height,
        projectionType=camera_info.distortion_model,
        k=camera_info.k.reshape([1, 9]),
        r=camera_info.r.reshape([1, 9]),
        p=camera_info.p.reshape([1, 12]),
        physicalDistortionModel=camera_info.distortion_model,
        physicalDistortionCoefficients=camera_info.d,
    )
    info_writer.attach([render_product])
    info_gate = omni.syntheticdata.SyntheticData._get_node_path(
        "PostProcessDispatchIsaacSimulationGate", render_product
    )
    og.Controller.attribute(info_gate + ".inputs:step").set(step_size)
    return info_writer


def _create_camera_writers(rgb_camera: Camera, depth_camera: Camera):
    """Attach Isaac Sim 5.1 ROS 2 writers to RGB and depth render products."""
    step_size = SIMULATION_HZ // DEFAULT_CONFIG.publish_hz

    rgb_render_product = rgb_camera._render_product_path
    rgb_rendervar = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(
        sd.SensorType.Rgb.name
    )
    rgb_writer = rep.writers.get(rgb_rendervar + "ROS2PublishImage")
    rgb_writer.initialize(
        frameId=DEFAULT_CONFIG.frame_id,
        nodeNamespace="",
        queueSize=1,
        topicName=DEFAULT_CONFIG.image_topic,
    )
    rgb_writer.attach([rgb_render_product])
    rgb_gate = omni.syntheticdata.SyntheticData._get_node_path(
        rgb_rendervar + "IsaacSimulationGate", rgb_render_product
    )
    og.Controller.attribute(rgb_gate + ".inputs:step").set(step_size)

    info_writer = _attach_camera_info_writer(
        rgb_render_product,
        DEFAULT_CONFIG.frame_id,
        DEFAULT_CONFIG.camera_info_topic,
        step_size,
    )

    depth_render_product = depth_camera._render_product_path
    depth_rendervar = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(
        sd.SensorType.DistanceToImagePlane.name
    )
    depth_writer = rep.writers.get(depth_rendervar + "ROS2PublishImage")
    depth_writer.initialize(
        frameId=DEFAULT_CONFIG.depth_frame_id,
        nodeNamespace="",
        queueSize=1,
        topicName=DEFAULT_CONFIG.depth_image_topic,
    )
    depth_writer.attach([depth_render_product])
    depth_gate = omni.syntheticdata.SyntheticData._get_node_path(
        depth_rendervar + "IsaacSimulationGate", depth_render_product
    )
    og.Controller.attribute(depth_gate + ".inputs:step").set(step_size)

    depth_info_writer = _attach_camera_info_writer(
        depth_render_product,
        DEFAULT_CONFIG.depth_frame_id,
        DEFAULT_CONFIG.depth_camera_info_topic,
        step_size,
    )

    return (
        rgb_render_product,
        depth_render_product,
        rgb_writer,
        depth_writer,
        info_writer,
        depth_info_writer,
    )


def _after_scene_created(stage) -> None:
    """Optional scene hook for specialised entry points.

    The tile-streaming runtime installs its collision ray probe here.  Keeping
    this independent from RGB/depth camera construction lets Chrono mode omit
    every render product without omitting the safety sensor.
    """
    del stage


def main() -> int:
    global AUTONOMY_DEPTH_CAMERA, AUTONOMY_RGB_CAMERA, _LATERAL_TRACTION_DAMPER
    simulation_context = None
    warthog = None
    wheel_indices = None
    app_window = None
    input_interface = None
    keyboard = None
    keyboard_subscription = None
    pressed_keys = set()
    rgb_render_product = None
    depth_render_product = None
    third_person_camera_path = None
    cinematic_camera_path = None
    rgb_writer = None
    depth_writer = None
    info_writer = None
    depth_info_writer = None
    depth_camera = None
    imu_sensor = None
    cmd_vel_subscriber = None

    try:
        if not CHRONO_MODE:
            enable_extension("isaacsim.ros2.bridge")
            enable_extension("isaacsim.sensors.physics")
        simulation_app.update()
        if not CHRONO_MODE and not HEADLESS_CHECK:
            cmd_vel_subscriber = _RosCmdVelSubscriber(DEFAULT_CONFIG.cmd_vel_topic)

        omni.usd.get_context().new_stage()
        simulation_app.update()
        (
            terrain_path,
            hdr_path,
            warthog_path,
            terrain_bounds,
            hidden_sensor_visuals,
        ) = _create_scene()
        _after_scene_created(omni.usd.get_context().get_stage())

        simulation_context = SimulationContext(
            stage_units_in_meters=1.0,
            physics_dt=1.0 / SIMULATION_HZ,
            rendering_dt=1.0 / SIMULATION_HZ,
            physics_prim_path=DEFAULT_CONFIG.physics_scene_prim_path,
        )
        if not CHRONO_MODE:
            third_person_camera_path = _create_third_person_camera(
                omni.usd.get_context().get_stage()
            )
            cinematic_camera_path = _create_cinematic_camera(
                omni.usd.get_context().get_stage()
            )
            rgb_camera, depth_camera = _create_robot_cameras(
                omni.usd.get_context().get_stage()
            )
            AUTONOMY_RGB_CAMERA = rgb_camera
            AUTONOMY_DEPTH_CAMERA = depth_camera
            imu_sensor = _create_imu_sensor()
            (
                rgb_render_product,
                depth_render_product,
                rgb_writer,
                depth_writer,
                info_writer,
                depth_info_writer,
            ) = _create_camera_writers(rgb_camera, depth_camera)
            _create_clock_graph(DEFAULT_CONFIG.clock_topic)
            _create_imu_graph(imu_sensor.prim_path)
            _create_joint_state_graph(DEFAULT_CONFIG.articulation_prim_path)
            _create_transform_tree_graph(
                f"{DEFAULT_CONFIG.robot_prim_path}/"
                f"{DEFAULT_CONFIG.chassis_relative_path}"
            )

        simulation_context.initialize_physics()
        simulation_context.play()
        simulation_context.step(render=not CHRONO_MODE)
        warthog = SingleArticulation(
            prim_path=DEFAULT_CONFIG.articulation_prim_path,
            name=DEFAULT_CONFIG.robot_name.lower(),
        )
        warthog.initialize()
        _place_warthog(warthog)
        if not CHRONO_MODE:
            _set_startup_perspective_view(warthog)
        wheel_indices = _resolve_wheel_dof_indices(warthog)
        _stop_warthog(warthog, wheel_indices)
        for _ in range(SIMULATION_HZ):
            simulation_context.step(render=not CHRONO_MODE)
        settled_position, settled_orientation = warthog.get_world_pose()
        if not HEADLESS_CHECK:
            (
                app_window,
                input_interface,
                keyboard,
                keyboard_subscription,
            ) = _subscribe_keyboard(pressed_keys)
        print(f"Terrain USD: {terrain_path}")
        print(f"HDR sky: {hdr_path}")
        print(f"{DEFAULT_CONFIG.robot_name} USD: {warthog_path}")
        print(
            f"Hidden {DEFAULT_CONFIG.robot_name} built-in sensor visuals: "
            f"{hidden_sensor_visuals}"
        )
        print(
            f"{DEFAULT_CONFIG.robot_name} requested pose: "
            f"({DEFAULT_CONFIG.spawn_x}, {DEFAULT_CONFIG.spawn_y}, "
            f"{DEFAULT_CONFIG.spawn_z})"
        )
        print(f"{DEFAULT_CONFIG.robot_name} settled pose: {settled_position}")
        print(
            f"{DEFAULT_CONFIG.robot_name} settled orientation: "
            f"{settled_orientation}"
        )
        print(
            f"{DEFAULT_CONFIG.robot_name} wheel DOF indices: {wheel_indices}"
        )
        if CHRONO_MODE:
            print(
                "Chrono fast mode: 60 Hz physics/raycast, no viewport, RGB/depth, "
                "IMU, ROS publishers, or keyboard input",
                flush=True,
            )
        else:
            print(f"Mounted RGB camera: {DEFAULT_CONFIG.robot_prim_path}/base_link/camera_rgb")
            print(
                f"Mounted depth camera: "
                f"{DEFAULT_CONFIG.robot_prim_path}/base_link/camera_depth"
            )
            print(
                "Third-person viewport camera: "
                f"{third_person_camera_path} (available from the Camera menu)"
            )
            print(
                "Cinematic rear-right camera: "
                f"{cinematic_camera_path} (select it from the viewport Camera menu)"
            )
            print(f"Mounted IMU: {imu_sensor.prim_path}")
            print(
                "Camera chassis-local pose: "
                f"translate={DEFAULT_CONFIG.camera_translation}, "
                f"orientXYZ={DEFAULT_CONFIG.camera_orientation_xyz}, "
                f"focalLength={DEFAULT_CONFIG.focal_length}"
            )
            print(
                "Depth camera chassis-local pose: "
                f"translate={DEFAULT_CONFIG.depth_camera_translation}, "
                f"orientXYZ={DEFAULT_CONFIG.depth_camera_orientation_xyz}, "
                f"focalLength={DEFAULT_CONFIG.depth_focal_length}"
            )
            print("Drive controls: W/A/S/D or arrow keys (click the Isaac Sim window first)")
            print(
                f"ROS 2 drive: {DEFAULT_CONFIG.cmd_vel_topic} "
                f"(geometry_msgs/msg/Twist, {DEFAULT_CONFIG.cmd_vel_timeout_s:.1f} s timeout; "
                "held manual keys take exclusive priority)"
            )
        print(
            f"Terrain bounds: min={terrain_bounds.GetMin()} "
            f"max={terrain_bounds.GetMax()}"
        )
        if not CHRONO_MODE:
            print(
                "Publishing RGB camera: "
                f"{DEFAULT_CONFIG.image_topic} ({DEFAULT_CONFIG.width}x"
                f"{DEFAULT_CONFIG.height} @ ~{DEFAULT_CONFIG.publish_hz} Hz)"
            )
            print(
                "Publishing depth camera: "
                f"{DEFAULT_CONFIG.depth_image_topic} ({DEFAULT_CONFIG.width}x"
                f"{DEFAULT_CONFIG.height} @ ~{DEFAULT_CONFIG.publish_hz} Hz)"
            )
            print(f"Publishing IMU: {DEFAULT_CONFIG.imu_topic} ({DEFAULT_CONFIG.imu_frame_id})")
            print(f"Publishing wheel joint states: {DEFAULT_CONFIG.joint_state_topic}")
            if ORIGIN_SHIFT_VIDEO_CAPTURE_ENABLED:
                _start_origin_shift_rgb_capture(
                    f"{DEFAULT_CONFIG.robot_prim_path}/"
                    f"{DEFAULT_CONFIG.chassis_relative_path}/camera_rgb"
                )

        if HEADLESS_CHECK:
            pressed_keys.add("W")
            for _ in range(10):
                _apply_drive_command(warthog, wheel_indices, pressed_keys)
                if _LATERAL_TRACTION_DAMPER is not None:
                    _LATERAL_TRACTION_DAMPER.apply(warthog)
                simulation_context.step(render=not CHRONO_MODE)
            forward_velocity = warthog.get_joint_velocities()[list(wheel_indices)]

            pressed_keys.clear()
            pressed_keys.add("S")
            for _ in range(10):
                _apply_drive_command(warthog, wheel_indices, pressed_keys)
                simulation_context.step(render=not CHRONO_MODE)
            reverse_velocity = warthog.get_joint_velocities()[list(wheel_indices)]
            if not np.all(forward_velocity > 0.0):
                raise RuntimeError(
                    f"Forward wheel response check failed: {forward_velocity}"
                )
            if not np.all(reverse_velocity < 0.0):
                raise RuntimeError(
                    f"Reverse wheel response check failed: {reverse_velocity}"
                )
            print(
                "Drive reversal check passed: "
                f"forward={forward_velocity}, reverse={reverse_velocity}"
            )
            return 0

        timeline = omni.timeline.get_timeline_interface()
        while simulation_app.is_running():
            if cmd_vel_subscriber is not None:
                cmd_vel_subscriber.spin_once()
            if not timeline.is_playing():
                pressed_keys.clear()
                _DRIVE_ARBITER.clear_cmd_vel()
                simulation_app.update()
                continue
            if not _ensure_warthog_physics(warthog):
                simulation_app.update()
                continue
            _apply_drive_command(warthog, wheel_indices, pressed_keys)
            if _LATERAL_TRACTION_DAMPER is not None:
                _LATERAL_TRACTION_DAMPER.apply(warthog)
            simulation_context.step(render=not CHRONO_MODE)
        return 0
    except KeyboardInterrupt:
        return 0
    except Exception as error:
        print(f"RGB/depth camera example failed: {error}", flush=True)
        return 1
    finally:
        AUTONOMY_DEPTH_CAMERA = None
        AUTONOMY_RGB_CAMERA = None
        _LATERAL_TRACTION_DAMPER = None
        if cmd_vel_subscriber is not None:
            try:
                cmd_vel_subscriber.close()
            except Exception as close_error:
                print(f"Unable to close cmd_vel subscriber: {close_error}")
        if warthog is not None and wheel_indices is not None:
            try:
                _stop_warthog(warthog, wheel_indices)
            except Exception as stop_error:
                print(f"Unable to stop Warthog during shutdown: {stop_error}")
        if input_interface is not None and keyboard_subscription is not None:
            input_interface.unsubscribe_to_keyboard_events(
                keyboard, keyboard_subscription
            )
        if rgb_render_product is not None:
            if rgb_writer is not None:
                rgb_writer.detach()
            if info_writer is not None:
                info_writer.detach()
        if depth_render_product is not None:
            if depth_writer is not None:
                depth_writer.detach()
            if depth_info_writer is not None:
                depth_info_writer.detach()
        if simulation_context is not None:
            simulation_context.stop()
        simulation_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
