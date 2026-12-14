#!/usr/bin/env python3
"""Run the Warthog scene with robot-centred circular visual tile streaming.

This is intentionally a separate entry point: the existing single-terrain
runtime remains unchanged while tile streaming is being introduced.
"""

from __future__ import annotations

from dataclasses import replace
from datetime import datetime
from pathlib import Path
import ctypes
import csv
import math
import os

import warthog_rgb_depth_ros2 as runtime
from crevasse_avoidance_test import (
    CrevasseAvoidanceTestController,
    CrevasseFallDetector,
    LongRunRaycastAvoidanceController,
    LongRunRoute,
    TestRoute,
    ray_bundle_is_dangerous,
    yaw_from_wxyz,
)
from crevasse_avoidance_run_log import CrevasseAvoidanceRunLogger
from rgbd_obstacle_gate import RgbdObstacleGate, RgbdObstacleGateConfig
from tile_manifest import (
    TerrainTile,
    circle_centered_tile_keys,
    collision_window_origin,
    collision_window_origin_for_position,
    scan_tiles,
    tile_index_for_position,
    window_keys,
)
from global_local_frame import GlobalLocalFrame

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade


_BASE_LOAD_TERRAIN = runtime._load_terrain
_COLLISION_TILE_WINDOW: CollisionTileWindow | None = None
# The map coordinate authority is a Python float64 frame.  The live USD and
# PhysX scene use only local coordinates around this frame's moving origin.
_GLOBAL_LOCAL_FRAME: GlobalLocalFrame | None = None
_ORIGIN_REBASER = None
_CREVASSE_RAY_PROBE = None
_RGBD_OBSTACLE_PROBE = None
_CREVASSE_AVOIDANCE_TEST_ENABLED = os.environ.get("CREVASSE_AVOIDANCE_TEST") == "1"
_CREVASSE_LONG_RUN_ENABLED = os.environ.get("CREVASSE_LONG_RUN") == "1"
_CREVASSE_AVOIDANCE_CONTROLLER: CrevasseAvoidanceTestController | LongRunRaycastAvoidanceController | None = None
_SLOPE_ROUTE_FILE = os.environ.get("CREVASSE_SLOPE_ROUTE_FILE")
_ROUTE_FILE = os.environ.get("CREVASSE_ROUTE_FILE") or _SLOPE_ROUTE_FILE
if _ROUTE_FILE and not _CREVASSE_LONG_RUN_ENABLED:
    raise RuntimeError("CREVASSE_ROUTE_FILE requires CREVASSE_LONG_RUN=1")
_CREVASSE_TEST_ROUTE = (
    LongRunRoute.from_json(_ROUTE_FILE)
    if _ROUTE_FILE
    else LongRunRoute() if _CREVASSE_LONG_RUN_ENABLED else TestRoute()
)
_CREVASSE_RUN_LOGGER: CrevasseAvoidanceRunLogger | None = None
_CREVASSE_FALL_DETECTOR: CrevasseFallDetector | None = None
_CREVASSE_AUTO_EXIT = os.environ.get("CREVASSE_AVOIDANCE_AUTO_EXIT", "1") == "1"
_CREVASSE_EXIT_REQUESTED = False
_AUTONOMOUS_DRIVE_COMMAND = runtime.StableDriveCommand()
_SCENARIO_EVALUATION_ENABLED = os.environ.get("SCENARIO_EVALUATION") == "1"
_SCENARIO_WATCHDOG = None
_WHEEL_PIVOT_DIAGNOSTIC_ENABLED = os.environ.get("WARTHOG_PIVOT_DIAGNOSTIC") == "1"
_WHEEL_PIVOT_WHEELS_ONLY = os.environ.get("WARTHOG_PIVOT_WHEELS_ONLY") == "1"
_WHEEL_STRAIGHT_DIAGNOSTIC_ENABLED = os.environ.get("WARTHOG_STRAIGHT_DIAGNOSTIC") == "1"
_WHEEL_PIVOT_DIAGNOSTIC = None
_WHEEL_STRAIGHT_DIAGNOSTIC = None
# Opt-in frame-level evidence for a paused origin-shift transaction.  It is
# isolated from normal runs and records the mounted RGB sensor itself, not a
# desktop screenshot or a ROS subscriber copy.
_ORIGIN_SHIFT_FRAME_AUDIT_ENABLED = os.environ.get("ORIGIN_SHIFT_FRAME_AUDIT") == "1"
_ORIGIN_SHIFT_FRAME_AUDIT = None
# Unlike the frame audit, this timer does not read, copy, or save camera
# images.  It is used by the ROS bag validation launcher, where the actual
# ROS2PublishImage/Imu/TF writers are the only data-production path.
_ORIGIN_SHIFT_RECORD_DURATION_S = float(
    os.environ.get("ORIGIN_SHIFT_RECORD_DURATION_S", "0.0")
)
_ORIGIN_SHIFT_RECORD_START_TIME_S: float | None = None
# Test-only hook for a visual continuity audit.  It schedules one normal,
# paused native rebase after a duration of simulated time, independent of the
# rover's travel axis.  Production runs leave this unset and keep their
# distance-triggered 2 km policy.
_ORIGIN_SHIFT_AUDIT_FORCE_AFTER_S = float(
    os.environ.get("ORIGIN_SHIFT_AUDIT_FORCE_AFTER_S", "-1.0")
)
_ORIGIN_SHIFT_AUDIT_FORCE_DELTA_X_M = float(
    os.environ.get("ORIGIN_SHIFT_AUDIT_FORCE_DELTA_X_M", "0.0")
)
_ORIGIN_SHIFT_AUDIT_FORCE_DELTA_Y_M = float(
    os.environ.get("ORIGIN_SHIFT_AUDIT_FORCE_DELTA_Y_M", "0.0")
)
_ORIGIN_SHIFT_AUDIT_FORCE_DONE = False
# This is used solely by the close-container visual continuity audit.  Normal
# streamed runs retain visible container collision exactly as before.
_ORIGIN_SHIFT_AUDIT_DISABLE_CONTAINER_COLLISION = (
    os.environ.get("ORIGIN_SHIFT_AUDIT_DISABLE_CONTAINER_COLLISION") == "1"
)
_FLAT_COLLISION_AUDIT = os.environ.get("WARTHOG_FLAT_COLLISION_AUDIT") == "1"
_PHYSICS_CHASSIS_PATH = f"{runtime.DEFAULT_CONFIG.robot_prim_path}/chassis_link"
_PHYSICS_LEFT_DIFF_PATH = f"{runtime.DEFAULT_CONFIG.robot_prim_path}/left_diff_unit_link"
_PHYSICS_RIGHT_DIFF_PATH = f"{runtime.DEFAULT_CONFIG.robot_prim_path}/right_diff_unit_link"
_PHYSICS_WHEEL_LINK_PATHS = tuple(
    f"{runtime.DEFAULT_CONFIG.robot_prim_path}/"
    f"{joint_name.removesuffix('_joint')}_link"
    for joint_name in runtime.DEFAULT_CONFIG.wheel_joint_names
)

_TILE_SNOW_PBR_PATH = "/World/materials/TileSnowPBR"
_TILE_SNOW_PBR_TEXTURES = {
    "base_color": "displacment snow_BaseColor.jpg",
    "normal": "displacment snow_Normal.jpg",
}
# The material is projected in world metres because the terrain mesh has no
# texture-coordinate primvar.  A low-frequency colour/normal layer and an
# independently transformed detail-normal layer avoid a visibly square 12 m
# repeat without introducing a per-tile UV seam.
_TILE_SNOW_PBR_BASE_REPEAT_M = 48.0
_TILE_SNOW_PBR_DETAIL_REPEAT_M = 7.0


class _ScenarioWatchdog:
    """Terminal guards for a repeatable long-distance evaluation run.

    It observes only the goal distance and elapsed simulated time.  It neither
    changes PhysX nor informs the controller, so a failure is diagnosable
    rather than silently corrected by test-only behaviour.
    """

    def __init__(self, goal: tuple[float, float]) -> None:
        self._goal = goal
        self._elapsed_s = 0.0
        self._last_progress_s = 0.0
        self._best_distance_m = float("inf")
        self._max_duration_s = float(os.environ.get("SCENARIO_MAX_DURATION_S", "9000"))
        self._stall_window_s = float(os.environ.get("SCENARIO_STALL_WINDOW_S", "300"))
        self._minimum_progress_m = float(os.environ.get("SCENARIO_MIN_PROGRESS_M", "10"))

    def update(self, x: float, y: float, dt: float) -> str | None:
        self._elapsed_s += dt
        distance = math.dist((x, y), self._goal)
        if distance <= self._best_distance_m - self._minimum_progress_m:
            self._best_distance_m = distance
            self._last_progress_s = self._elapsed_s
        elif self._best_distance_m == float("inf"):
            self._best_distance_m = distance
            self._last_progress_s = self._elapsed_s
        if self._elapsed_s >= self._max_duration_s:
            return "scenario_timeout"
        if self._elapsed_s - self._last_progress_s >= self._stall_window_s:
            return "scenario_progress_stalled"
        return None


class _OriginShiftFrameAudit:
    """Save ordered mounted-RGB frames and pose evidence across one rebase.

    It intentionally captures two extra frames while the timeline is paused:
    one after the pause has settled and one after native PhysX/static-tile
    synchronization has settled.  This makes the pause transaction visible in
    the output sequence instead of hiding it behind a wall-clock video gap.
    """

    def __init__(self) -> None:
        self._sample_every_steps = int(
            os.environ.get("ORIGIN_SHIFT_AUDIT_SAMPLE_EVERY_STEPS", "2")
        )
        self._duration_s = float(os.environ.get("ORIGIN_SHIFT_AUDIT_DURATION_S", "60"))
        if self._sample_every_steps <= 0 or self._duration_s <= 0.0:
            raise ValueError("Origin-shift frame-audit parameters must be positive")
        run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.output_dir = (
            Path(__file__).resolve().parents[1]
            / "outputs"
            / "origin_shift_frame_audit"
            / run_id
        )
        self.frames_dir = self.output_dir / "rgb_frames"
        self.frames_dir.mkdir(parents=True, exist_ok=False)
        self._rows: list[tuple[object, ...]] = []
        self._sequence = 0
        self._step_count = 0
        self._start_time_s: float | None = None
        self._finished = False

    @property
    def finished(self) -> bool:
        return self._finished

    def _simulation_time_s(self) -> float:
        return float(runtime.omni.timeline.get_timeline_interface().get_current_time())

    def capture(self, label: str, warthog) -> None:
        """Capture the current rendered sensor state and its two coordinate forms."""
        if self._finished:
            return
        sim_time_s = self._simulation_time_s()
        if self._start_time_s is None:
            self._start_time_s = sim_time_s
        position, orientation = warthog.get_world_pose()
        local_x, local_y, local_z = (float(position[0]), float(position[1]), float(position[2]))
        global_x, global_y = _global_xy(local_x, local_y)
        frame = runtime.get_autonomy_rgb_frame()
        filename = ""
        frame_state = "unavailable"
        if frame is not None:
            from PIL import Image

            image = runtime.np.asarray(frame)
            if image.ndim == 3 and image.shape[2] >= 3:
                # The mounted Isaac camera returns RGBA; save only the actual
                # RGB channels with no viewport UI or artificial overlay.
                image = runtime.np.asarray(image[:, :, :3], dtype=runtime.np.uint8)
                filename = f"frame_{self._sequence:06d}.png"
                Image.fromarray(image, mode="RGB").save(self.frames_dir / filename)
                frame_state = "saved"
        self._rows.append((
            self._sequence,
            f"{sim_time_s:.9f}",
            label,
            frame_state,
            filename,
            f"{local_x:.9f}", f"{local_y:.9f}", f"{local_z:.9f}",
            f"{global_x:.9f}", f"{global_y:.9f}",
            f"{yaw_from_wxyz(orientation):.9f}",
        ))
        self._sequence += 1

    def sample_before_step(self, warthog) -> None:
        """Record the ordinary rendered sensor stream at 30 Hz (60 Hz / 2)."""
        if self._finished:
            return
        self._step_count += 1
        sim_time_s = self._simulation_time_s()
        if self._start_time_s is None:
            self._start_time_s = sim_time_s
        if sim_time_s - self._start_time_s >= self._duration_s:
            self._finished = True
            return
        if self._step_count % self._sample_every_steps == 0:
            self.capture("running", warthog)

    def finish(self) -> Path:
        self._finished = True
        output = self.output_dir / "frame_audit.csv"
        with output.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow((
                "sequence", "simulation_time_s", "state", "frame_state", "filename",
                "local_x_m", "local_y_m", "local_z_m", "global_x_m", "global_y_m", "yaw_rad",
            ))
            writer.writerows(self._rows)
        return output


class _PausedNativeOriginRebaser:
    """One safe, paused native PhysX rebase transaction for the live stage.

    The lab plugin owns no production scene data: it only discovers the
    active PhysicsScene and exposes ``PxScene::shiftOrigin``.  This class is
    deliberately the single writer of the cumulative map origin.  Terrain
    USD transforms are shifted in the same paused transaction so static
    colliders and rendered tiles remain in the robot-local frame.
    """

    def __init__(self) -> None:
        self._native = None
        self._attached = False

    def _attach(self) -> None:
        if self._attached:
            return
        native_root = Path(__file__).resolve().parents[1] / "native"
        extension_root = native_root / "physx.origin_shift.lab-0.1.0"
        plugin = extension_root / "bin/libphysx.origin_shift.lab.plugin.so"
        if not plugin.is_file():
            raise RuntimeError(f"Floating-origin native plugin is missing: {plugin}")
        # Keep the plugin lifecycle under Kit so its Carb dependencies and
        # stage-cache callbacks are registered before the C ABI is acquired.
        import omni.kit.app
        manager = runtime.omni.kit.app.get_app().get_extension_manager()
        manager.add_path(str(native_root))
        if not manager.set_extension_enabled_immediate("physx.origin_shift.lab", True):
            raise RuntimeError("Cannot enable production PhysX origin-shift extension")
        for _ in range(3):
            runtime.simulation_app.update()
        native = ctypes.CDLL(str(plugin), mode=os.RTLD_NOW | os.RTLD_NOLOAD)
        native.originShiftLabStart.restype = ctypes.c_uint32
        native.originShiftLabStop.restype = None
        native.originShiftLabAttachStage.argtypes = [ctypes.c_long]
        native.originShiftLabAttachStage.restype = ctypes.c_uint32
        native.originShiftLabDetachStage.restype = None
        native.originShiftLabStep4ApplyNow.argtypes = [
            ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_uint32,
        ]
        native.originShiftLabStep4ApplyNow.restype = ctypes.c_uint32
        native.originShiftLabGetLastReport.restype = ctypes.c_char_p
        if not native.originShiftLabStart() or not native.originShiftLabAttachStage(
            runtime.omni.usd.get_context().get_stage_id()
        ):
            report = native.originShiftLabGetLastReport().decode("utf-8", "replace")
            raise RuntimeError(f"Floating-origin plugin attach failed: {report}")
        self._native = native
        self._attached = True

    def rebase_if_needed(self, local_position, warthog=None, forced_delta=None) -> bool:
        global _GLOBAL_LOCAL_FRAME, _COLLISION_TILE_WINDOW, _ORIGIN_SHIFT_FRAME_AUDIT
        frame = _GLOBAL_LOCAL_FRAME
        if frame is None:
            raise RuntimeError("Floating-origin frame was not initialized")
        if forced_delta is None:
            dx, dy = frame.rebase_delta_for_local(
                float(local_position[0]), float(local_position[1])
            )
        else:
            dx, dy = (float(forced_delta[0]), float(forced_delta[1]))
        if dx == 0.0 and dy == 0.0:
            return False
        self._attach()
        timeline = runtime.omni.timeline.get_timeline_interface()
        was_playing = timeline.is_playing()
        if was_playing:
            timeline.pause()
        runtime.simulation_app.update()
        if timeline.is_playing():
            raise RuntimeError("Floating-origin transaction refused: timeline did not pause")
        if _ORIGIN_SHIFT_FRAME_AUDIT is not None and warthog is not None:
            _ORIGIN_SHIFT_FRAME_AUDIT.capture("paused_before_shift", warthog)
        assert self._native is not None
        if not self._native.originShiftLabStep4ApplyNow(1, float(dx), float(dy), 0.0, 1):
            report = self._native.originShiftLabGetLastReport().decode("utf-8", "replace")
            raise RuntimeError(f"PhysX shiftOrigin failed: {report}")
        # PxScene::shiftOrigin(+delta) makes actor coordinates local-delta.
        # Apply that same physical displacement to all static resident tile
        # transforms before the timeline resumes; dynamic Warthog links were
        # already shifted by PhysX and are intentionally not authored here.
        if _COLLISION_TILE_WINDOW is None:
            raise RuntimeError("Floating-origin transaction has no tile window")
        _COLLISION_TILE_WINDOW.rebase_static_tiles(dx, dy)
        frame.commit_rebase(dx, dy)
        runtime.simulation_app.update()
        if _ORIGIN_SHIFT_FRAME_AUDIT is not None and warthog is not None:
            _ORIGIN_SHIFT_FRAME_AUDIT.capture("paused_after_shift", warthog)
        if was_playing:
            timeline.play()
        gx, gy = frame.local_to_global(float(local_position[0]) - dx, float(local_position[1]) - dy)
        print(
            "Floating-origin rebase: "
            f"delta=({dx:.1f}, {dy:.1f}) m; origin=({frame.global_origin_x:.3f}, {frame.global_origin_y:.3f}) m; "
            f"robot_global=({gx:.3f}, {gy:.3f}) m",
            flush=True,
        )
        return True

    def close(self) -> None:
        if self._native is not None:
            self._native.originShiftLabDetachStage()
            self._native.originShiftLabStop()
        self._native = None
        self._attached = False

# The normal tile-streaming launcher stays manual.  Only the dedicated
# demonstration launcher opts into this deterministic crossing.
if _CREVASSE_AVOIDANCE_TEST_ENABLED:
    runtime.DEFAULT_CONFIG = replace(
        runtime.DEFAULT_CONFIG,
        tile_stream_spawn_x=_CREVASSE_TEST_ROUTE.start_x,
        tile_stream_spawn_y=_CREVASSE_TEST_ROUTE.start_y,
    )
elif _WHEEL_PIVOT_DIAGNOSTIC_ENABLED or _WHEEL_STRAIGHT_DIAGNOSTIC_ENABLED:
    # Same tile and flat approach area as the reproducible first-crevasse
    # scenario, but with every avoidance controller disabled.
    runtime.DEFAULT_CONFIG = replace(
        runtime.DEFAULT_CONFIG,
        tile_stream_spawn_x=16250.0,
        tile_stream_spawn_y=4510.0,
    )

# A map-global start override is useful for repeatable tests anywhere in the
# 50 x 50 tile directory.  Both coordinates are required so an accidental
# shell variable cannot silently produce a mixed coordinate frame.
_SPAWN_GLOBAL_X_OVERRIDE = os.environ.get("TILE_STREAM_SPAWN_GLOBAL_X")
_SPAWN_GLOBAL_Y_OVERRIDE = os.environ.get("TILE_STREAM_SPAWN_GLOBAL_Y")
if (_SPAWN_GLOBAL_X_OVERRIDE is None) != (_SPAWN_GLOBAL_Y_OVERRIDE is None):
    raise RuntimeError(
        "Set both TILE_STREAM_SPAWN_GLOBAL_X and TILE_STREAM_SPAWN_GLOBAL_Y, or neither"
    )
if _SPAWN_GLOBAL_X_OVERRIDE is not None:
    runtime.DEFAULT_CONFIG = replace(
        runtime.DEFAULT_CONFIG,
        tile_stream_spawn_x=float(_SPAWN_GLOBAL_X_OVERRIDE),
        tile_stream_spawn_y=float(_SPAWN_GLOBAL_Y_OVERRIDE),
    )
_SPAWN_YAW_OVERRIDE = os.environ.get("TILE_STREAM_SPAWN_YAW_DEGREES")
if _SPAWN_YAW_OVERRIDE is not None:
    runtime.DEFAULT_CONFIG = replace(
        runtime.DEFAULT_CONFIG,
        spawn_yaw_degrees=float(_SPAWN_YAW_OVERRIDE),
    )


class WheelPivotDiagnostic:
    """Controller-bypass test for the Warthog drivetrain on the live terrain.

    It deliberately contains no raycast, route, heading follower, or command
    smoothing.  It executes two identical fixed sequences: hold, 30-degree
    pivot, hold, then four equal forward wheel targets.  The second pivot is
    essential because the reported failure begins after the second avoidance
    turn.  The resulting yaw and displacement distinguish a controller
    transition fault from a mechanical wheel/contact fault.
    """

    def __init__(self, output_dir: Path) -> None:
        self.phase = "HOLD_BEFORE"
        self._elapsed_s = 0.0
        self._start_yaw: float | None = None
        self._second_pivot_start_yaw: float | None = None
        self._forward_start: tuple[float, float] | None = None
        self._forward_segment = 1
        self._rows: list[tuple[object, ...]] = []
        self._ground_samples: list[tuple[object, ...]] = []
        self._collision_report: list[tuple[str, str, str, str]] = []
        self._sampled_forward_phases: set[str] = set()
        self._output_dir = output_dir
        self._finished = False

    @property
    def finished(self) -> bool:
        return self._finished

    def update(
        self,
        *,
        x: float,
        y: float,
        yaw: float,
        dt: float,
        wheel_axle_headings: tuple[float, float, float, float],
        body_linear_velocity: tuple[float, float, float],
        body_yaw_rate_rps: float,
    ) -> tuple[float, float]:
        """Return direct left/right wheel targets; neither target is filtered."""
        self._elapsed_s += dt
        if self._start_yaw is None:
            self._start_yaw = yaw
        if self.phase == "HOLD_BEFORE" and self._elapsed_s >= 1.0:
            self.phase = "PIVOT_30"
        elif self.phase == "PIVOT_30":
            yaw_change = abs((yaw - self._start_yaw + math.pi) % (2.0 * math.pi) - math.pi)
            if yaw_change >= math.radians(30.0):
                self.phase = "HOLD_AFTER"
                self._elapsed_s = 0.0
        elif self.phase == "HOLD_AFTER" and self._elapsed_s >= 2.0:
            self.phase = "FORWARD_EQUAL_TARGETS_30"
            self._forward_start = (x, y)
        elif self.phase == "FORWARD_EQUAL_TARGETS_30" and self._forward_start is not None:
            if math.dist((x, y), self._forward_start) >= 8.0:
                self.phase = "HOLD_BETWEEN"
                self._elapsed_s = 0.0
        elif self.phase == "HOLD_BETWEEN" and self._elapsed_s >= 2.0:
            self.phase = "PIVOT_60"
            self._second_pivot_start_yaw = yaw
        elif self.phase == "PIVOT_60":
            assert self._second_pivot_start_yaw is not None
            yaw_change = abs(
                (yaw - self._second_pivot_start_yaw + math.pi) % (2.0 * math.pi) - math.pi
            )
            if yaw_change >= math.radians(30.0):
                self.phase = "HOLD_AFTER_60"
                self._elapsed_s = 0.0
        elif self.phase == "HOLD_AFTER_60" and self._elapsed_s >= 2.0:
            self.phase = "FORWARD_EQUAL_TARGETS_60"
            self._forward_start = (x, y)
            self._forward_segment = 2
        elif self.phase == "FORWARD_EQUAL_TARGETS_60" and self._forward_start is not None:
            if math.dist((x, y), self._forward_start) >= 8.0:
                self.phase = "COMPLETE"
                self._finished = True

        distance_m = (
            math.dist((x, y), self._forward_start)
            if self._forward_start is not None else 0.0
        )
        self._rows.append(
            (
                self._elapsed_s,
                self.phase,
                x,
                y,
                yaw,
                distance_m,
                float(self._forward_segment),
                *wheel_axle_headings,
                *body_linear_velocity,
                body_yaw_rate_rps,
            )
        )
        if self.phase in {"PIVOT_30", "PIVOT_60"}:
            # This produces a pure skid-steer pivot, independent of every
            # route/avoidance controller in the project.
            return -0.85, 0.85
        if self.phase in {"FORWARD_EQUAL_TARGETS_30", "FORWARD_EQUAL_TARGETS_60"}:
            # Deliberately equal: a residual turn target cannot be hidden here.
            return 1.40, 1.40
        return 0.0, 0.0

    def finish(self) -> Path:
        self._output_dir.mkdir(parents=True, exist_ok=True)
        output = self._output_dir / "pivot_drive.csv"
        with output.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow((
                "time_s", "phase", "x_m", "y_m", "yaw_rad",
                "forward_distance_m", "forward_segment",
                "front_left_axle_heading_rad", "front_right_axle_heading_rad",
                "rear_left_axle_heading_rad", "rear_right_axle_heading_rad",
                "body_vx_mps", "body_vy_mps", "body_vz_mps", "body_yaw_rate_rps",
            ))
            writer.writerows(self._rows)
        ground_output = self._output_dir / "ground_slope.csv"
        with ground_output.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow((
                "phase", "x_m", "y_m", "surface_z_m", "dz_dx", "dz_dy",
                "grade_percent", "downhill_heading_rad",
            ))
            writer.writerows(self._ground_samples)
        collision_output = self._output_dir / "wheel_collision_report.csv"
        with collision_output.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(("wheel_link", "status", "collision_path", "type"))
            writer.writerows(self._collision_report)
        return output

    def record_collision_report(self, rows: list[tuple[str, str, str, str]]) -> None:
        self._collision_report = rows

    def should_sample_ground(self) -> bool:
        """Return true once, at the beginning of each direct-drive segment."""
        if not self.phase.startswith("FORWARD_EQUAL_TARGETS"):
            return False
        if self.phase in self._sampled_forward_phases:
            return False
        self._sampled_forward_phases.add(self.phase)
        return True

    def record_ground_sample(
        self,
        *,
        x: float,
        y: float,
        surface_z: float,
        dz_dx: float,
        dz_dy: float,
    ) -> None:
        self._ground_samples.append((
            self.phase,
            x,
            y,
            surface_z,
            dz_dx,
            dz_dy,
            100.0 * math.hypot(dz_dx, dz_dy),
            math.atan2(-dz_dy, -dz_dx),
        ))


class WheelStraightDiagnostic:
    """Direct forward/reverse drivetrain test with no turn or autonomy code."""

    def __init__(self, output_dir: Path, *, segment_distance_m: float = 8.0) -> None:
        if segment_distance_m <= 0.0:
            raise ValueError("segment_distance_m must be positive")
        self.phase = "HOLD_BEFORE"
        self._segment_distance_m = float(segment_distance_m)
        self._elapsed_s = 0.0
        self._segment_start: tuple[float, float] | None = None
        self._rows: list[tuple[float, str, float, float, float, float]] = []
        self._ground_samples: list[tuple[object, ...]] = []
        self._collision_report: list[tuple[str, str, str, str]] = []
        self._sampled_phases: set[str] = set()
        self._output_dir = output_dir
        self._finished = False

    @property
    def finished(self) -> bool:
        return self._finished

    def update(self, *, x: float, y: float, yaw: float, dt: float) -> tuple[float, float]:
        self._elapsed_s += dt
        if self.phase == "HOLD_BEFORE" and self._elapsed_s >= 2.0:
            self.phase = "FORWARD_EQUAL_TARGETS"
            self._segment_start = (x, y)
        elif self.phase == "FORWARD_EQUAL_TARGETS" and self._segment_start is not None:
            if math.dist((x, y), self._segment_start) >= self._segment_distance_m:
                self.phase = "HOLD_MID"
                self._elapsed_s = 0.0
        elif self.phase == "HOLD_MID" and self._elapsed_s >= 2.0:
            self.phase = "REVERSE_EQUAL_TARGETS"
            self._segment_start = (x, y)
        elif self.phase == "REVERSE_EQUAL_TARGETS" and self._segment_start is not None:
            if math.dist((x, y), self._segment_start) >= self._segment_distance_m:
                self.phase = "COMPLETE"
                self._finished = True

        distance_m = (
            math.dist((x, y), self._segment_start)
            if self._segment_start is not None else 0.0
        )
        self._rows.append((self._elapsed_s, self.phase, x, y, yaw, distance_m))
        if self.phase == "FORWARD_EQUAL_TARGETS":
            return 1.40, 1.40
        if self.phase == "REVERSE_EQUAL_TARGETS":
            return -1.40, -1.40
        return 0.0, 0.0

    def should_sample_ground(self) -> bool:
        if self.phase not in {"FORWARD_EQUAL_TARGETS", "REVERSE_EQUAL_TARGETS"}:
            return False
        if self.phase in self._sampled_phases:
            return False
        self._sampled_phases.add(self.phase)
        return True

    def record_ground_sample(
        self, *, x: float, y: float, surface_z: float, dz_dx: float, dz_dy: float
    ) -> None:
        self._ground_samples.append((
            self.phase, x, y, surface_z, dz_dx, dz_dy,
            100.0 * math.hypot(dz_dx, dz_dy), math.atan2(-dz_dy, -dz_dx),
        ))

    def record_collision_report(self, rows: list[tuple[str, str, str, str]]) -> None:
        self._collision_report = rows

    def finish(self) -> Path:
        self._output_dir.mkdir(parents=True, exist_ok=True)
        output = self._output_dir / "straight_drive.csv"
        with output.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow((
                "time_s", "phase", "global_x_m", "global_y_m", "yaw_rad", "segment_distance_m"
            ))
            writer.writerows(self._rows)
        with (self._output_dir / "ground_slope.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(("phase", "x_m", "y_m", "surface_z_m", "dz_dx", "dz_dy", "grade_percent", "downhill_heading_rad"))
            writer.writerows(self._ground_samples)
        with (self._output_dir / "wheel_collision_report.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(("wheel_link", "status", "collision_path", "type"))
            writer.writerows(self._collision_report)
        return output


def _report_wheel_collision_shapes(stage: Usd.Stage) -> list[tuple[str, str, str, str]]:
    """Print composed wheel collision prims without modifying the asset.

    The source URDF declares cylinders, but the referenced USD may compose a
    different collision approximation.  Reporting the *composed* prims is
    therefore necessary before replacing any collider.
    """
    rows: list[tuple[str, str, str, str]] = []
    xform_cache = UsdGeom.XformCache()
    print("Warthog composed wheel collision report:", flush=True)
    for joint_name in runtime.DEFAULT_CONFIG.wheel_joint_names:
        wheel_link = joint_name.removesuffix("_joint") + "_link"
        link_path = f"{runtime.DEFAULT_CONFIG.robot_prim_path}/{wheel_link}"
        link = stage.GetPrimAtPath(link_path)
        if not link.IsValid():
            print(f"  {wheel_link}: missing", flush=True)
            rows.append((wheel_link, "missing_link", "", ""))
            continue
        # Packaged wheel colliders live below an instanceable ``collisions``
        # group.  De-instance that group only so the existing authored shape
        # is visible to the diagnostic; no collider is created or replaced.
        colliders = runtime._wheel_collision_prims(stage, wheel_link)
        if not colliders:
            print(f"  {wheel_link}: no collision prim", flush=True)
            rows.append((wheel_link, "no_collision_prim", "", ""))
            continue
        for collider in colliders:
            approximation = collider.GetAttribute("physxCollision:approximation").Get()
            xformable = UsdGeom.Xformable(collider)
            order = list(xformable.GetXformOpOrderAttr().Get() or ())
            details: list[str] = []
            if collider.IsA(UsdGeom.Cylinder):
                cylinder = UsdGeom.Cylinder(collider)
                axis_token = cylinder.GetAxisAttr().Get()
                local_axis = {
                    UsdGeom.Tokens.x: Gf.Vec3d(1.0, 0.0, 0.0),
                    UsdGeom.Tokens.y: Gf.Vec3d(0.0, 1.0, 0.0),
                    UsdGeom.Tokens.z: Gf.Vec3d(0.0, 0.0, 1.0),
                }.get(axis_token, Gf.Vec3d(0.0, 0.0, 0.0))
                world_axis = xform_cache.GetLocalToWorldTransform(
                    collider
                ).TransformDir(local_axis)
                if world_axis.GetLength() > 0.0:
                    world_axis.Normalize()
                parent = collider.GetParent()
                parent_order = list(
                    UsdGeom.Xformable(parent).GetXformOpOrderAttr().Get() or ()
                )
                details.extend((
                    f"cylinder-axis={cylinder.GetAxisAttr().Get()}",
                    f"radius={cylinder.GetRadiusAttr().Get()}",
                    f"height={cylinder.GetHeightAttr().Get()}",
                    f"world-axis=({world_axis[0]:.3f},{world_axis[1]:.3f},{world_axis[2]:.3f})",
                    f"parent={parent.GetPath()} parent-xformOps={[str(item) for item in parent_order]}",
                ))
            print(
                f"  {wheel_link}: {collider.GetPath()} type={collider.GetTypeName()} "
                f"approximation={approximation} xformOps={[str(item) for item in order]} "
                + " ".join(details),
                flush=True,
            )
            rows.append((
                wheel_link,
                "collision_prim",
                str(collider.GetPath()),
                str(collider.GetTypeName()),
            ))
    return rows


def _set_warthog_nonwheel_collisions_enabled(stage: Usd.Stage, enabled: bool) -> int:
    """Toggle only body/fender collision for the isolated pivot A/B test.

    This is never used in the normal simulator.  It preserves the four
    authored wheel cylinders and lets the diagnostic distinguish tyre contact
    slip from a chassis, rocker, fender or accessory ground snag.
    """
    wheel_collision_roots = tuple(
        f"{runtime.DEFAULT_CONFIG.robot_prim_path}/"
        f"{joint.removesuffix('_joint')}_link/collisions"
        for joint in runtime.DEFAULT_CONFIG.wheel_joint_names
    )
    changed = 0
    robot = stage.GetPrimAtPath(runtime.DEFAULT_CONFIG.robot_prim_path)
    for prim in Usd.PrimRange(robot):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        path = str(prim.GetPath())
        if any(path.startswith(root + "/") for root in wheel_collision_roots):
            continue
        UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(enabled)
        changed += 1
    return changed


class CrevasseRayProbe:
    """Visible, chassis-mounted down-looking PhysX raycast crevasse probe."""

    def __init__(self, stage: Usd.Stage) -> None:
        self._stage = stage
        self._config = runtime.DEFAULT_CONFIG
        self._base_path = (
            f"{self._config.robot_prim_path}/{self._config.chassis_relative_path}"
        )
        self._head_color = None
        self._status_color = None
        self._counter = 0
        self._period = max(1, 60 // self._config.publish_hz)
        self._detected_attribute = None
        self._range_attribute = None
        self._scan_active_attribute = None
        self._scan_yaw_attribute = None
        self._detected_graph_path = "/World/ROS2/crevasse_raycast_bool"
        self._range_graph_path = "/World/ROS2/crevasse_raycast_range"
        self._scan_active_graph_path = "/World/ROS2/crevasse_raycast_scan_active"
        self._scan_yaw_graph_path = "/World/ROS2/crevasse_raycast_scan_yaw"
        self._ray_start_x = 0.32 + self._config.crevasse_probe_arm_length_m
        self._normal_distances = [None] * len(self._config.crevasse_probe_lateral_offsets_m)
        self._previous_forward_distances: list[float] | None = None
        self._head_yaw = None
        self._scan_active = False
        self._scan_on_detection = False
        self._scan_requested = False
        self._scan_index = 0
        self._scan_updates_at_heading = 0
        self._scan_samples: list[tuple[float, bool]] = []
        self._last_scan_confirmed: bool | None = None
        self._last_scan_dangerous_headings: tuple[float, ...] = ()
        self._latest_detected = False
        self._latest_distances: tuple[float, ...] = ()
        self._latest_danger_mask: tuple[bool, ...] = ()
        self._rotation_scan_active = False
        self._forward_sample_id = 0
        self._latest_scan_yaw_degrees = 0.0
        self._scan_dwell_updates = max(
            1, round(self._config.crevasse_probe_scan_dwell_seconds * self._config.publish_hz)
        )
        self._create_visible_probe()
        if not runtime.CHRONO_MODE:
            self._create_ros_publishers()


    @staticmethod
    def _color(prim, color):
        attribute = UsdGeom.Gprim(prim).CreateDisplayColorAttr()
        attribute.Set([Gf.Vec3f(*color)])
        return attribute

    def _cylinder(self, path: str, radius: float, length: float, center, rotate_y: float, color):
        cylinder = UsdGeom.Cylinder.Define(self._stage, path)
        cylinder.CreateRadiusAttr().Set(radius)
        cylinder.CreateHeightAttr().Set(length)
        xform = UsdGeom.Xformable(cylinder)
        xform.AddTranslateOp().Set(Gf.Vec3d(*center))
        xform.AddRotateYOp().Set(rotate_y)
        self._color(cylinder.GetPrim(), color)
        return cylinder

    def _create_visible_probe(self) -> None:
        root_path = f"{self._base_path}/crevasse_probe"
        root = UsdGeom.Xform.Define(self._stage, root_path).GetPrim()
        root.CreateAttribute("sensor:type", Sdf.ValueTypeNames.Token).Set("crevasse_raycast_probe")
        # Visual-only centre-mounted boom: low enough to stay below the
        # forward RGB/depth frustums, while still clear in Perspective.  It
        # deliberately has no CollisionAPI or RigidBody, so it cannot affect driving.
        UsdGeom.Imageable(root).MakeVisible()
        root.CreateAttribute("sensor:visualOnly", Sdf.ValueTypeNames.Bool).Set(True)
        # The rendered mechanism is deliberately more compact than the actual
        # ray origin below.  This keeps the real crevasse look-ahead unchanged
        # while preventing the visual-only arm from dominating the RGB/depth view.
        visual_arm_length = 1.0
        visual_head_x = 0.32 + visual_arm_length
        # Under-chassis presentation mount.  It is low enough to be discreet
        # in the forward cameras, but high enough to remain visibly connected
        # to the chassis in Perspective.
        mount_z = -0.07
        visual_y = 0.0
        # Compact yellow/black visual boom; ray origin stays at self._ray_start_x.
        self._cylinder(
            f"{root_path}/safety_boom", 0.040, visual_arm_length,
            (0.32 + visual_arm_length / 2.0, visual_y, mount_z), 90.0, (0.95, 0.63, 0.05)
        )
        # Short vertical standoff makes the lowered boom read as a mounted
        # component instead of a separate floating object.
        self._cylinder(
            f"{root_path}/chassis_standoff", 0.055, 0.28,
            (0.32, visual_y, mount_z + 0.14), 0.0, (0.08, 0.08, 0.08)
        )
        mount = UsdGeom.Cube.Define(self._stage, f"{root_path}/mount")
        mount.CreateSizeAttr().Set(1.0)
        mount_xform = UsdGeom.Xformable(mount)
        mount_xform.AddTranslateOp().Set(Gf.Vec3d(0.32, visual_y, mount_z))
        mount_xform.AddScaleOp().Set(Gf.Vec3f(0.10, 0.20, 0.10))
        self._color(mount.GetPrim(), (0.08, 0.08, 0.08))
        # Only the compact sensor head pans.  The boom stays fixed to the
        # chassis, so the movement visibly reads as a real scanning head and
        # never changes the robot's collision or mass properties.
        pivot_path = f"{root_path}/sensor_head_pivot"
        pivot = UsdGeom.Xform.Define(self._stage, pivot_path)
        pivot_xform = UsdGeom.Xformable(pivot)
        pivot_xform.AddTranslateOp().Set(Gf.Vec3d(visual_head_x, visual_y, mount_z))
        self._head_yaw = pivot_xform.AddRotateZOp()
        self._head_yaw.Set(0.0)
        # Rectangular sensor pod: the small raised button alone changes state.
        head = UsdGeom.Cube.Define(self._stage, f"{pivot_path}/sensor_head")
        head.CreateSizeAttr().Set(1.0)
        head_xform = UsdGeom.Xformable(head)
        head_xform.AddScaleOp().Set(Gf.Vec3f(0.19, 0.24, 0.13))
        self._head_color = self._color(head.GetPrim(), (0.10, 0.12, 0.14))
        button = UsdGeom.Cylinder.Define(self._stage, f"{pivot_path}/detection_button")
        button.CreateRadiusAttr().Set(0.055)
        button.CreateHeightAttr().Set(0.045)
        button_xform = UsdGeom.Xformable(button)
        # Seat the indicator into the head's top face: the button height is
        # 0.045 m and the head half-height is 0.065 m.  A slight overlap
        # avoids a visible floating gap at normal Perspective distance.
        button_xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.085))
        self._status_color = self._color(button.GetPrim(), (0.05, 0.95, 0.40))

    def _create_ros_publishers(self) -> None:
        """Use Isaac's built-in bridge, not rclpy from Isaac's Python."""
        keys = runtime.og.Controller.Keys
        for graph_path, message_name, topic_name in (
            (self._detected_graph_path, "Bool", self._config.crevasse_detected_topic),
            (self._range_graph_path, "Float32", self._config.crevasse_range_topic),
            (self._scan_active_graph_path, "Bool", self._config.crevasse_scan_active_topic),
            (self._scan_yaw_graph_path, "Float32", self._config.crevasse_scan_yaw_topic),
        ):
            runtime.og.Controller.edit(
                {"graph_path": graph_path, "evaluator_name": "execution"},
                {
                    keys.CREATE_NODES: [
                        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                        ("Publisher", "isaacsim.ros2.bridge.ROS2Publisher"),
                        ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ],
                    keys.SET_VALUES: [
                        ("Publisher.inputs:messageName", message_name),
                        ("Publisher.inputs:messagePackage", "std_msgs"),
                        ("Publisher.inputs:messageSubfolder", "msg"),
                        ("Publisher.inputs:topicName", topic_name),
                        ("Publisher.inputs:queueSize", 10),
                    ],
                    keys.CONNECT: [
                        ("OnPlaybackTick.outputs:tick", "Publisher.inputs:execIn"),
                        ("Context.outputs:context", "Publisher.inputs:context"),
                    ],
                },
            )
        print(
            "Crevasse raycast probe active: 5 fixed downward rays, "
            f"jump threshold={self._config.crevasse_probe_jump_threshold_m:.1f} m"
        )

    def _publish_value(self, graph_path, value, attribute_name):
        attribute = getattr(self, attribute_name)
        if attribute is None:
            attribute = runtime.og.Controller.attribute(graph_path + "/Publisher.inputs:data")
            setattr(self, attribute_name, attribute)
        if attribute.is_valid():
            attribute.set(value)

    def _set_head_yaw(self, yaw_degrees: float) -> None:
        if self._head_yaw is not None:
            self._head_yaw.Set(yaw_degrees)

    @property
    def detected(self) -> bool:
        """Latest safety status, including the whole fan-scan interval."""
        return self._latest_detected

    @property
    def scanning(self) -> bool:
        return self._scan_active

    @property
    def scan_confirmed(self) -> bool | None:
        """Whether the most recently completed fan scan saw a repeat return."""
        return self._last_scan_confirmed

    @property
    def scan_dangerous_headings(self) -> tuple[float, ...]:
        """Relative headings with a repeated candidate in the last fan scan."""
        return self._last_scan_dangerous_headings

    @property
    def scan_yaw_degrees(self) -> float:
        return self._latest_scan_yaw_degrees

    @property
    def forward_sample_id(self) -> int:
        """Monotonically increasing ID for non-fan, forward ray bundles."""
        return self._forward_sample_id

    @property
    def latest_distances(self) -> tuple[float, ...]:
        """Newest raw five-ray bundle for stationary body-rotation surveys."""
        return self._latest_distances

    @property
    def latest_danger_mask(self) -> tuple[bool, ...]:
        """Per-ray immediate risk mask paired with :attr:`latest_distances`."""
        return self._latest_danger_mask

    def set_rotation_scan_active(self, active: bool) -> None:
        """Select the conservative no-return classifier while the body pivots.

        The learned forward-ground baseline is valid only in the direction in
        which it was learned.  Comparing it against a sideways stationary
        view on sloped terrain would manufacture false range jumps, so body
        surveys use only direct missing-return evidence and never learn a new
        normal-ground baseline.
        """
        self._rotation_scan_active = bool(active)

    def request_fan_scan(self) -> None:
        """Deprecated compatibility no-op: rotating fan scans are disabled."""

    def _sample_rays(self, yaw_degrees: float = 0.0):
        import carb

        base = self._stage.GetPrimAtPath(self._base_path)
        transform = UsdGeom.XformCache().GetLocalToWorldTransform(base)
        base_down_angle = math.radians(self._config.crevasse_probe_down_angle_degrees)
        yaw = math.radians(yaw_degrees)
        # Keep the downward angle gravity-stabilized.  Applying the complete
        # chassis transform to a local downward beam makes it point at the
        # sky while climbing a steep slope, turning an ordinary uphill grade
        # into a false max-range crevasse event.  Only the horizontal heading
        # (and fan yaw) follows the rover; pitch and roll are compensated.
        base_forward = transform.TransformDir(Gf.Vec3d(1.0, 0.0, 0.0))
        forward_length = math.hypot(float(base_forward[0]), float(base_forward[1]))
        # A fixed 35-degree gravity ray is correct while climbing, but on a
        # steep descent it can pass above a continuous terrain face and reach
        # max range.  Use the downward component of the chassis heading only
        # to add *more* downward tilt; uphill pitch can never lift this ray.
        downhill_pitch = math.atan2(
            max(0.0, -float(base_forward[2])), max(1e-6, forward_length)
        )
        max_down_angle = math.radians(self._config.crevasse_probe_max_down_angle_degrees)
        down_angle = min(
            max_down_angle,
            base_down_angle
            + self._config.crevasse_probe_downhill_compensation_gain * downhill_pitch,
        )
        if forward_length <= 1e-6:
            # An upright articulated chassis always has a horizontal heading,
            # but retain a deterministic fallback for malformed transforms.
            forward_xy = Gf.Vec3d(1.0, 0.0, 0.0)
        else:
            forward_xy = Gf.Vec3d(
                float(base_forward[0]) / forward_length,
                float(base_forward[1]) / forward_length,
                0.0,
            )
        left_xy = Gf.Vec3d(-forward_xy[1], forward_xy[0], 0.0)
        scan_heading = forward_xy * math.cos(yaw) + left_xy * math.sin(yaw)
        world_direction = (
            scan_heading * math.cos(down_angle)
            + Gf.Vec3d(0.0, 0.0, -math.sin(down_angle))
        )
        world_direction.Normalize()
        query = runtime.omni.physx.get_physx_scene_query_interface()
        distances = []
        for lateral in self._config.crevasse_probe_lateral_offsets_m:
            local_origin = Gf.Vec3d(
                self._ray_start_x - lateral * math.sin(yaw),
                lateral * math.cos(yaw),
                self._config.crevasse_probe_mount_height_m,
            )
            origin = transform.Transform(
                local_origin
            )
            result = query.raycast_closest(
                carb.Float3(float(origin[0]), float(origin[1]), float(origin[2])),
                carb.Float3(float(world_direction[0]), float(world_direction[1]), float(world_direction[2])),
                self._config.crevasse_probe_max_distance_m,
            )
            hit = bool(result.get("hit", False))
            distances.append(float(result.get("distance", self._config.crevasse_probe_max_distance_m)) if hit else self._config.crevasse_probe_max_distance_m)
        return distances

    def _is_dangerous(self, distances: list[float], *, fan_scan: bool = False) -> bool:
        """Classify a ray bundle without updating the forward-ground model.

        Fan headings must not be compared to the baseline learned while
        driving forward: on a hillside their normal ground ranges differ by
        direction.  A fan therefore vetoes a side only for an actual no-return;
        the fresh forward probe after turning remains the movement safety gate.
        """
        if fan_scan:
            return any(
                distance >= self._config.crevasse_probe_max_distance_m - 1e-3
                for distance in distances
            )
        return ray_bundle_is_dangerous(
            distances,
            self._normal_distances,
            max_distance_m=self._config.crevasse_probe_max_distance_m,
            jump_threshold_m=self._config.crevasse_probe_jump_threshold_m,
            outer_guard_indices=(0, len(distances) - 1),
            previous_distances=self._previous_forward_distances,
            outer_guard_step_threshold_m=self._config.crevasse_probe_outer_guard_step_threshold_m,
        )

    def _learn_normal_ground(self, distances: list[float]) -> None:
        for index, distance in enumerate(distances):
            if distance >= self._config.crevasse_probe_max_distance_m - 1e-3:
                continue
            normal_distance = self._normal_distances[index]
            self._normal_distances[index] = (
                distance if normal_distance is None else 0.90 * normal_distance + 0.10 * distance
            )

    def _begin_scan(self) -> None:
        self._scan_active = True
        self._scan_index = 0
        self._scan_updates_at_heading = 0
        self._scan_samples = []
        self._last_scan_confirmed = None
        self._last_scan_dangerous_headings = ()
        yaw = self._config.crevasse_probe_scan_angles_degrees[self._scan_index]
        self._set_head_yaw(yaw)
        print(
            "Crevasse candidate: starting head fan scan "
            f"({min(self._config.crevasse_probe_scan_angles_degrees):.0f} to "
            f"{max(self._config.crevasse_probe_scan_angles_degrees):.0f} deg)"
        )

    def _finish_scan_step(self) -> None:
        self._scan_updates_at_heading += 1
        if self._scan_updates_at_heading < self._scan_dwell_updates:
            return
        self._scan_updates_at_heading = 0
        self._scan_index += 1
        if self._scan_index < len(self._config.crevasse_probe_scan_angles_degrees):
            self._set_head_yaw(self._config.crevasse_probe_scan_angles_degrees[self._scan_index])
            return
        dangerous_headings = [yaw for yaw, dangerous in self._scan_samples if dangerous]
        self._last_scan_confirmed = bool(dangerous_headings)
        self._last_scan_dangerous_headings = tuple(sorted(set(dangerous_headings)))
        self._scan_active = False
        self._set_head_yaw(0.0)
        if dangerous_headings:
            print(
                "Crevasse fan scan complete: candidate returns at "
                + ", ".join(f"{yaw:+.0f} deg" for yaw in sorted(set(dangerous_headings)))
            )
        else:
            print("Crevasse fan scan complete: no repeat candidate; returning to forward watch")

    def _publish(
        self,
        detected: bool,
        distance: float,
        scan_active: bool,
        yaw_degrees: float,
        current_danger: bool | None = None,
    ) -> None:
        # During a rover-body sweep, red/green is the same instantaneous
        # hazard state used by the controller.  A green transition therefore
        # denotes the first candidate edge rather than a generic scan status.
        if scan_active:
            color = (1.0, 0.04, 0.02) if current_danger else (0.05, 0.95, 0.40)
        else:
            color = (1.0, 0.04, 0.02) if detected else (0.05, 0.95, 0.40)
        self._status_color.Set([Gf.Vec3f(*color)])
        self._latest_detected = detected
        self._latest_scan_yaw_degrees = yaw_degrees
        if not runtime.CHRONO_MODE:
            self._publish_value(self._detected_graph_path, detected, "_detected_attribute")
            self._publish_value(self._range_graph_path, distance, "_range_attribute")
            self._publish_value(
                self._scan_active_graph_path, scan_active, "_scan_active_attribute"
            )
            self._publish_value(self._scan_yaw_graph_path, yaw_degrees, "_scan_yaw_attribute")

    def update(self) -> None:
        self._counter += 1
        if self._counter % self._period:
            return
        distances = self._sample_rays()
        no_return_mask = tuple(
            distance >= self._config.crevasse_probe_max_distance_m - 1e-3
            for distance in distances
        )
        if self._rotation_scan_active:
            # Keep the same multi-ray edge/no-return decision through the
            # continuous body sweep.  Otherwise a range-jump event would turn
            # the indicator green merely because the controller entered scan
            # mode, before the rover had turned at all.
            detected = self._is_dangerous(distances)
            sudden = tuple(
                baseline is not None
                and distance - baseline >= self._config.crevasse_probe_jump_threshold_m
                for distance, baseline in zip(distances, self._normal_distances)
            )
            danger_mask = tuple(no_return or jump for no_return, jump in zip(no_return_mask, sudden))
        else:
            detected = self._is_dangerous(distances)
            sudden = tuple(
                baseline is not None
                and distance - baseline >= self._config.crevasse_probe_jump_threshold_m
                for distance, baseline in zip(distances, self._normal_distances)
            )
            danger_mask = tuple(no_return or jump for no_return, jump in zip(no_return_mask, sudden))
            self._previous_forward_distances = distances
        self._forward_sample_id += 1
        self._latest_distances = tuple(distances)
        self._latest_danger_mask = danger_mask
        if not self._rotation_scan_active and not detected:
            self._learn_normal_ground(distances)
        # The scan topic now means rover-body continuous sweep, not a rotating
        # sensor head.  The button stays red while dangerous and turns green
        # at the first clear heading, which is exactly the controller's edge
        # event for that side.
        self._publish(
            detected,
            distances[1],
            self._rotation_scan_active,
            0.0,
            current_danger=detected,
        )


class RgbdObstacleProbe:
    """Read the existing forward depth camera without adding a new sensor."""

    def __init__(self) -> None:
        config = runtime.DEFAULT_CONFIG
        self._period = max(1, runtime.SIMULATION_HZ // config.publish_hz)
        self._counter = 0
        self._gate = RgbdObstacleGate(
            RgbdObstacleGateConfig(
                near_clip_m=config.depth_near_clip_m,
                stop_distance_m=config.rgbd_obstacle_stop_distance_m,
                roi_column_fraction=config.rgbd_obstacle_roi_column_fraction,
                roi_row_start_fraction=config.rgbd_obstacle_roi_row_start_fraction,
                roi_row_end_fraction=config.rgbd_obstacle_roi_row_end_fraction,
                min_pixel_fraction=config.rgbd_obstacle_min_pixel_fraction,
                confirm_frames=config.rgbd_obstacle_confirm_frames,
            )
        )
        self._unavailable_announced = False

    @property
    def detected(self) -> bool:
        return self._gate.detected

    @property
    def nearest_distance_m(self) -> float | None:
        return self._gate.nearest_distance_m

    def update(self) -> None:
        self._counter += 1
        if self._counter % self._period:
            return
        frame = runtime.get_autonomy_depth_frame()
        intrinsics = runtime.get_autonomy_depth_intrinsics()
        if frame is None or intrinsics is None:
            if not self._unavailable_announced and runtime.CHRONO_MODE:
                print("RGB-D obstacle avoidance inactive in Chrono mode (no render camera)")
                self._unavailable_announced = True
            return
        self._gate.update(frame, intrinsics)



class CollisionTileWindow:
    """Independent robot-centred visual-circle and 2 x 2 collision policies.

    Visual tiles intersecting the inner radius are requested one at a time.
    Resident tiles leave only after they are outside the larger hysteresis
    radius.  Terrain collision references are composed only for the current
    2 x 2 physical window, at its 150 m prefetch boundary, then discarded
    again after the window moves.  A visible tile therefore has no PhysX
    terrain mesh unless it is one of those four physical tiles.
    """

    def __init__(
        self,
        stage: Usd.Stage,
        tiles: dict[tuple[int, int], TerrainTile],
        initial_tiles: dict[tuple[int, int], Usd.Prim],
        initial_collision_origin: tuple[int, int],
        coordinate_frame: GlobalLocalFrame,
    ) -> None:
        self._stage = stage
        self._tiles = tiles
        self._frame = coordinate_frame
        # Visual residency and physical residency are intentionally separate.
        # A visual tile must never pull its collision USD into PhysX merely
        # because it is inside the camera circle.
        self._active_tiles = dict(initial_tiles)
        self._collision_tiles: set[tuple[int, int]] = set()
        self._origin = initial_collision_origin
        self._width = runtime.DEFAULT_CONFIG.tile_stream_collision_window_width
        self._tile_size = runtime.DEFAULT_CONFIG.tile_stream_tile_size_m
        self._prefetch = runtime.DEFAULT_CONFIG.tile_stream_collision_prefetch_m
        self._load_radius_m = (
            runtime.DEFAULT_CONFIG.tile_stream_visual_load_radius_tiles * self._tile_size
        )
        self._unload_radius_m = (
            runtime.DEFAULT_CONFIG.tile_stream_visual_unload_radius_tiles * self._tile_size
        )
        self._operations_per_update = runtime.DEFAULT_CONFIG.tile_stream_visual_operations_per_update
        self._minimum_x = min(x for x, _ in tiles)
        self._minimum_y = min(y for _, y in tiles)
        self._maximum_x = max(x for x, _ in tiles)
        self._maximum_y = max(y for _, y in tiles)
        self._map_width_x = self._maximum_x - self._minimum_x + 1
        self._map_width_y = self._maximum_y - self._minimum_y + 1
        self._ensure_collision_tiles(self._tile_keys(initial_collision_origin, self._width))
        self._set_enabled_tiles(initial_collision_origin)

    def _tile_keys(self, origin: tuple[int, int], width: int) -> set[tuple[int, int]]:
        return window_keys(origin, width)

    def _set_enabled_tiles(self, origin: tuple[int, int]) -> None:
        enabled = self._tile_keys(origin, self._width)
        if not enabled.issubset(self._collision_tiles):
            raise RuntimeError("Refusing to enable a collision tile that is not prepared")
        for index in self._collision_tiles:
            tile_prim = self._active_tiles[index]
            is_enabled = index in enabled
            roles = ("Collision",)
            if not _ORIGIN_SHIFT_AUDIT_DISABLE_CONTAINER_COLLISION:
                roles += ("Containers",)
            for role in roles:
                root = tile_prim.GetChild(role)
                if not root.IsValid():
                    continue
                for prim in Usd.PrimRange(root):
                    if prim.IsA(UsdGeom.Mesh):
                        UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Set(is_enabled)

    def _compose_visual_tiles(self, keys: set[tuple[int, int]]) -> int:
        """Compose visible roles only; terrain collision is deliberately absent."""
        missing = keys.difference(self._tiles)
        if missing:
            raise RuntimeError(f"Tile stream is missing required tile(s): {sorted(missing)}")
        new_keys = keys.difference(self._active_tiles)
        for index in sorted(new_keys):
            tile = self._tiles[index]
            offset_x, offset_y = self._frame.tile_local_origin(tile.x, tile.y)
            self._active_tiles[index] = _compose_visual_tile(
                self._stage, tile, offset_x, offset_y
            )
        if new_keys:
            _wait_for_usd_loading()
        for index in new_keys:
            _configure_visual_tile_roles(self._stage, self._active_tiles[index])
        return len(new_keys)

    def _ensure_collision_tiles(self, keys: set[tuple[int, int]]) -> int:
        """Prepare collision USDs before they are eligible for contact.

        This is called at the 150 m prefetch boundary, not at the physical
        tile edge.  Thus a crossing only changes CollisionEnabled attributes;
        it never first composes or cooks the terrain collision at that edge.
        """
        missing_visual = keys.difference(self._active_tiles)
        if missing_visual:
            self._compose_visual_tiles(missing_visual)
        new_keys = keys.difference(self._collision_tiles)
        for index in sorted(new_keys):
            _compose_collision_role(
                self._active_tiles[index], self._tiles[index].collision_path
            )
        if new_keys:
            _wait_for_usd_loading()
        for index in new_keys:
            _configure_collision_tile_roles(self._stage, self._active_tiles[index])
        self._collision_tiles.update(new_keys)
        if new_keys:
            print(
                "Tile collision prepare: "
                + ", ".join(f"x{x:04d}_y{y:04d}" for x, y in sorted(new_keys))
            )
        return len(new_keys)

    def _release_collision_tiles(self, keep: set[tuple[int, int]]) -> None:
        """Remove no-longer-needed terrain collision references from PhysX."""
        for index in sorted(self._collision_tiles.difference(keep)):
            tile_prim = self._active_tiles.get(index)
            if tile_prim is None:
                continue
            collision = tile_prim.GetChild("Collision")
            if collision.IsValid():
                self._stage.RemovePrim(collision.GetPath())
            # Containers remain visually resident.  Their disabled collision
            # shapes are tiny compared with a terrain triangle mesh and are
            # discarded with the visual tile.
        self._collision_tiles.intersection_update(keep)

    def _visual_keys(self, world_x: float, world_y: float, radius_m: float) -> set[tuple[int, int]]:
        return circle_centered_tile_keys(
            self._tiles,
            world_x=world_x,
            world_y=world_y,
            radius_m=radius_m,
            tile_size_m=self._tile_size,
            stream_start_x=self._minimum_x,
            stream_start_y=self._minimum_y,
        )

    def _set_collision_origin(self, origin: tuple[int, int]) -> None:
        if origin == self._origin:
            return
        enabled = self._tile_keys(origin, self._width)
        self._ensure_collision_tiles(enabled)
        previous = self._origin
        self._set_enabled_tiles(origin)
        self._origin = origin
        self._release_collision_tiles(enabled)
        print(
            "Tile collision window moved: "
            f"x{previous[0]:04d}_y{previous[1]:04d} -> "
            f"x{origin[0]:04d}_y{origin[1]:04d}"
        )

    def _collision_origin_for_position(self, world_x: float, world_y: float) -> tuple[int, int]:
        """Return the 2 x 2 origin, prefetching before its active edge.

        This intentionally uses the robot position rather than visual-circle
        membership. Near map limits collision must still cover the robot's
        actual edge tile.
        """
        return collision_window_origin_for_position(
            world_x=world_x,
            world_y=world_y,
            current_origin_x=self._origin[0],
            current_origin_y=self._origin[1],
            stream_start_x=self._minimum_x,
            stream_start_y=self._minimum_y,
            stream_width=self._map_width_x,
            stream_height=self._map_width_y,
            collision_width=self._width,
            tile_size_m=self._tile_size,
            prefetch_m=self._prefetch,
        )

    def _remove_tile(self, index: tuple[int, int]) -> None:
        self._stage.RemovePrim(self._active_tiles[index].GetPath())
        del self._active_tiles[index]
        self._collision_tiles.discard(index)

    def _update_visual_circle(self, world_x: float, world_y: float) -> bool:
        desired = self._visual_keys(world_x, world_y, self._load_radius_m)
        keep = self._visual_keys(world_x, world_y, self._unload_radius_m)
        loaded = 0
        for index in sorted(desired.difference(self._active_tiles))[:self._operations_per_update]:
            self._compose_visual_tiles({index})
            loaded += 1
            print(
                "Tile visual circle load: "
                f"x{index[0]:04d}_y{index[1]:04d}; resident={len(self._active_tiles)}"
            )
        if loaded:
            return True

        collision_keys = self._tile_keys(self._origin, self._width)
        removable = set(self._active_tiles).difference(keep).difference(collision_keys)
        if not removable:
            return False
        # Removing the farthest tile first keeps a continuous visual disk even
        # while a long run has several stale tiles awaiting one-at-a-time work.
        def distance_squared(index: tuple[int, int]) -> float:
            x0, y0 = self._frame.tile_global_origin(index[0], index[1])
            x1, y1 = x0 + self._tile_size, y0 + self._tile_size
            dx = max(x0 - world_x, 0.0, world_x - x1)
            dy = max(y0 - world_y, 0.0, world_y - y1)
            return dx * dx + dy * dy

        for index in sorted(removable, key=distance_squared, reverse=True)[:self._operations_per_update]:
            self._remove_tile(index)
            print(
                "Tile visual circle unload: "
                f"x{index[0]:04d}_y{index[1]:04d}; resident={len(self._active_tiles)}"
            )
        return True

    def update(self, world_position) -> bool:
        """Apply independent circle-visual and robot-local collision policies."""
        world_x, world_y = self._frame.local_to_global(
            float(world_position[0]), float(world_position[1])
        )
        visual_changed = self._update_visual_circle(world_x, world_y)
        collision_origin = self._collision_origin_for_position(world_x, world_y)
        collision_keys = self._tile_keys(collision_origin, self._width)
        missing_collision = collision_keys.difference(self._active_tiles)
        if missing_collision:
            # This should not occur at normal driving speed: the 2.2-tile
            # visual circle covers every 2x2 candidate with margin. It makes
            # teleports and unexpectedly slow USD loads safe as well.
            print(f"Collision safety load: {sorted(missing_collision)}")
            self._compose_visual_tiles(missing_collision)
            visual_changed = True
        collision_changed = collision_origin != self._origin
        self._set_collision_origin(collision_origin)
        return visual_changed or collision_changed

    def rebase_static_tiles(self, delta_x: float, delta_y: float) -> None:
        """Synchronize every resident static tile with a paused PhysX shift.

        This method intentionally runs before ``GlobalLocalFrame.commit_rebase``:
        a tile's old local transform must become ``old_local - delta`` in the
        same coordinate transaction as ``PxScene::shiftOrigin(+delta)``.
        """
        for index, tile_prim in self._active_tiles.items():
            xformable = UsdGeom.Xformable(tile_prim)
            op = next(
                (candidate for candidate in xformable.GetOrderedXformOps()
                 if candidate.GetOpName() == "xformOp:translate:gridOffset"),
                None,
            )
            if op is None:
                raise RuntimeError(f"Tile gridOffset is missing: {tile_prim.GetPath()}")
            value = op.Get()
            op.Set(Gf.Vec3d(float(value[0]) - delta_x, float(value[1]) - delta_y, float(value[2])))


def _wait_for_usd_loading() -> None:
    while runtime.omni.usd.get_context().get_stage_loading_status()[2] > 0:
        if not runtime.simulation_app.is_running():
            raise RuntimeError("Isaac Sim closed while tile assets were loading")
        runtime.simulation_app.update()


def _apply_triangle_collision(root: Usd.Prim) -> None:
    meshes = [prim for prim in Usd.PrimRange(root) if prim.IsA(UsdGeom.Mesh)]
    if not meshes:
        raise RuntimeError(f"Tile collision reference has no meshes: {root.GetPath()}")
    for mesh in meshes:
        UsdPhysics.CollisionAPI.Apply(mesh)
        collision = UsdPhysics.MeshCollisionAPI.Apply(mesh)
        collision.CreateApproximationAttr().Set(UsdPhysics.Tokens.none)
        UsdPhysics.CollisionAPI(mesh).CreateCollisionEnabledAttr().Set(False)


def _disable_embedded_lights(root: Usd.Prim) -> None:
    for prim in Usd.PrimRange(root):
        if prim.GetName().lower() == "env_light":
            prim.SetActive(False)


def _ensure_tile_snow_pbr(stage: Usd.Stage) -> UsdShade.Material:
    """Create one world-projected snow PBR material shared by all tiles."""
    material = UsdShade.Material.Define(stage, _TILE_SNOW_PBR_PATH)
    shader = UsdShade.Shader.Define(stage, f"{_TILE_SNOW_PBR_PATH}/Shader")
    shader.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    shader.SetSourceAsset(Sdf.AssetPath("OmniPBR.mdl"), "mdl")
    shader.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
    shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    material.CreateSurfaceOutput("mdl").ConnectToSource(
        shader.ConnectableAPI(), "out"
    )

    texture_root = Path(__file__).resolve().parents[1] / "assets" / "textures"
    texture_paths = {
        role: texture_root / filename
        for role, filename in _TILE_SNOW_PBR_TEXTURES.items()
    }
    missing = [str(path) for path in texture_paths.values() if not path.is_file()]
    if missing:
        raise FileNotFoundError(f"Tile snow PBR texture(s) missing: {missing}")

    def texture_input(name: str, texture_path: Path) -> None:
        shader.CreateInput(name, Sdf.ValueTypeNames.Asset).Set(
            Sdf.AssetPath(str(texture_path))
        )

    texture_input("diffuse_texture", texture_paths["base_color"])
    texture_input("normalmap_texture", texture_paths["normal"])
    # A snow roughness image repeats in exactly the same projected square as
    # the albedo.  Specular highlights make that pattern particularly obvious
    # at terrain scale, so use a physically matte, uniform snow roughness.
    shader.CreateInput(
        "reflection_roughness_texture_influence", Sdf.ValueTypeNames.Float
    ).Set(0.0)
    shader.CreateInput(
        "reflection_roughness_constant", Sdf.ValueTypeNames.Float
    ).Set(0.82)
    shader.CreateInput("specular_level", Sdf.ValueTypeNames.Float).Set(0.28)
    shader.CreateInput("bump_factor", Sdf.ValueTypeNames.Float).Set(0.22)
    shader.CreateInput("geometry_normal_roughness_strength", Sdf.ValueTypeNames.Float).Set(0.0)
    # OmniPBR blends this detail normal with the primary normal.  Its different
    # scale, rotation and phase make the surface detail non-periodic-looking
    # over hundreds of metres while preserving world-continuity across tiles.
    texture_input("detail_normalmap_texture", texture_paths["normal"])
    shader.CreateInput("detail_bump_factor", Sdf.ValueTypeNames.Float).Set(0.10)
    shader.CreateInput("project_uvw", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("world_or_object", Sdf.ValueTypeNames.Bool).Set(True)
    repeat_per_metre = 1.0 / _TILE_SNOW_PBR_BASE_REPEAT_M
    shader.CreateInput("texture_scale", Sdf.ValueTypeNames.Float2).Set(
        Gf.Vec2f(repeat_per_metre, repeat_per_metre)
    )
    detail_repeat_per_metre = 1.0 / _TILE_SNOW_PBR_DETAIL_REPEAT_M
    shader.CreateInput("detail_texture_scale", Sdf.ValueTypeNames.Float2).Set(
        Gf.Vec2f(detail_repeat_per_metre, detail_repeat_per_metre)
    )
    shader.CreateInput("detail_texture_rotate", Sdf.ValueTypeNames.Float).Set(29.0)
    shader.CreateInput("detail_texture_translate", Sdf.ValueTypeNames.Float2).Set(
        Gf.Vec2f(0.317, 0.719)
    )
    return material


def _terrain_height_at_xy(stage: Usd.Stage, root: Usd.Prim, x: float, y: float) -> float:
    """Find the highest non-vertical collision triangle containing ``(x, y)``."""
    xform_cache = UsdGeom.XformCache()
    highest: float | None = None
    for prim in Usd.PrimRange(root):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        points = mesh.GetPointsAttr().Get() or []
        counts = mesh.GetFaceVertexCountsAttr().Get() or []
        indices = mesh.GetFaceVertexIndicesAttr().Get() or []
        if not points or not counts or not indices:
            continue
        transform = xform_cache.GetLocalToWorldTransform(prim)
        world_points = [transform.Transform(point) for point in points]
        cursor = 0
        for count in counts:
            face = indices[cursor : cursor + count]
            cursor += count
            if count < 3:
                continue
            for index in range(1, count - 1):
                a, b, c = (world_points[face[0]], world_points[face[index]], world_points[face[index + 1]])
                denominator = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
                if abs(denominator) < 1e-9:
                    continue
                first = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / denominator
                second = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / denominator
                third = 1.0 - first - second
                if min(first, second, third) < -1e-6:
                    continue
                height = first * a[2] + second * b[2] + third * c[2]
                highest = height if highest is None else max(highest, height)
    if highest is None:
        raise RuntimeError(f"No collision surface found below start XY=({x}, {y})")
    return float(highest)


def _compose_visual_tile(
    stage: Usd.Stage, tile: TerrainTile, offset_x: float, offset_y: float
) -> Usd.Prim:
    """Compose only the roles required to render a terrain tile.

    The collision role is authored later, under the same translated tile root,
    only while this tile belongs to the robot-local collision window.
    """
    tile_path = f"{runtime.DEFAULT_CONFIG.terrain_tiles_prim_path}/{tile.name}"
    tile_prim = UsdGeom.Xform.Define(stage, tile_path).GetPrim()
    tile_prim.CreateAttribute("terrain:tileIndex", Sdf.ValueTypeNames.Int2).Set(
        Gf.Vec2i(tile.x, tile.y)
    )
    UsdGeom.Xformable(tile_prim).AddTranslateOp(
        precision=UsdGeom.XformOp.PrecisionDouble, opSuffix="gridOffset"
    ).Set(Gf.Vec3d(offset_x, offset_y, 0.0))
    roles: tuple[tuple[str, Path], ...] = (("Visual", tile.visual_path),)
    if tile.containers_path is not None:
        roles += (("Containers", tile.containers_path),)
    for role, asset_path in roles:
        role_prim = UsdGeom.Xform.Define(stage, f"{tile_path}/{role}").GetPrim()
        role_prim.GetReferences().AddReference(str(asset_path))
        role_prim.CreateAttribute("terrain:role", Sdf.ValueTypeNames.Token).Set(role)
    tile_prim.SetChildrenReorder(["Visual", "Collision", "Containers"])
    return tile_prim


def _compose_collision_role(tile_prim: Usd.Prim, collision_path: Path) -> Usd.Prim:
    """Attach a collision asset under an already resident visual tile."""
    collision = UsdGeom.Xform.Define(
        tile_prim.GetStage(), f"{tile_prim.GetPath()}/Collision"
    ).GetPrim()
    collision.GetReferences().AddReference(str(collision_path))
    collision.CreateAttribute("terrain:role", Sdf.ValueTypeNames.Token).Set("Collision")
    return collision


def _configure_visual_tile_roles(stage: Usd.Stage, tile_prim: Usd.Prim) -> None:
    visual = tile_prim.GetChild("Visual")
    if not visual.IsValid():
        raise RuntimeError(f"Tile did not compose Visual: {tile_prim.GetPath()}")
    _disable_embedded_lights(visual)
    material = UsdShade.Material(stage.GetPrimAtPath(_TILE_SNOW_PBR_PATH))
    if not material.GetPrim().IsValid():
        raise RuntimeError("Tile snow PBR material was not created")
    UsdShade.MaterialBindingAPI.Apply(visual).Bind(
        material, bindingStrength=UsdShade.Tokens.strongerThanDescendants
    )
    containers = tile_prim.GetChild("Containers")
    if containers.IsValid():
        _disable_embedded_lights(containers)
        UsdGeom.Imageable(containers).MakeVisible()


def _configure_collision_tile_roles(stage: Usd.Stage, tile_prim: Usd.Prim) -> None:
    """Configure physical roles only after their USD references have loaded."""
    collision = tile_prim.GetChild("Collision")
    if not collision.IsValid():
        raise RuntimeError(f"Tile did not compose Collision: {tile_prim.GetPath()}")
    UsdGeom.Imageable(collision).MakeInvisible()
    _apply_triangle_collision(collision)
    runtime._bind_terrain_traction_material(stage, collision)
    containers = tile_prim.GetChild("Containers")
    if containers.IsValid() and not _ORIGIN_SHIFT_AUDIT_DISABLE_CONTAINER_COLLISION:
        _apply_triangle_collision(containers)


def _load_streamed_terrain(stage: Usd.Stage, base_terrain_path: Path):
    """Keep the established world/materials, replacing only terrain with tiles."""
    global _COLLISION_TILE_WINDOW, _GLOBAL_LOCAL_FRAME, _ORIGIN_REBASER
    _BASE_LOAD_TERRAIN(stage, base_terrain_path)
    legacy_terrain = stage.GetPrimAtPath(runtime.DEFAULT_CONFIG.terrain_prim_path)
    if not legacy_terrain.IsValid():
        raise RuntimeError("Base terrain did not compose")
    legacy_terrain.SetActive(False)
    _ensure_tile_snow_pbr(stage)

    project_root = Path(__file__).resolve().parents[1]
    tile_root = project_root / runtime.DEFAULT_CONFIG.tile_stream_relative_path
    tiles = scan_tiles(tile_root)
    minimum_x = min(x for x, _ in tiles)
    minimum_y = min(y for _, y in tiles)
    maximum_x = max(x for x, _ in tiles)
    maximum_y = max(y for _, y in tiles)
    stream_width = maximum_x - minimum_x + 1
    stream_height = maximum_y - minimum_y + 1
    spawn_tile = tile_index_for_position(
        world_x=runtime.DEFAULT_CONFIG.tile_stream_spawn_x,
        world_y=runtime.DEFAULT_CONFIG.tile_stream_spawn_y,
        stream_start_x=minimum_x,
        stream_start_y=minimum_y,
        tile_size_m=runtime.DEFAULT_CONFIG.tile_stream_tile_size_m,
    )
    if spawn_tile not in tiles:
        raise RuntimeError(
            "Configured global spawn lies outside the valid tile map: "
            f"global=({runtime.DEFAULT_CONFIG.tile_stream_spawn_x}, "
            f"{runtime.DEFAULT_CONFIG.tile_stream_spawn_y}), "
            f"tile=x{spawn_tile[0]:04d}_y{spawn_tile[1]:04d}"
        )
    spawn_global_x = float(runtime.DEFAULT_CONFIG.tile_stream_spawn_x)
    spawn_global_y = float(runtime.DEFAULT_CONFIG.tile_stream_spawn_y)
    spawn_tile_global_x = (
        (spawn_tile[0] - minimum_x) * runtime.DEFAULT_CONFIG.tile_stream_tile_size_m
    )
    spawn_tile_global_y = (
        (spawn_tile[1] - minimum_y) * runtime.DEFAULT_CONFIG.tile_stream_tile_size_m
    )
    # Start every run in the containing tile's local frame.  The map position
    # itself is retained separately as float64, so starting at x0048_y0031 is
    # no less precise than starting at x0001_y0001.
    _GLOBAL_LOCAL_FRAME = GlobalLocalFrame(
        minimum_tile_x=minimum_x,
        minimum_tile_y=minimum_y,
        tile_size_m=runtime.DEFAULT_CONFIG.tile_stream_tile_size_m,
        global_origin_x=spawn_tile_global_x,
        global_origin_y=spawn_tile_global_y,
        rebase_trigger_m=float(os.environ.get("FLOATING_ORIGIN_REBASE_TRIGGER_M", "2000.0")),
        rebase_grid_m=float(os.environ.get("FLOATING_ORIGIN_REBASE_GRID_M", "2000.0")),
    )
    _ORIGIN_REBASER = _PausedNativeOriginRebaser()
    collision_width = runtime.DEFAULT_CONFIG.tile_stream_collision_window_width
    initial_collision_origin = collision_window_origin(
        robot_tile_x=spawn_tile[0],
        robot_tile_y=spawn_tile[1],
        stream_start_x=minimum_x,
        stream_start_y=minimum_y,
        stream_width=stream_width,
        stream_height=stream_height,
        collision_width=collision_width,
    )
    initial_visual_keys = circle_centered_tile_keys(
        tiles,
        world_x=runtime.DEFAULT_CONFIG.tile_stream_spawn_x,
        world_y=runtime.DEFAULT_CONFIG.tile_stream_spawn_y,
        radius_m=(
            runtime.DEFAULT_CONFIG.tile_stream_visual_load_radius_tiles
            * runtime.DEFAULT_CONFIG.tile_stream_tile_size_m
        ),
        tile_size_m=runtime.DEFAULT_CONFIG.tile_stream_tile_size_m,
        stream_start_x=minimum_x,
        stream_start_y=minimum_y,
    )
    initial_collision_keys = window_keys(initial_collision_origin, collision_width)
    if not initial_collision_keys.issubset(initial_visual_keys):
        raise RuntimeError(
            "Visual load radius does not cover the initial 2x2 collision window"
        )

    stage.DefinePrim(runtime.DEFAULT_CONFIG.terrain_tiles_prim_path, "Scope")
    composed: dict[tuple[int, int], Usd.Prim] = {}
    for index in sorted(initial_visual_keys):
        tile = tiles[index]
        offset_x, offset_y = _GLOBAL_LOCAL_FRAME.tile_local_origin(tile.x, tile.y)
        composed[(tile.x, tile.y)] = _compose_visual_tile(stage, tile, offset_x, offset_y)
    _wait_for_usd_loading()
    for tile_prim in composed.values():
        _configure_visual_tile_roles(stage, tile_prim)
    _COLLISION_TILE_WINDOW = CollisionTileWindow(
        stage, tiles, composed, initial_collision_origin, _GLOBAL_LOCAL_FRAME
    )
    if _FLAT_COLLISION_AUDIT:
        # Diagnostic-only: retain all visual terrain but replace its active
        # triangle contacts with one flat static support plane at spawn level.
        for tile_prim in composed.values():
            root = tile_prim.GetChild("Collision")
            if root.IsValid():
                for prim in Usd.PrimRange(root):
                    if prim.IsA(UsdGeom.Mesh):
                        UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Set(False)
        plane = UsdGeom.Cube.Define(stage, "/World/environment/flat_collision_audit")
        plane.AddTranslateOp().Set(Gf.Vec3d(16000.0, 4500.0, 691.35))
        plane.AddScaleOp().Set(Gf.Vec3f(3000.0, 3000.0, 0.10))
        UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
        runtime._bind_terrain_traction_material(stage, plane.GetPrim())
        # Prevent CollisionTileWindow.update() from re-enabling triangle meshes
        # after this one-time audit substitution.
        _COLLISION_TILE_WINDOW = None
        _ORIGIN_REBASER = None
        print("Collision audit: terrain triangle collision disabled; flat support enabled", flush=True)
    print(
        f"Dynamic tile collision window: {collision_width}x{collision_width} "
        f"starting at x{initial_collision_origin[0]:04d}_y{initial_collision_origin[1]:04d}; "
        "visual circle="
        f"{runtime.DEFAULT_CONFIG.tile_stream_visual_load_radius_tiles:.1f} tile "
        f"load / {runtime.DEFAULT_CONFIG.tile_stream_visual_unload_radius_tiles:.1f} tile unload; "
        f"resident={len(composed)}"
    )

    runtime.DEFAULT_CONFIG = replace(
        runtime.DEFAULT_CONFIG,
        spawn_x=_GLOBAL_LOCAL_FRAME.global_to_local(spawn_global_x, spawn_global_y)[0],
        spawn_y=_GLOBAL_LOCAL_FRAME.global_to_local(spawn_global_x, spawn_global_y)[1],
    )
    spawn_tile_index = spawn_tile
    start_tile = tiles.get(spawn_tile_index)
    if start_tile is None:
        raise RuntimeError(f"No tile contains spawn XY: {spawn_tile_index}")
    start_collision = stage.GetPrimAtPath(
        f"{runtime.DEFAULT_CONFIG.terrain_tiles_prim_path}/{start_tile.name}/Collision"
    )
    height = _terrain_height_at_xy(
        stage, start_collision, runtime.DEFAULT_CONFIG.spawn_x, runtime.DEFAULT_CONFIG.spawn_y
    )
    # The original Warthog's stable default-ground spawn is base_link 0.75 m
    # above the support plane.  Tile terrain historically used +0.50 m; keep
    # that normal path, but use the validated original-asset clearance for the
    # flat-collision audit so it cannot start interpenetrating its plane.
    spawn_clearance = 0.75 if _FLAT_COLLISION_AUDIT else 0.5
    runtime.DEFAULT_CONFIG = replace(runtime.DEFAULT_CONFIG, spawn_z=height + spawn_clearance)
    print(
        "Floating-origin initial frame: "
        f"start_tile=x{spawn_tile[0]:04d}_y{spawn_tile[1]:04d}; "
        f"global_origin=({spawn_tile_global_x:.3f}, {spawn_tile_global_y:.3f}) m; "
        f"robot_local=({runtime.DEFAULT_CONFIG.spawn_x:.3f}, {runtime.DEFAULT_CONFIG.spawn_y:.3f}) m; "
        f"robot_global=({spawn_global_x:.3f}, {spawn_global_y:.3f}) m",
        flush=True,
    )
    if _CREVASSE_AVOIDANCE_TEST_ENABLED:
        route_name = "configured goal-directed autonomous route" if _SLOPE_ROUTE_FILE else (
            "configured autonomous raycast route" if _ROUTE_FILE else (
            "10 km autonomous raycast route" if _CREVASSE_LONG_RUN_ENABLED else "short crevasse avoidance test route"
            )
        )
        print(
            f"{route_name}: "
            f"start=({_CREVASSE_TEST_ROUTE.start_x:.0f}, {_CREVASSE_TEST_ROUTE.start_y:.0f}), "
            f"goal=({_CREVASSE_TEST_ROUTE.goal_x:.0f}, {_CREVASSE_TEST_ROUTE.goal_y:.0f})"
        )
        if _ROUTE_FILE:
            print(
                f"Autonomous start/goal file: {_ROUTE_FILE}; "
                f"legacy waypoints ignored={len(_CREVASSE_TEST_ROUTE.waypoints)}"
            )
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy])
    return cache.ComputeWorldBound(stage.GetPrimAtPath(runtime.DEFAULT_CONFIG.terrain_tiles_prim_path)).ComputeAlignedRange()


runtime._load_terrain = _load_streamed_terrain


def _after_scene_created_with_crevasse_probe(stage):
    """Create the ray probe even when Chrono mode skips render cameras."""
    global _CREVASSE_RAY_PROBE, _RGBD_OBSTACLE_PROBE, _CREVASSE_AVOIDANCE_CONTROLLER, _CREVASSE_RUN_LOGGER, _CREVASSE_FALL_DETECTOR, _SCENARIO_WATCHDOG, _WHEEL_PIVOT_DIAGNOSTIC, _WHEEL_STRAIGHT_DIAGNOSTIC, _ORIGIN_SHIFT_FRAME_AUDIT
    if _WHEEL_PIVOT_DIAGNOSTIC_ENABLED and _WHEEL_PIVOT_WHEELS_ONLY:
        disabled = _set_warthog_nonwheel_collisions_enabled(stage, False)
        print(
            f"Warthog pivot A/B: disabled {disabled} non-wheel robot colliders; "
            "the four tyre cylinders remain enabled",
            flush=True,
        )
    _CREVASSE_RAY_PROBE = CrevasseRayProbe(stage)
    if _WHEEL_PIVOT_DIAGNOSTIC_ENABLED:
        run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_dir = Path(__file__).resolve().parents[1] / "outputs" / "warthog_pivot_diagnostic" / run_id
        _WHEEL_PIVOT_DIAGNOSTIC = WheelPivotDiagnostic(output_dir)
        print(
            "Warthog pivot diagnostic enabled: no avoidance/FSM commands; "
            "hold -> 30 deg pivot -> hold -> equal-wheel straight drive -> "
            "hold -> second 30 deg pivot -> hold -> equal-wheel straight drive",
            flush=True,
        )
        _WHEEL_PIVOT_DIAGNOSTIC.record_collision_report(
            _report_wheel_collision_shapes(stage)
        )
    if _WHEEL_STRAIGHT_DIAGNOSTIC_ENABLED:
        run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_dir = Path(__file__).resolve().parents[1] / "outputs" / "warthog_straight_diagnostic" / run_id
        _WHEEL_STRAIGHT_DIAGNOSTIC = WheelStraightDiagnostic(
            output_dir,
            segment_distance_m=float(os.environ.get("WARTHOG_STRAIGHT_DISTANCE_M", "8.0")),
        )
        print(
            "Warthog straight diagnostic enabled: no avoidance/FSM/turn commands; "
            "hold -> equal-wheel forward "
            f"{_WHEEL_STRAIGHT_DIAGNOSTIC._segment_distance_m:g} m -> hold -> "
            f"equal-wheel reverse {_WHEEL_STRAIGHT_DIAGNOSTIC._segment_distance_m:g} m",
            flush=True,
        )
        _WHEEL_STRAIGHT_DIAGNOSTIC.record_collision_report(
            _report_wheel_collision_shapes(stage)
        )
    if _ORIGIN_SHIFT_FRAME_AUDIT_ENABLED:
        if runtime.CHRONO_MODE:
            raise RuntimeError("ORIGIN_SHIFT_FRAME_AUDIT requires rendered non-Chrono mode")
        _ORIGIN_SHIFT_FRAME_AUDIT = _OriginShiftFrameAudit()
        print(
            "Origin-shift frame audit enabled: mounted RGB frames plus "
            "paused_before_shift/paused_after_shift evidence; "
            f"output={_ORIGIN_SHIFT_FRAME_AUDIT.output_dir}",
            flush=True,
        )
    if _CREVASSE_AVOIDANCE_TEST_ENABLED:
        _RGBD_OBSTACLE_PROBE = RgbdObstacleProbe()
        _CREVASSE_AVOIDANCE_CONTROLLER = (
            LongRunRaycastAvoidanceController(_CREVASSE_TEST_ROUTE)
            if _CREVASSE_LONG_RUN_ENABLED
            else CrevasseAvoidanceTestController(_CREVASSE_TEST_ROUTE)
        )
        _CREVASSE_FALL_DETECTOR = CrevasseFallDetector()
        if _SCENARIO_EVALUATION_ENABLED:
            _SCENARIO_WATCHDOG = _ScenarioWatchdog(
                (_CREVASSE_TEST_ROUTE.goal_x, _CREVASSE_TEST_ROUTE.goal_y)
            )
        log_dir = Path(
            os.environ.get(
                "CREVASSE_AVOIDANCE_LOG_DIR",
                str(Path(__file__).resolve().parents[1] / "outputs" / "crevasse_avoidance" / "manual_run"),
            )
        )
        _CREVASSE_RUN_LOGGER = CrevasseAvoidanceRunLogger(
            log_dir,
            _CREVASSE_TEST_ROUTE,
            tile_size_m=runtime.DEFAULT_CONFIG.tile_stream_tile_size_m,
            tile_start_x=_GLOBAL_LOCAL_FRAME.minimum_tile_x,
            tile_start_y=_GLOBAL_LOCAL_FRAME.minimum_tile_y,
        )
        print(
            "Automatic crevasse + RGB-D obstacle avoidance enabled: 2.0 m/s; "
            "manual W/A/S/D drive commands are ignored for this run"
        )
        print(f"Crevasse avoidance run data: {log_dir}")
        if _SCENARIO_WATCHDOG is not None:
            print(
                "Scenario evaluation watchdog enabled: "
                "records timeout and sustained lack-of-progress as terminal failures",
                flush=True,
            )
runtime._after_scene_created = _after_scene_created_with_crevasse_probe


def _global_xy(local_x: float, local_y: float) -> tuple[float, float]:
    """Reconstruct float64 map coordinates from a live local PhysX pose."""
    if _GLOBAL_LOCAL_FRAME is None:
        raise RuntimeError("Floating-origin frame is unavailable")
    return _GLOBAL_LOCAL_FRAME.local_to_global(local_x, local_y)


def _finish_crevasse_avoidance_test(reason: str, position, *, vertical_speed_mps: float | None = None) -> None:
    """Persist terminal state, then leave the dedicated autonomous run."""
    global _CREVASSE_EXIT_REQUESTED
    if _CREVASSE_EXIT_REQUESTED:
        return
    _CREVASSE_EXIT_REQUESTED = True
    global_x, global_y = _global_xy(float(position[0]), float(position[1]))
    if _CREVASSE_RUN_LOGGER is not None:
        if reason == "crevasse_fall" and vertical_speed_mps is not None:
            _CREVASSE_RUN_LOGGER.record_fall(global_x, global_y, float(position[2]), vertical_speed_mps)
        _CREVASSE_RUN_LOGGER.finish(reason, global_x, global_y)
    print(
        f"Crevasse avoidance test ended: {reason}; global=({global_x:.3f}, {global_y:.3f}); "
        "saving data and closing Isaac Sim",
        flush=True,
    )
    if _CREVASSE_AUTO_EXIT:
        runtime.omni.timeline.get_timeline_interface().stop()
        # runtime.main catches this and executes its normal writer/articulation
        # cleanup, including closing the SimulationApp exactly once.
        raise KeyboardInterrupt


def _physics_link_yaw(path: str) -> float | None:
    """Read a rigid body's world yaw without creating or modifying a prim."""
    transform = runtime.omni.physx.get_physx_interface().get_rigidbody_transformation(path)
    if not transform.get("ret_val", False):
        return None
    qx, qy, qz, qw = (float(value) for value in transform["rotation"])
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def _physics_wheel_axle_heading(path: str, chassis_yaw: float) -> float:
    """Return a wheel's *physical* rolling heading, without changing it.

    The Warthog wheel joint spins about local Y.  Unlike a visual wheel yaw,
    that local-Y axis is invariant under wheel spin, so its world direction
    tells us whether the tire contact frame actually followed the chassis
    through each pivot.  The two signs describe the same axle; pick the
    rolling direction nearest the chassis heading for an unambiguous log.
    """
    transform = runtime.omni.physx.get_physx_interface().get_rigidbody_transformation(path)
    if not transform.get("ret_val", False):
        return math.nan
    qx, qy, qz, qw = (float(value) for value in transform["rotation"])
    # World direction of the link's local +Y axis (the wheel axle).
    axle_x = 2.0 * (qx * qy - qw * qz)
    axle_y = 1.0 - 2.0 * (qx * qx + qz * qz)
    axle_yaw = math.atan2(axle_y, axle_x)
    candidates = (axle_yaw - math.pi / 2.0, axle_yaw + math.pi / 2.0)
    return min(
        candidates,
        key=lambda candidate: abs(
            (candidate - chassis_yaw + math.pi) % (2.0 * math.pi) - math.pi
        ),
    )


def _diagnostic_ground_slope(x: float, y: float) -> tuple[float, float, float]:
    """Measure the composed collision-surface slope at XY, read-only.

    This is deliberately diagnostic only.  It samples the actual collision
    mesh beneath the rover rather than inferring flatness from the viewport.
    A fixed downhill heading matching both direct-drive courses would explain
    a post-pivot crab trajectory without implicating the wheel command.
    """
    stage = runtime.omni.usd.get_context().get_stage()
    global_x, global_y = _global_xy(x, y)
    tile_x, tile_y = tile_index_for_position(
        world_x=global_x,
        world_y=global_y,
        stream_start_x=_GLOBAL_LOCAL_FRAME.minimum_tile_x,
        stream_start_y=_GLOBAL_LOCAL_FRAME.minimum_tile_y,
        tile_size_m=runtime.DEFAULT_CONFIG.tile_stream_tile_size_m,
    )
    root = stage.GetPrimAtPath(
        f"{runtime.DEFAULT_CONFIG.terrain_tiles_prim_path}/"
        f"x{tile_x:04d}_y{tile_y:04d}/Collision"
    )
    if not root.IsValid():
        raise RuntimeError(f"Diagnostic collision tile is unavailable: {root.GetPath()}")
    sample_m = 1.0
    centre = _terrain_height_at_xy(stage, root, x, y)
    dz_dx = (
        _terrain_height_at_xy(stage, root, x + sample_m, y)
        - _terrain_height_at_xy(stage, root, x - sample_m, y)
    ) / (2.0 * sample_m)
    dz_dy = (
        _terrain_height_at_xy(stage, root, x, y + sample_m)
        - _terrain_height_at_xy(stage, root, x, y - sample_m)
    ) / (2.0 * sample_m)
    return centre, dz_dx, dz_dy


def _apply_crevasse_avoidance_test_drive(warthog, wheel_indices) -> None:
    """Apply a smooth autonomous test command after collision/probe updates."""
    if _CREVASSE_AVOIDANCE_CONTROLLER is None or _CREVASSE_RAY_PROBE is None:
        raise RuntimeError("Crevasse avoidance test was not initialized")
    position, orientation = warthog.get_world_pose()
    global_x, global_y = _global_xy(float(position[0]), float(position[1]))
    yaw = yaw_from_wxyz(orientation)
    chassis_velocity = warthog.get_linear_velocity()
    vertical_speed = float(chassis_velocity[2])
    horizontal_speed = math.hypot(float(chassis_velocity[0]), float(chassis_velocity[1]))
    chassis_angular_velocity = warthog.get_angular_velocity()
    yaw_rate = float(chassis_angular_velocity[2])
    # Read the independently simulated chassis link without wrapping or
    # modifying it.  This diagnostic distinguishes an articulation-root pose
    # issue from wheel-contact slip; PhysX exposes rotations as x,y,z,w.
    physics_chassis_yaw = _physics_link_yaw(_PHYSICS_CHASSIS_PATH)
    physics_left_diff_yaw = _physics_link_yaw(_PHYSICS_LEFT_DIFF_PATH)
    physics_right_diff_yaw = _physics_link_yaw(_PHYSICS_RIGHT_DIFF_PATH)
    if _CREVASSE_FALL_DETECTOR is not None and _CREVASSE_FALL_DETECTOR.update(
        z_m=float(position[2]),
        vertical_speed_mps=vertical_speed,
        dt=1.0 / runtime.SIMULATION_HZ,
    ):
        warthog._articulation_view.set_joint_velocity_targets(
            velocities=runtime.np.zeros(4), joint_indices=list(wheel_indices)
        )
        _finish_crevasse_avoidance_test(
            "crevasse_fall", position, vertical_speed_mps=vertical_speed
        )
        return
    if _SCENARIO_WATCHDOG is not None:
        watchdog_reason = _SCENARIO_WATCHDOG.update(
            global_x, global_y, 1.0 / runtime.SIMULATION_HZ
        )
        if watchdog_reason is not None:
            warthog._articulation_view.set_joint_velocity_targets(
                velocities=runtime.np.zeros(4), joint_indices=list(wheel_indices)
            )
            _finish_crevasse_avoidance_test(watchdog_reason, position)
            return
    # The short reproducible demo uses the older controller, which has no
    # emergency-brake phase.  Keep that scenario compatible.
    emergency_braking = bool(
        getattr(_CREVASSE_AVOIDANCE_CONTROLLER, "emergency_brake_active", False)
    )
    linear, angular = _CREVASSE_AVOIDANCE_CONTROLLER.update(
        x=global_x,
        y=global_y,
        yaw=yaw,
        probe_detected=_CREVASSE_RAY_PROBE.detected,
        probe_scanning=_CREVASSE_RAY_PROBE.scanning,
        probe_scan_confirmed=_CREVASSE_RAY_PROBE.scan_confirmed,
        probe_scan_danger_headings=_CREVASSE_RAY_PROBE.scan_dangerous_headings,
        probe_forward_sample_id=_CREVASSE_RAY_PROBE.forward_sample_id,
        probe_distances=_CREVASSE_RAY_PROBE.latest_distances,
        probe_danger_mask=_CREVASSE_RAY_PROBE.latest_danger_mask,
        obstacle_detected=bool(
            _RGBD_OBSTACLE_PROBE is not None and _RGBD_OBSTACLE_PROBE.detected
        ),
        obstacle_distance_m=(
            _RGBD_OBSTACLE_PROBE.nearest_distance_m
            if _RGBD_OBSTACLE_PROBE is not None
            else None
        ),
        linear_speed_mps=horizontal_speed,
        angular_speed_rps=yaw_rate,
        dt=1.0 / runtime.SIMULATION_HZ,
    )
    _CREVASSE_RAY_PROBE.set_rotation_scan_active(
        bool(getattr(_CREVASSE_AVOIDANCE_CONTROLLER, "rotation_scan_active", False))
    )
    linear, angular = _AUTONOMOUS_DRIVE_COMMAND.update_twist(
        requested_linear=linear,
        requested_angular=angular,
        max_linear_speed=runtime.DEFAULT_CONFIG.linear_speed,
        low_speed_angular_speed=math.radians(runtime.DEFAULT_CONFIG.angular_speed_degrees),
        high_speed_angular_speed=math.radians(runtime.DEFAULT_CONFIG.high_speed_turn_degrees),
        linear_acceleration=runtime.DEFAULT_CONFIG.drive_acceleration_mps2,
        braking_acceleration=runtime.DEFAULT_CONFIG.drive_braking_mps2,
        angular_acceleration=math.radians(
            runtime.DEFAULT_CONFIG.angular_acceleration_degrees_per_s2
        ),
        dt=1.0 / runtime.SIMULATION_HZ,
        turn_in_place_angular_speed=math.radians(
            runtime.DEFAULT_CONFIG.turn_in_place_activation_degrees_per_s
        ),
        turn_in_place_entry_speed=runtime.DEFAULT_CONFIG.turn_in_place_entry_speed_mps,
        immediate_brake_on_stop=runtime.DEFAULT_CONFIG.immediate_brake_on_stop,
    )
    # Twist ramping alone still leaves the chassis coasting for a few frames.
    # A new ground-loss candidate receives a physical wheel-target zero first.
    stationary_hold = bool(
        getattr(_CREVASSE_AVOIDANCE_CONTROLLER, "stationary_hold_active", False)
    )
    wheel_target_left = 0.0
    wheel_target_right = 0.0
    if emergency_braking or stationary_hold:
        warthog._articulation_view.set_joint_velocity_targets(
            velocities=runtime.np.zeros(4), joint_indices=list(wheel_indices)
        )
    else:
        left, right = runtime.wheel_angular_velocities(
            linear,
            angular,
            runtime.DEFAULT_CONFIG.wheel_radius,
            runtime.DEFAULT_CONFIG.track_width,
        )
        wheel_target_left = float(left)
        wheel_target_right = float(right)
        warthog._articulation_view.set_joint_velocity_targets(
            velocities=runtime.np.array([left, right, left, right]),
            joint_indices=list(wheel_indices),
        )
    actual_joint_velocities = warthog.get_joint_velocities()[list(wheel_indices)]
    measured_joint_efforts = warthog.get_measured_joint_efforts(
        joint_indices=list(wheel_indices)
    )
    if _CREVASSE_RUN_LOGGER is not None:
        _CREVASSE_RUN_LOGGER.record(
            dt=1.0 / runtime.SIMULATION_HZ,
            x=global_x, y=global_y, z=float(position[2]), yaw=yaw,
            phase=_CREVASSE_AVOIDANCE_CONTROLLER.phase,
            target=_CREVASSE_AVOIDANCE_CONTROLLER.target,
            probe_detected=_CREVASSE_RAY_PROBE.detected,
            probe_scanning=_CREVASSE_RAY_PROBE.scanning,
            probe_scan_confirmed=_CREVASSE_RAY_PROBE.scan_confirmed,
            scan_yaw_degrees=_CREVASSE_RAY_PROBE.scan_yaw_degrees,
            trial_distance_m=getattr(
                _CREVASSE_AVOIDANCE_CONTROLLER, "trial_distance_m", None
            ),
            trial_side=getattr(_CREVASSE_AVOIDANCE_CONTROLLER, "trial_side", None),
            last_redetection_distance_m=getattr(
                _CREVASSE_AVOIDANCE_CONTROLLER,
                "last_redetection_distance_m",
                None,
            ),
            rgbd_obstacle_detected=bool(
                _RGBD_OBSTACLE_PROBE is not None and _RGBD_OBSTACLE_PROBE.detected
            ),
            rgbd_obstacle_distance_m=(
                _RGBD_OBSTACLE_PROBE.nearest_distance_m
                if _RGBD_OBSTACLE_PROBE is not None
                else None
            ),
            body_vx_mps=float(chassis_velocity[0]),
            body_vy_mps=float(chassis_velocity[1]),
            body_wz_rps=float(chassis_angular_velocity[2]),
            wheel_target_left_rad_s=wheel_target_left,
            wheel_target_right_rad_s=wheel_target_right,
            wheel_actual_rad_s=tuple(float(value) for value in actual_joint_velocities),
            wheel_measured_effort_nm=tuple(
                float(value) for value in measured_joint_efforts
            ),
            physics_chassis_yaw_rad=physics_chassis_yaw,
            physics_left_diff_yaw_rad=physics_left_diff_yaw,
            physics_right_diff_yaw_rad=physics_right_diff_yaw,
        )
    if _CREVASSE_AVOIDANCE_CONTROLLER.complete:
        _finish_crevasse_avoidance_test(_CREVASSE_AVOIDANCE_CONTROLLER.terminal_reason, position)


def _apply_wheel_pivot_diagnostic_drive(warthog, wheel_indices) -> None:
    """Run the fixed mechanical diagnostic without any avoidance control."""
    global _WHEEL_PIVOT_DIAGNOSTIC
    if _WHEEL_PIVOT_DIAGNOSTIC is None:
        raise RuntimeError("Warthog pivot diagnostic was not initialized")
    position, orientation = warthog.get_world_pose()
    yaw = yaw_from_wxyz(orientation)
    wheel_axle_headings = tuple(
        _physics_wheel_axle_heading(path, yaw)
        for path in _PHYSICS_WHEEL_LINK_PATHS
    )
    left, right = _WHEEL_PIVOT_DIAGNOSTIC.update(
        x=float(position[0]), y=float(position[1]), yaw=yaw,
        dt=1.0 / runtime.SIMULATION_HZ,
        wheel_axle_headings=wheel_axle_headings,
        body_linear_velocity=tuple(float(value) for value in warthog.get_linear_velocity()),
        body_yaw_rate_rps=float(warthog.get_angular_velocity()[2]),
    )
    if _WHEEL_PIVOT_DIAGNOSTIC.should_sample_ground():
        surface_z, dz_dx, dz_dy = _diagnostic_ground_slope(
            float(position[0]), float(position[1])
        )
        _WHEEL_PIVOT_DIAGNOSTIC.record_ground_sample(
            x=float(position[0]),
            y=float(position[1]),
            surface_z=surface_z,
            dz_dx=dz_dx,
            dz_dy=dz_dy,
        )
        print(
            "Warthog pivot diagnostic ground slope: "
            f"grade={100.0 * math.hypot(dz_dx, dz_dy):.2f}% "
            f"downhill={math.degrees(math.atan2(-dz_dy, -dz_dx)):.1f} deg",
            flush=True,
        )
    if _WHEEL_PIVOT_DIAGNOSTIC.phase.startswith("HOLD"):
        warthog._articulation_view.set_joint_velocity_targets(
            velocities=runtime.np.zeros(4), joint_indices=list(wheel_indices)
        )
    else:
        warthog._articulation_view.set_joint_velocity_targets(
            velocities=runtime.np.array([left, right, left, right]),
            joint_indices=list(wheel_indices),
        )
    if _WHEEL_PIVOT_DIAGNOSTIC.finished:
        output = _WHEEL_PIVOT_DIAGNOSTIC.finish()
        print(f"Warthog pivot diagnostic complete: {output}", flush=True)
        runtime.omni.timeline.get_timeline_interface().stop()
        raise KeyboardInterrupt


def _apply_wheel_straight_diagnostic_drive(warthog, wheel_indices) -> None:
    """Run a no-turn direct drivetrain diagnostic from a stationary start."""
    global _WHEEL_STRAIGHT_DIAGNOSTIC
    if _WHEEL_STRAIGHT_DIAGNOSTIC is None:
        raise RuntimeError("Warthog straight diagnostic was not initialized")
    position, orientation = warthog.get_world_pose()
    yaw = yaw_from_wxyz(orientation)
    global_x, global_y = _global_xy(float(position[0]), float(position[1]))
    left, right = _WHEEL_STRAIGHT_DIAGNOSTIC.update(
        x=global_x, y=global_y, yaw=yaw,
        dt=1.0 / runtime.SIMULATION_HZ,
    )
    if _WHEEL_STRAIGHT_DIAGNOSTIC.should_sample_ground():
        surface_z, dz_dx, dz_dy = _diagnostic_ground_slope(
            float(position[0]), float(position[1])
        )
        _WHEEL_STRAIGHT_DIAGNOSTIC.record_ground_sample(
            x=float(position[0]), y=float(position[1]), surface_z=surface_z,
            dz_dx=dz_dx, dz_dy=dz_dy,
        )
    warthog._articulation_view.set_joint_velocity_targets(
        velocities=runtime.np.array([left, right, left, right]),
        joint_indices=list(wheel_indices),
    )
    if _WHEEL_STRAIGHT_DIAGNOSTIC.finished:
        output = _WHEEL_STRAIGHT_DIAGNOSTIC.finish()
        print(f"Warthog straight diagnostic complete: {output}", flush=True)
        runtime.omni.timeline.get_timeline_interface().stop()
        raise KeyboardInterrupt


def _update_collision_window_before_drive(warthog, wheel_indices, pressed_keys) -> None:
    """Update collision attributes before the next PhysX step."""
    # Never compose/remove a tile in the same pre-step as a native origin
    # shift.  Collision preparation wins first; rebase is deferred one frame.
    # This keeps USD loading, PhysX cooking, and the paused-coordinate
    # transaction independent even at a tile boundary.
    tile_changed = False
    if _COLLISION_TILE_WINDOW is not None:
        position, _ = warthog.get_world_pose()
        tile_changed = _COLLISION_TILE_WINDOW.update(position)
    # A rebase is legal only at this otherwise quiet pre-step boundary.  It
    # pauses PhysX, shifts every live physics actor, moves resident static
    # tile roots by the same local displacement, commits the float64 map
    # offset, then resumes.  The drive command below is then applied normally.
    global _ORIGIN_SHIFT_RECORD_START_TIME_S, _ORIGIN_SHIFT_AUDIT_FORCE_DONE
    if not tile_changed and _ORIGIN_REBASER is not None:
        position_before, _ = warthog.get_world_pose()
        simulation_time_s = float(
            runtime.omni.timeline.get_timeline_interface().get_current_time()
        )
        if _ORIGIN_SHIFT_RECORD_START_TIME_S is None:
            _ORIGIN_SHIFT_RECORD_START_TIME_S = simulation_time_s
        elapsed_s = simulation_time_s - _ORIGIN_SHIFT_RECORD_START_TIME_S
        if (
            not _ORIGIN_SHIFT_AUDIT_FORCE_DONE
            and _ORIGIN_SHIFT_AUDIT_FORCE_AFTER_S >= 0.0
            and elapsed_s >= _ORIGIN_SHIFT_AUDIT_FORCE_AFTER_S
        ):
            if (
                _ORIGIN_SHIFT_AUDIT_FORCE_DELTA_X_M == 0.0
                and _ORIGIN_SHIFT_AUDIT_FORCE_DELTA_Y_M == 0.0
            ):
                raise RuntimeError("Forced origin-shift audit requires a non-zero delta")
            _ORIGIN_SHIFT_AUDIT_FORCE_DONE = _ORIGIN_REBASER.rebase_if_needed(
                position_before,
                warthog,
                forced_delta=(
                    _ORIGIN_SHIFT_AUDIT_FORCE_DELTA_X_M,
                    _ORIGIN_SHIFT_AUDIT_FORCE_DELTA_Y_M,
                ),
            )
        else:
            _ORIGIN_REBASER.rebase_if_needed(position_before, warthog)
    if _ORIGIN_SHIFT_FRAME_AUDIT is not None:
        _ORIGIN_SHIFT_FRAME_AUDIT.sample_before_step(warthog)
        if _ORIGIN_SHIFT_FRAME_AUDIT.finished:
            output = _ORIGIN_SHIFT_FRAME_AUDIT.finish()
            print(f"Origin-shift frame audit complete: {output}", flush=True)
            runtime.omni.timeline.get_timeline_interface().stop()
            raise KeyboardInterrupt
    # Keep this independent from the image audit above.  The production-like
    # ROS bag run must measure the output of Isaac's ROS writers themselves,
    # without a Python frame-read/write workload perturbing render cadence.
    if _ORIGIN_SHIFT_RECORD_DURATION_S > 0.0:
        simulation_time_s = float(
            runtime.omni.timeline.get_timeline_interface().get_current_time()
        )
        if _ORIGIN_SHIFT_RECORD_START_TIME_S is None:
            _ORIGIN_SHIFT_RECORD_START_TIME_S = simulation_time_s
        elif simulation_time_s - _ORIGIN_SHIFT_RECORD_START_TIME_S >= _ORIGIN_SHIFT_RECORD_DURATION_S:
            print(
                "Origin-shift ROS recording complete: "
                f"{simulation_time_s - _ORIGIN_SHIFT_RECORD_START_TIME_S:.3f} s simulated",
                flush=True,
            )
            runtime.omni.timeline.get_timeline_interface().stop()
            raise KeyboardInterrupt
    if _CREVASSE_RAY_PROBE is not None:
        _CREVASSE_RAY_PROBE.update()
    if _RGBD_OBSTACLE_PROBE is not None:
        _RGBD_OBSTACLE_PROBE.update()
    if _WHEEL_PIVOT_DIAGNOSTIC_ENABLED:
        _apply_wheel_pivot_diagnostic_drive(warthog, wheel_indices)
        return
    if _WHEEL_STRAIGHT_DIAGNOSTIC_ENABLED:
        _apply_wheel_straight_diagnostic_drive(warthog, wheel_indices)
        return
    if _CREVASSE_AVOIDANCE_TEST_ENABLED:
        _apply_crevasse_avoidance_test_drive(warthog, wheel_indices)
        return
    _ORIGINAL_APPLY_DRIVE_COMMAND(warthog, wheel_indices, pressed_keys)


_ORIGINAL_APPLY_DRIVE_COMMAND = runtime._apply_drive_command
runtime._apply_drive_command = _update_collision_window_before_drive

def main() -> int:
    """Run the existing simulator and always detach the non-owning native probe."""
    try:
        return runtime.main()
    finally:
        if _ORIGIN_SHIFT_FRAME_AUDIT is not None:
            output = _ORIGIN_SHIFT_FRAME_AUDIT.finish()
            print(f"Origin-shift frame audit saved: {output}", flush=True)
        if _ORIGIN_REBASER is not None:
            _ORIGIN_REBASER.close()


if __name__ == "__main__":
    raise SystemExit(main())
