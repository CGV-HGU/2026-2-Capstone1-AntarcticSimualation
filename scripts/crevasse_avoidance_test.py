"""Sensor-gated crevasse avoidance controllers.

This is intentionally a small trial controller, not the eventual long-range
planner.  It is pure Python so its route/state behaviour can be tested without
starting Isaac Sim.  The ray probe remains the safety gate: a candidate stops
the rover, then begins a bounded side-probe bypass without a rotating scan.
"""

from __future__ import annotations

from dataclasses import dataclass
from collections import deque
import json
import math
from pathlib import Path


def _wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_wxyz(orientation) -> float:
    """Extract a planar yaw from Isaac's scalar-first quaternion."""
    w, x, y, z = (float(value) for value in orientation)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def ray_bundle_is_dangerous(
    distances: list[float],
    normal_distances: list[float | None],
    *,
    max_distance_m: float,
    jump_threshold_m: float,
    outer_guard_indices: tuple[int, ...] = (),
    previous_distances: list[float] | None = None,
    outer_guard_step_threshold_m: float = 0.0,
) -> bool:
    """Classify a ground-ray bundle without treating one slope as a hole.

    A single diagonal ray can lengthen over ordinary undulating terrain.  A
    sustained crevasse edge normally changes two adjacent beams, whereas a
    true no-return remains an immediate safety condition even on one beam.
    Outer wheel-guard beams are also individually conservative: losing ground
    beneath a single outside wheel is unsafe even when centre beams are clear.
    """
    if len(distances) != len(normal_distances):
        raise ValueError("distance and baseline bundles must have equal length")
    if previous_distances is not None and len(distances) != len(previous_distances):
        raise ValueError("distance and previous bundles must have equal length")
    no_returns = [distance >= max_distance_m - 1e-3 for distance in distances]
    sudden_lengthening = [
        baseline is not None and distance - baseline >= jump_threshold_m
        for distance, baseline in zip(distances, normal_distances)
    ]
    if any(no_returns) or sum(sudden_lengthening) >= 2:
        return True
    for index in outer_guard_indices:
        if not (0 <= index < len(sudden_lengthening)) or not sudden_lengthening[index]:
            continue
        if previous_distances is None or outer_guard_step_threshold_m <= 0.0:
            return True
        if distances[index] - previous_distances[index] >= outer_guard_step_threshold_m:
            return True
    return False


@dataclass(frozen=True)
class TestRoute:
    """One reproducible crossing of tile x0003_y0001's southern crevasse."""

    __test__ = False

    start_x: float = 2950.0
    start_y: float = 170.0
    goal_x: float = 2950.0
    goal_y: float = 430.0
    # The observed crevasse ends at about x=2995 m and y=353 m.  Keep a
    # modest, fixed margin outside it rather than turning farther right each
    # time the rover's instantaneous yaw happens to change.
    east_bypass_x: float = 3010.0
    north_clearance_y: float = 380.0
    cruise_speed_mps: float = 2.0
    arrival_radius_m: float = 3.0


@dataclass(frozen=True)
class LongRunRoute:
    """A 10 km diagonal crossing that remains 500 m inside map boundaries.

    The 10 x 10 tile map covers 0--10,000 m in both world axes.  These two
    points are exactly 10 km apart and exercise x0001→x0010 plus y0001→y0005
    streaming transitions without starting on an outer tile edge.
    """

    __test__ = False

    start_x: float = 500.0
    start_y: float = 500.0
    goal_x: float = 9500.0
    goal_y: float = 4858.898943540674
    cruise_speed_mps: float = 2.0
    arrival_radius_m: float = 4.0
    # Map-free two-trial rule.  The probe head stays fixed; the rover makes
    # no sensing sweep.  It simply tries one 30 degree escape heading after a
    # 5 m retreat, and mirrors to the opposite side only when that trial is
    # redetected before ``rapid_redetection_distance_m``.
    emergency_brake_seconds: float = 0.4
    backoff_distance_m: float = 5.0
    reverse_speed_mps: float = 0.5
    bypass_turn_angle_degrees: float = 30.0
    # 5 m retreat followed by a 30 degree heading reaches a perpendicular
    # crevasse again after 5 / cos(30) = 5.77 m.  Only a substantially
    # earlier hit means this first side trial was immediately pointed back
    # into the crevasse; then, and only then, try the opposite side.
    rapid_redetection_distance_m: float = 4.5
    # This is independent of the side-choice rule.  At this interval the rover
    # stops and checks the destination heading in place; it never blindly
    # turns back toward a crevasse that may extend for hundreds of metres.
    goal_reacquire_distance_m: float = 15.0
    goal_heading_clear_samples: int = 3
    # Terrain can yaw a skid-steer rover by a few degrees while it remains
    # safely travelling forward.  Do not interrupt every such disturbance
    # with a stop-and-pivot primitive; reserve that primitive for a material
    # heading departure.  The smaller scan tolerance below is retained for
    # stationary post-bypass safety checks.
    goal_drive_heading_tolerance_degrees: float = 8.0
    scan_heading_tolerance_degrees: float = 2.0
    # A skid-steer rover must scrub its tyres to rotate.  Keep the autonomous
    # pivot deliberately slow so that scrub is confined to the turn rather
    # than carried into the following reverse/straight segment.
    pivot_max_angular_speed_degrees: float = 12.0
    pivot_angular_acceleration_degrees_per_s2: float = 18.0
    # The command-state ramp can reach zero before the physical chassis has
    # stopped yawing.  Require a short, measured IMU-rate settle before any
    # post-pivot forward wheel target is permitted.
    post_pivot_settle_yaw_rate_degrees_per_s: float = 1.5
    post_pivot_settle_seconds: float = 0.25
    bypass_speed_mps: float = 0.5
    max_detour_steps: int = 40
    # Retained only for backwards-compatible route-file parsing.  This
    # controller intentionally does not consume waypoints: the only planned
    # navigation datum is the final destination coordinate.
    waypoints: tuple[tuple[float, float], ...] = ()

    @classmethod
    def from_json(cls, path: str | Path) -> "LongRunRoute":
        """Load start/goal coordinates; optional legacy waypoints are ignored."""
        source = Path(path)
        data = json.loads(source.read_text(encoding="utf-8"))
        try:
            start_x = float(data["start_x"])
            start_y = float(data["start_y"])
            goal_x = float(data["goal_x"])
            goal_y = float(data["goal_y"])
            waypoints = tuple(
                (float(point[0]), float(point[1]))
                for point in data.get("waypoints", ())
            )
        except (KeyError, TypeError, ValueError, IndexError) as error:
            raise ValueError(f"Invalid slope-route file: {source}") from error
        if any(not math.isfinite(value) for point in waypoints for value in point):
            raise ValueError(f"Slope-route file contains non-finite waypoint: {source}")
        return cls(
            start_x=start_x, start_y=start_y, goal_x=goal_x, goal_y=goal_y,
            waypoints=waypoints,
        )


class CrevasseFallDetector:
    """Detect a rapid chassis drop, not ordinary gradual terrain descent."""

    def __init__(
        self,
        *,
        history_seconds: float = 1.5,
        # Antarctic terrain includes sustained steep descents.  Treat only a
        # genuinely rapid loss of support as a crevasse fall; a 1--2 m/s
        # downhill traversal must remain drivable.
        drop_threshold_m: float = 3.0,
        downward_speed_mps: float = 3.0,
    ) -> None:
        self._history_seconds = history_seconds
        self._drop_threshold_m = drop_threshold_m
        self._downward_speed_mps = downward_speed_mps
        self._time_s = 0.0
        self._heights: deque[tuple[float, float]] = deque()

    def update(self, *, z_m: float, vertical_speed_mps: float, dt: float) -> bool:
        if dt <= 0:
            raise ValueError("dt must be positive")
        self._time_s += dt
        while self._heights and self._heights[0][0] < self._time_s - self._history_seconds:
            self._heights.popleft()
        reference_z = max((height for _, height in self._heights), default=z_m)
        falling = (
            reference_z - z_m >= self._drop_threshold_m
            and vertical_speed_mps <= -self._downward_speed_mps
        )
        self._heights.append((self._time_s, z_m))
        return falling


class CrevasseAvoidanceTestController:
    """Stop on a probe event, bypass right, then resume the goal."""

    def __init__(self, route: TestRoute = TestRoute()) -> None:
        self.route = route
        self.phase = "GOAL"
        self._target = (route.goal_x, route.goal_y)
        self._event_pose: tuple[float, float, float] | None = None
        self._resume_phase = "GOAL"
        self._resume_target = self._target
        self._linear = 0.0
        self._angular = 0.0
        self._announced_phase: str | None = None

    @property
    def complete(self) -> bool:
        return self.phase == "COMPLETE"

    @property
    def terminal_reason(self) -> str:
        return "goal_reached"

    @property
    def target(self) -> tuple[float, float]:
        return self._target

    def _announce(self, message: str) -> None:
        if message != self._announced_phase:
            print(f"Crevasse avoidance test: {message}", flush=True)
            self._announced_phase = message

    @staticmethod
    def _move_toward(current: float, target: float, maximum_delta: float) -> float:
        return current + max(-maximum_delta, min(target - current, maximum_delta))

    def _smoothed_twist(
        self,
        requested_linear: float,
        requested_angular: float,
        dt: float,
        *,
        angular_acceleration_rps2: float = 2.5,
    ):
        linear_rate = 3.5 if abs(requested_linear) < abs(self._linear) else 1.5
        self._linear = self._move_toward(self._linear, requested_linear, linear_rate * dt)
        self._angular = self._move_toward(
            self._angular,
            requested_angular,
            angular_acceleration_rps2 * dt,
        )
        return self._linear, self._angular

    @staticmethod
    def _translation_heading_tolerance() -> float:
        """Heading error below which straight motion is permitted."""
        return math.radians(3.0)

    def _set_detour_targets(self) -> None:
        assert self._event_pose is not None
        _, event_y, _ = self._event_pose
        # This short visual test has a surveyed safe corridor.  Use world
        # coordinates, not body-right, so an incidental heading change cannot
        # produce the large diagonal detour seen in the first run.
        self._side_target = (self.route.east_bypass_x, event_y)
        self._forward_target = (
            self.route.east_bypass_x,
            max(event_y, self.route.north_clearance_y),
        )
        self._target = self._side_target
        self.phase = "BYPASS_SIDE"
        self._announce(
            f"crevasse candidate; bypass right to ({self._target[0]:.1f}, {self._target[1]:.1f})"
        )

    def _advance_if_arrived(self, x: float, y: float) -> bool:
        if math.dist((x, y), self._target) > self.route.arrival_radius_m:
            return False
        if self.phase == "BYPASS_SIDE":
            self.phase = "BYPASS_FORWARD"
            self._target = self._forward_target
            self._announce(
                f"clear side reached; passing crevasse to ({self._target[0]:.1f}, {self._target[1]:.1f})"
            )
        elif self.phase == "BYPASS_FORWARD":
            self.phase = "GOAL"
            self._target = (self.route.goal_x, self.route.goal_y)
            self._announce("clearance reached; returning to destination")
        elif self.phase == "GOAL":
            self.phase = "COMPLETE"
            self._target = (x, y)
            self._announce("destination reached; rover stopped")
        return True

    def update(
        self,
        *,
        x: float,
        y: float,
        yaw: float,
        probe_detected: bool,
        probe_scanning: bool,
        probe_scan_confirmed: bool | None,
        dt: float,
        probe_scan_danger_headings: tuple[float, ...] = (),
        probe_forward_sample_id: int = 0,
        probe_distances: tuple[float, ...] = (),
        probe_danger_mask: tuple[bool, ...] = (),
        linear_speed_mps: float = 0.0,
        angular_speed_rps: float = 0.0,
        obstacle_detected: bool = False,
        obstacle_distance_m: float | None = None,
    ) -> tuple[float, float]:
        """Return a smooth `(linear m/s, angular rad/s)` autonomous command."""
        if dt <= 0:
            raise ValueError("dt must be positive")

        if self.phase in {"GOAL", "BYPASS_FORWARD"} and (probe_detected or obstacle_detected):
            self._event_pose = (x, y, yaw)
            self._resume_phase = self.phase
            self._resume_target = self._target
            self._set_detour_targets()

        if self.complete:
            return self._smoothed_twist(0.0, 0.0, dt)

        self._advance_if_arrived(x, y)
        if self.complete:
            return self._smoothed_twist(0.0, 0.0, dt)

        target_x, target_y = self._target
        desired_yaw = math.atan2(target_y - y, target_x - x)
        error = _wrap_angle(desired_yaw - yaw)
        # Snow driving uses a strict stop-turn-go policy: never ask a
        # skid-steer chassis to generate longitudinal and yaw motion together.
        if abs(error) > self._translation_heading_tolerance():
            requested_linear = 0.0
            requested_angular = max(-1.0, min(1.0, 1.7 * error))
        else:
            requested_linear = self.route.cruise_speed_mps
            requested_angular = 0.0
        return self._smoothed_twist(requested_linear, requested_angular, dt)


class LongRunRaycastAvoidanceController:
    """Map-free, two-trial crevasse avoidance for a goal-directed rover.

    The five fixed rays are only a stop gate.  A detection causes a hard
    brake, a 5 m retreat along the heading just travelled, then a 30 degree
    low-speed trial to one side.  If that trial meets another candidate before
    its configured rapid-redetection distance, it is treated as an unsuccessful
    side choice: after another 5 m retreat, the rover tries the opposite
    side, exactly 60 degrees from the first trial.  No map, terrain labels,
    fan scan, or crevasse ground truth participates in the decision.
    """

    def __init__(self, route: LongRunRoute = LongRunRoute()) -> None:
        self.route = route
        self.phase = "GOAL"
        self._target = (route.goal_x, route.goal_y)
        self._linear = 0.0
        self._angular = 0.0
        self._announced_phase: str | None = None
        self._terminal_reason: str | None = None
        self._brake_remaining_s = 0.0
        self._backoff_heading = 0.0
        self._backoff_start: tuple[float, float] | None = None
        self._planned_bypass_heading = 0.0
        self._trial_reference_heading = 0.0
        self._trial_side = 1.0
        self._opposite_trial_used = False
        self._detour_distance_m = 0.0
        self._last_detour_position: tuple[float, float] | None = None
        self._last_redetection_distance_m: float | None = None
        self._goal_check_safe_samples = 0
        self._goal_check_last_sample_id = 0
        self._avoidance_events = 0
        # A pivot is an open-loop wheel primitive, not a yaw-error PID.  At
        # its start we snapshot the IMU yaw and the one required signed angle;
        # during the pivot the left/right wheel target remains constant until
        # the measured accumulated angle reaches that amount.
        self._pivot_start_yaw: float | None = None
        self._pivot_target_yaw: float | None = None
        self._pivot_delta_radians = 0.0
        self._pivot_settle_remaining_s = 0.0

    @property
    def complete(self) -> bool:
        return self.phase in {"COMPLETE", "FAILED"}

    @property
    def terminal_reason(self) -> str:
        return self._terminal_reason or "goal_reached"

    @property
    def target(self) -> tuple[float, float]:
        return self._target

    @property
    def trial_distance_m(self) -> float | None:
        """Distance accumulated only while a 30 degree trial is driving."""
        return self._detour_distance_m if self.phase == "DETOUR_DRIVE" else None

    @property
    def trial_side(self) -> str | None:
        if self.phase not in {
            "EMERGENCY_BRAKE", "REVERSE_5M", "ALIGN_TRIAL",
            "DETOUR_DRIVE",
        }:
            return None
        return "left" if self._trial_side > 0.0 else "right"

    @property
    def last_redetection_distance_m(self) -> float | None:
        """Most recent 30 degree trial travel at the next danger detection."""
        return self._last_redetection_distance_m

    @property
    def emergency_brake_active(self) -> bool:
        """The runtime must zero wheel targets and chassis momentum."""
        return self.phase == "EMERGENCY_BRAKE"

    @property
    def stationary_hold_active(self) -> bool:
        """True when wheel targets must be physically zeroed."""
        return (
            self.phase in {"EMERGENCY_BRAKE", "CHECK_GOAL_SAMPLE"}
            or self._pivot_settle_remaining_s > 0.0
        )

    def consume_fan_scan_request(self) -> bool:
        """Compatibility no-op: rotating the sensor head is not used."""
        return False

    @property
    def rotation_scan_active(self) -> bool:
        """The rover never performs a left/right scan in this controller."""
        return False

    def _announce(self, message: str) -> None:
        if message != self._announced_phase:
            print(f"Long-run avoidance: {message}", flush=True)
            self._announced_phase = message

    @staticmethod
    def _move_toward(current: float, target: float, maximum_delta: float) -> float:
        return current + max(-maximum_delta, min(target - current, maximum_delta))

    def _smoothed_twist(
        self,
        requested_linear: float,
        requested_angular: float,
        dt: float,
        *,
        angular_acceleration_rps2: float = 2.5,
    ):
        linear_rate = 3.5 if abs(requested_linear) < abs(self._linear) else 1.5
        self._linear = self._move_toward(self._linear, requested_linear, linear_rate * dt)
        self._angular = self._move_toward(
            self._angular,
            requested_angular,
            angular_acceleration_rps2 * dt,
        )
        return self._linear, self._angular

    @staticmethod
    def _translation_heading_tolerance() -> float:
        return math.radians(3.0)

    def _heading_reached(self, desired_yaw: float, yaw: float) -> bool:
        return abs(_wrap_angle(desired_yaw - yaw)) <= math.radians(
            self.route.scan_heading_tolerance_degrees
        )

    def _reset_fixed_pivot(self) -> None:
        self._pivot_start_yaw = None
        self._pivot_target_yaw = None
        self._pivot_delta_radians = 0.0

    def _begin_post_pivot_settle(self) -> None:
        """Block forward wheel targets until the *physical* yaw rate is calm."""
        self._linear = 0.0
        self._angular = 0.0
        self._pivot_settle_remaining_s = self.route.post_pivot_settle_seconds

    def _update_post_pivot_settle(self, angular_speed_rps: float, dt: float) -> bool:
        """Return true while a completed pivot still requires a zero-wheel hold."""
        if self._pivot_settle_remaining_s <= 0.0:
            return False
        rate_limit = math.radians(self.route.post_pivot_settle_yaw_rate_degrees_per_s)
        if abs(angular_speed_rps) <= rate_limit:
            self._pivot_settle_remaining_s = max(
                0.0, self._pivot_settle_remaining_s - dt
            )
        else:
            # The body is still rotating even though the last command was
            # zero.  Restart the short quiet interval rather than overlaying
            # a forward drive target on this residual motion.
            self._pivot_settle_remaining_s = self.route.post_pivot_settle_seconds
        self._linear = 0.0
        self._angular = 0.0
        return self._pivot_settle_remaining_s > 0.0

    def _heading_command(self, desired_yaw: float, yaw: float, dt: float) -> tuple[float, float]:
        """Execute one fixed left/right-wheel pivot, measured by IMU yaw.

        This intentionally does *not* continuously reduce yaw error.  The
        primitive chooses its sign and total angle exactly once at entry, then
        holds a constant low angular wheel command until the accumulated IMU
        yaw reaches that signed amount.  The next state owns any subsequent
        manoeuvre, so a trial turn cannot turn into a high-gain yaw chase.
        """
        tolerance = math.radians(self.route.scan_heading_tolerance_degrees)
        pivot_was_active = self._pivot_start_yaw is not None
        target_changed = (
            self._pivot_target_yaw is None
            or abs(_wrap_angle(desired_yaw - self._pivot_target_yaw)) > tolerance
        )
        # Do not create a synthetic pivot for an already-aligned stationary
        # check.  A physical settle gate is meaningful only after wheels have
        # actually received an opposite-side rotation command.
        if not pivot_was_active and abs(_wrap_angle(desired_yaw - yaw)) <= tolerance:
            self._linear = 0.0
            self._angular = 0.0
            return 0.0, 0.0
        if self._pivot_start_yaw is None or target_changed:
            self._pivot_start_yaw = yaw
            self._pivot_target_yaw = desired_yaw
            self._pivot_delta_radians = _wrap_angle(desired_yaw - yaw)

        required = self._pivot_delta_radians
        if abs(required) <= tolerance:
            # A caller may ask to align an already-correct heading (for
            # example the stationary goal-ray check).  Only a pivot that was
            # actually started needs the physical yaw-settle gate.
            if pivot_was_active:
                self._reset_fixed_pivot()
                self._begin_post_pivot_settle()
            else:
                self._linear = 0.0
                self._angular = 0.0
            return 0.0, 0.0

        assert self._pivot_start_yaw is not None
        measured = _wrap_angle(yaw - self._pivot_start_yaw)
        direction = 1.0 if required > 0.0 else -1.0
        if direction * measured >= direction * required - tolerance:
            self._reset_fixed_pivot()
            self._begin_post_pivot_settle()
            return 0.0, 0.0

        # The target is fixed for the entire primitive: equal-and-opposite
        # wheel rates rotate the Warthog in place at this bounded rate.
        requested_rate = direction * math.radians(
            self.route.pivot_max_angular_speed_degrees
        )
        return self._smoothed_twist(
            0.0,
            requested_rate,
            dt,
            angular_acceleration_rps2=math.radians(
                self.route.pivot_angular_acceleration_degrees_per_s2
            ),
        )

    def _drive_heading_command(
        self,
        desired_yaw: float,
        yaw: float,
        dt: float,
        speed_mps: float,
        *,
        drive_heading_tolerance_degrees: float | None = None,
    ) -> tuple[float, float]:
        tolerance_degrees = (
            self.route.scan_heading_tolerance_degrees
            if drive_heading_tolerance_degrees is None
            else drive_heading_tolerance_degrees
        )
        # Once a stop-and-pivot primitive has begun it owns the command until
        # its fixed IMU angle is reached.  Comparing the *moving* goal bearing
        # against the larger drive tolerance here previously released a pivot
        # early and overlaid forward wheel targets on residual body yaw.
        if self._pivot_start_yaw is not None:
            return self._heading_command(desired_yaw, yaw, dt)
        if abs(_wrap_angle(desired_yaw - yaw)) > math.radians(tolerance_degrees):
            return self._heading_command(desired_yaw, yaw, dt)
        # A previous pivot must not carry state into normal terrain-following
        # drive.  Otherwise a small, transient grade-induced yaw error can
        # re-arm an obsolete fixed turn target on the next update.
        self._reset_fixed_pivot()
        return self._smoothed_twist(speed_mps, 0.0, dt)

    def _fail(self, x: float, y: float, reason: str, message: str) -> None:
        self.phase = "FAILED"
        self._terminal_reason = reason
        self._target = (x, y)
        self._announce(message)

    def _begin_trial(
        self,
        x: float,
        y: float,
        yaw: float,
        *,
        reference_heading: float,
        side: float,
        opposite_trial_used: bool,
        reason: str,
    ) -> None:
        """Stop now; reverse next; then drive a fixed +/-30 degree trial."""
        self._avoidance_events += 1
        if self._avoidance_events > self.route.max_detour_steps:
            self._fail(x, y, "avoidance_exhausted", "maximum crevasse avoidance events reached; rover stopped")
            return
        self._backoff_heading = yaw
        self._trial_reference_heading = reference_heading
        self._trial_side = 1.0 if side >= 0.0 else -1.0
        self._planned_bypass_heading = _wrap_angle(
            reference_heading
            + self._trial_side * math.radians(self.route.bypass_turn_angle_degrees)
        )
        self._opposite_trial_used = opposite_trial_used
        self._backoff_start = None
        self._detour_distance_m = 0.0
        self._last_detour_position = None
        self._reset_fixed_pivot()
        self._pivot_settle_remaining_s = 0.0
        self._brake_remaining_s = self.route.emergency_brake_seconds
        self.phase = "EMERGENCY_BRAKE"
        side_name = "left" if self._trial_side > 0.0 else "right"
        self._announce(
            f"crevasse candidate; brake, reverse {self.route.backoff_distance_m:.0f} m, then trial {side_name} "
            f"{math.degrees(_wrap_angle(self._planned_bypass_heading - reference_heading)):+.0f} deg ({reason})"
        )

    def _begin_initial_trial(
        self, x: float, y: float, yaw: float, *, hazard_source: str
    ) -> None:
        self._begin_trial(
            x, y, yaw,
            reference_heading=yaw,
            side=1.0,
            opposite_trial_used=False,
            reason=f"{hazard_source} initial fixed-side trial",
        )

    def _backoff_command(self, x: float, y: float, yaw: float, dt: float) -> tuple[float, float]:
        assert self._backoff_start is not None
        start_x, start_y = self._backoff_start
        reverse_progress_m = (
            (start_x - x) * math.cos(self._backoff_heading)
            + (start_y - y) * math.sin(self._backoff_heading)
        )
        if reverse_progress_m >= self.route.backoff_distance_m - 0.05:
            self.phase = "ALIGN_TRIAL"
            self._reset_fixed_pivot()
            self._announce("5 m reverse complete; aligning to the trial heading")
            return self._smoothed_twist(0.0, 0.0, dt)
        return self._smoothed_twist(-self.route.reverse_speed_mps, 0.0, dt)

    def _update_detour_distance(self, x: float, y: float) -> None:
        position = (x, y)
        if self._last_detour_position is not None:
            self._detour_distance_m += math.dist(position, self._last_detour_position)
        self._last_detour_position = position

    def _handle_trial_redetection(
        self, x: float, y: float, yaw: float, *, hazard_source: str
    ) -> None:
        measured_distance_m = self._detour_distance_m
        short_retry = measured_distance_m < self.route.rapid_redetection_distance_m
        if short_retry and not self._opposite_trial_used:
        # The trial remained dangerous before the rapid-redetection distance.
            # Mirror it about the original approach heading: from +30 to -30
            # (or vice versa), hence a 60 degree change from the first trial.
            attempted = "left" if self._trial_side > 0.0 else "right"
            replacement = "right" if self._trial_side > 0.0 else "left"
            self._begin_trial(
                x, y, yaw,
                reference_heading=self._trial_reference_heading,
                side=-self._trial_side,
                opposite_trial_used=True,
                reason=(
                    f"{hazard_source} redetected on {attempted} trial at {measured_distance_m:.1f} m "
                    f"(< {self.route.rapid_redetection_distance_m:.1f} m); switch to {replacement}, 60 deg from first trial"
                ),
            )
            self._last_redetection_distance_m = measured_distance_m
            return
        # At 4.5 m or later this is a normal subsequent encounter, not proof
        # that the first side was wrong.  Start the ordinary local 30 degree
        # rule again from the heading actually travelled.
        self._begin_initial_trial(x, y, yaw, hazard_source=hazard_source)
        self._last_redetection_distance_m = measured_distance_m

    def _goal_command(self, x: float, y: float, yaw: float, dt: float) -> tuple[float, float]:
        self._target = (self.route.goal_x, self.route.goal_y)
        if math.dist((x, y), self._target) <= self.route.arrival_radius_m:
            self.phase = "COMPLETE"
            self._terminal_reason = "goal_reached"
            self._target = (x, y)
            self._announce("destination reached; rover stopped")
            return self._smoothed_twist(0.0, 0.0, dt)
        goal_heading = math.atan2(self._target[1] - y, self._target[0] - x)
        return self._drive_heading_command(
            goal_heading,
            yaw,
            dt,
            self.route.cruise_speed_mps,
            drive_heading_tolerance_degrees=self.route.goal_drive_heading_tolerance_degrees,
        )

    def update(
        self,
        *,
        x: float,
        y: float,
        yaw: float,
        probe_detected: bool,
        probe_scanning: bool,
        probe_scan_confirmed: bool | None,
        dt: float,
        probe_scan_danger_headings: tuple[float, ...] = (),
        probe_forward_sample_id: int = 0,
        probe_distances: tuple[float, ...] = (),
        probe_danger_mask: tuple[bool, ...] = (),
        linear_speed_mps: float = 0.0,
        angular_speed_rps: float = 0.0,
        obstacle_detected: bool = False,
        obstacle_distance_m: float | None = None,
    ) -> tuple[float, float]:
        """Return a minimal stop/reverse/fixed-turn/go command sequence."""
        del probe_scanning, probe_scan_confirmed, probe_scan_danger_headings
        del probe_distances, probe_danger_mask
        obstacle_source = (
            f"RGB-D obstacle at {obstacle_distance_m:.1f} m"
            if obstacle_detected and obstacle_distance_m is not None
            else "RGB-D obstacle"
        )
        if dt <= 0:
            raise ValueError("dt must be positive")
        if self.complete:
            return self._smoothed_twist(0.0, 0.0, dt)

        if self._update_post_pivot_settle(angular_speed_rps, dt):
            self._announce("pivot complete; waiting for physical yaw settle before drive")
            return 0.0, 0.0

        if self.phase == "DETOUR_DRIVE":
            self._update_detour_distance(x, y)
            if probe_detected or obstacle_detected:
                self._handle_trial_redetection(
                    x, y, yaw,
                    hazard_source=obstacle_source if obstacle_detected else "crevasse ray",
                )
        elif self.phase == "GOAL" and (probe_detected or obstacle_detected):
            self._begin_initial_trial(
                x, y, yaw,
                hazard_source=obstacle_source if obstacle_detected else "crevasse ray",
            )

        if self.phase == "EMERGENCY_BRAKE":
            self._brake_remaining_s -= dt
            self._linear = 0.0
            self._angular = 0.0
            if self._brake_remaining_s <= 0.0:
                # Keep this a timed brake only.  Requiring a measured speed or
                # yaw threshold here created a deadlock at the first crevasse:
                # contact noise could keep the FSM "not settled" forever.
                # The sequencer now proceeds directly to the measured 5 m
                # reverse, exactly as the simple avoidance procedure states.
                self._backoff_heading = yaw
                self._backoff_start = (x, y)
                self.phase = "REVERSE_5M"
                self._announce("brake interval complete; reversing 5 m")
            return 0.0, 0.0

        if self.phase == "REVERSE_5M":
            return self._backoff_command(x, y, yaw, dt)

        if self.phase == "ALIGN_TRIAL":
            if self._heading_reached(self._planned_bypass_heading, yaw):
                # The turn primitive has reached its IMU angle, but the
                # chassis may still have physical yaw.  The next drive phase
                # is gated on the measured yaw-rate below.
                self.phase = "DETOUR_DRIVE"
                self._begin_post_pivot_settle()
                self._reset_fixed_pivot()
                self._detour_distance_m = 0.0
                self._last_detour_position = (x, y)
                self._target = (
                    x + math.cos(self._planned_bypass_heading) * self.route.goal_reacquire_distance_m,
                    y + math.sin(self._planned_bypass_heading) * self.route.goal_reacquire_distance_m,
                )
                self._announce(
                    f"trial turn complete; driving {self.route.goal_reacquire_distance_m:.1f} m before destination-heading check"
                )
                return 0.0, 0.0
            return self._heading_command(self._planned_bypass_heading, yaw, dt)

        if self.phase == "DETOUR_DRIVE":
            if self._detour_distance_m >= self.route.goal_reacquire_distance_m:
                self.phase = "CHECK_GOAL_ALIGN"
                self._reset_fixed_pivot()
                self._target = (self.route.goal_x, self.route.goal_y)
                self._announce("trial interval clear; stopping to check destination heading before resuming")
                return self._smoothed_twist(0.0, 0.0, dt)
            return self._drive_heading_command(
                self._planned_bypass_heading, yaw, dt, self.route.bypass_speed_mps
            )

        if self.phase == "CHECK_GOAL_ALIGN":
            goal_heading = math.atan2(self.route.goal_y - y, self.route.goal_x - x)
            if self._heading_reached(goal_heading, yaw):
                pivot_completed = self._pivot_start_yaw is not None
                self.phase = "CHECK_GOAL_SAMPLE"
                self._reset_fixed_pivot()
                if pivot_completed:
                    self._begin_post_pivot_settle()
                self._goal_check_safe_samples = 0
                self._goal_check_last_sample_id = probe_forward_sample_id
                self._announce("destination heading aligned; collecting fresh stationary ray samples")
                return 0.0, 0.0
            return self._heading_command(goal_heading, yaw, dt)

        if self.phase == "CHECK_GOAL_SAMPLE":
            if probe_detected or obstacle_detected:
                self.phase = "ALIGN_TRIAL"
                self._reset_fixed_pivot()
                self._announce("destination heading still blocked; continuing the bypass heading")
                return self._smoothed_twist(0.0, 0.0, dt)
            if probe_forward_sample_id > self._goal_check_last_sample_id:
                self._goal_check_last_sample_id = probe_forward_sample_id
                self._goal_check_safe_samples += 1
            if self._goal_check_safe_samples >= self.route.goal_heading_clear_samples:
                self.phase = "GOAL"
                self._target = (self.route.goal_x, self.route.goal_y)
                self._announce("destination heading verified clear; resuming goal drive")
            return self._smoothed_twist(0.0, 0.0, dt)

        if self.phase == "GOAL":
            return self._goal_command(x, y, yaw, dt)
        raise RuntimeError(f"Unknown long-run avoidance phase: {self.phase}")
