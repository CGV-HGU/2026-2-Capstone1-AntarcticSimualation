"""Pure WASD, stable command shaping, and differential-drive calculations."""

from dataclasses import dataclass
import math
from typing import Literal


def keyboard_input_name(event_input) -> str:
    """Return a normalized key name for both Isaac Sim 5.1 input variants."""
    value = event_input if isinstance(event_input, str) else event_input.name
    return value.upper()


def twist_from_keys(
    pressed: frozenset[str], linear_speed: float, angular_speed: float
) -> tuple[float, float]:
    """Convert pressed WASD keys to linear and angular chassis velocity."""
    linear = linear_speed * (int("W" in pressed) - int("S" in pressed))
    angular = angular_speed * (int("A" in pressed) - int("D" in pressed))
    return linear, angular


DriveSource = Literal["manual", "cmd_vel", "stopped"]


@dataclass(frozen=True)
class ExclusiveDriveSelection:
    """One, and only one, chassis command selected for the current frame."""

    source: DriveSource
    linear: float
    angular: float


@dataclass
class ExclusiveDriveArbiter:
    """Select manual input or a fresh ROS Twist without ever blending them.

    A held manual key has priority.  Otherwise the most recent ROS command is
    valid only for ``cmd_vel_timeout`` seconds.  With neither source active,
    an explicit zero command is returned so loss of the ROS publisher cannot
    leave the rover driving on a stale target.
    """

    cmd_vel_timeout: float = 0.5
    _ros_linear: float = 0.0
    _ros_angular: float = 0.0
    _ros_received_at: float | None = None

    def __post_init__(self) -> None:
        if self.cmd_vel_timeout <= 0.0:
            raise ValueError("cmd_vel_timeout must be positive")

    def receive_cmd_vel(self, linear: float, angular: float, received_at: float) -> None:
        if not all(math.isfinite(value) for value in (linear, angular, received_at)):
            raise ValueError("cmd_vel values and timestamp must be finite")
        self._ros_linear = linear
        self._ros_angular = angular
        self._ros_received_at = received_at

    def clear_cmd_vel(self) -> None:
        self._ros_linear = 0.0
        self._ros_angular = 0.0
        self._ros_received_at = None

    def select(
        self,
        *,
        pressed: frozenset[str],
        now: float,
        manual_linear_speed: float,
        manual_angular_speed: float,
    ) -> ExclusiveDriveSelection:
        if pressed:
            linear, angular = twist_from_keys(
                pressed, manual_linear_speed, manual_angular_speed
            )
            return ExclusiveDriveSelection("manual", linear, angular)
        if (
            self._ros_received_at is not None
            and 0.0 <= now - self._ros_received_at <= self.cmd_vel_timeout
        ):
            return ExclusiveDriveSelection(
                "cmd_vel",
                max(-manual_linear_speed, min(manual_linear_speed, self._ros_linear)),
                max(-manual_angular_speed, min(manual_angular_speed, self._ros_angular)),
            )
        return ExclusiveDriveSelection("stopped", 0.0, 0.0)


def _move_toward(current: float, target: float, maximum_delta: float) -> float:
    """Move one scalar toward a target without exceeding the rate limit."""
    if maximum_delta < 0:
        raise ValueError("maximum_delta must be non-negative")
    return current + max(-maximum_delta, min(target - current, maximum_delta))


@dataclass
class StableDriveCommand:
    """Rate-limit manual driving and reduce yaw authority at high speed.

    The fixed step is the Isaac physics step.  Keeping this state independent
    of Isaac APIs makes the rollover protection deterministic and testable.
    """

    linear_velocity: float = 0.0
    angular_velocity: float = 0.0

    def update(
        self,
        *,
        pressed: frozenset[str],
        max_linear_speed: float,
        low_speed_angular_speed: float,
        high_speed_angular_speed: float,
        linear_acceleration: float,
        braking_acceleration: float,
        angular_acceleration: float,
        dt: float,
        turn_in_place_angular_speed: float = 0.0,
        turn_in_place_entry_speed: float = 0.0,
        immediate_brake_on_stop: bool = False,
    ) -> tuple[float, float]:
        requested_linear, requested_angular = twist_from_keys(
            pressed, max_linear_speed, low_speed_angular_speed
        )
        return self.update_twist(
            requested_linear=requested_linear,
            requested_angular=requested_angular,
            max_linear_speed=max_linear_speed,
            low_speed_angular_speed=low_speed_angular_speed,
            high_speed_angular_speed=high_speed_angular_speed,
            linear_acceleration=linear_acceleration,
            braking_acceleration=braking_acceleration,
            angular_acceleration=angular_acceleration,
            dt=dt,
            turn_in_place_angular_speed=turn_in_place_angular_speed,
            turn_in_place_entry_speed=turn_in_place_entry_speed,
            immediate_brake_on_stop=immediate_brake_on_stop,
        )

    def update_twist(
        self,
        *,
        requested_linear: float,
        requested_angular: float,
        max_linear_speed: float,
        low_speed_angular_speed: float,
        high_speed_angular_speed: float,
        linear_acceleration: float,
        braking_acceleration: float,
        angular_acceleration: float,
        dt: float,
        turn_in_place_angular_speed: float = 0.0,
        turn_in_place_entry_speed: float = 0.0,
        immediate_brake_on_stop: bool = False,
    ) -> tuple[float, float]:
        """Smooth a requested twist and gate large turns through a stop.

        A skid-steer vehicle scrubs all tyres laterally during a turn.  This
        policy prevents a large steering request from being combined with
        forward motion; it first brakes, then pivots, then lets the caller
        command forward travel after the heading error has been cleared.
        """
        if dt <= 0:
            raise ValueError("dt must be positive")
        if max_linear_speed <= 0 or linear_acceleration <= 0 or braking_acceleration <= 0:
            raise ValueError("linear speed and accelerations must be positive")
        if not 0 < high_speed_angular_speed <= low_speed_angular_speed:
            raise ValueError("angular speed limits must be positive and ordered")
        if angular_acceleration <= 0:
            raise ValueError("angular acceleration must be positive")
        if turn_in_place_angular_speed < 0 or turn_in_place_entry_speed < 0:
            raise ValueError("turn-in-place thresholds must be non-negative")
        turn_requested = (
            turn_in_place_angular_speed > 0.0
            and abs(requested_angular) >= turn_in_place_angular_speed
        )
        # Do not reintroduce forward wheel targets while a preceding pivot is
        # still spinning the chassis.  This is particularly important for a
        # skid-steer rover on snow: even a short overlap produces lateral
        # scrub and can become a long visible slide on a slope.
        settling_after_turn = (
            requested_linear != 0.0
            and turn_in_place_angular_speed > 0.0
            and abs(self.angular_velocity) >= turn_in_place_angular_speed
        )
        reversing = requested_linear * self.linear_velocity < 0.0
        stopping = requested_linear == 0.0 and requested_angular == 0.0
        stop_for_turn = False
        if turn_requested or settling_after_turn:
            requested_linear = 0.0
            # Do not begin pivoting until forward motion has actually decayed.
            stop_for_turn = abs(self.linear_velocity) > turn_in_place_entry_speed
            if stop_for_turn:
                requested_angular = 0.0
            elif settling_after_turn:
                requested_angular = 0.0
        if immediate_brake_on_stop and (stopping or reversing or stop_for_turn):
            # This bypasses the command ramp for one frame, so a stop request
            # immediately reaches the wheel drives.  The finite drive torque
            # still determines the physical braking distance.
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0
            if reversing or stop_for_turn:
                requested_linear = 0.0
                requested_angular = 0.0
        # Brake more firmly when releasing or reversing than when accelerating.
        is_braking = (
            requested_linear == 0.0
            or requested_linear * self.linear_velocity < 0.0
            or abs(requested_linear) < abs(self.linear_velocity)
        )
        linear_limit = (braking_acceleration if is_braking else linear_acceleration) * dt
        self.linear_velocity = _move_toward(
            self.linear_velocity, requested_linear, linear_limit
        )

        speed_fraction = min(1.0, abs(self.linear_velocity) / max_linear_speed)
        allowed_angular_speed = low_speed_angular_speed + (
            high_speed_angular_speed - low_speed_angular_speed
        ) * speed_fraction
        # Preserve the requested sign and use speed-sensitive yaw authority.
        requested_angular = max(
            -allowed_angular_speed,
            min(allowed_angular_speed, requested_angular),
        )
        self.angular_velocity = _move_toward(
            self.angular_velocity, requested_angular, angular_acceleration * dt
        )
        return self.linear_velocity, self.angular_velocity


def wheel_angular_velocities(
    linear_velocity: float,
    angular_velocity: float,
    wheel_radius: float,
    track_width: float,
) -> tuple[float, float]:
    """Convert chassis twist to left and right wheel speeds in radians/second."""
    if wheel_radius <= 0 or track_width <= 0:
        raise ValueError("wheel radius and track width must be positive")
    half_track = track_width / 2.0
    left = (linear_velocity - angular_velocity * half_track) / wheel_radius
    right = (linear_velocity + angular_velocity * half_track) / wheel_radius
    return left, right
