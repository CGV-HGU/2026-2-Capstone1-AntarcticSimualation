import math

import pytest

from scripts.differential_drive import (
    StableDriveCommand,
    keyboard_input_name,
    twist_from_keys,
    wheel_angular_velocities,
)


def test_keyboard_input_name_accepts_isaac_51_string():
    assert keyboard_input_name("UP") == "UP"


def test_keyboard_input_name_accepts_named_input_object():
    class Input:
        name = "W"

    assert keyboard_input_name(Input()) == "W"


@pytest.mark.parametrize(
    "keys, expected",
    [
        (frozenset(), (0.0, 0.0)),
        (frozenset({"W"}), (1.0, 0.0)),
        (frozenset({"S"}), (-1.0, 0.0)),
        (frozenset({"A"}), (0.0, math.pi / 4)),
        (frozenset({"D"}), (0.0, -math.pi / 4)),
        (frozenset({"W", "A"}), (1.0, math.pi / 4)),
        (frozenset({"W", "S"}), (0.0, 0.0)),
        (frozenset({"A", "D"}), (0.0, 0.0)),
    ],
)
def test_wasd_maps_to_twist(keys, expected):
    assert twist_from_keys(keys, 1.0, math.pi / 4) == pytest.approx(expected)


def test_straight_drive_has_equal_wheel_speeds():
    assert wheel_angular_velocities(1.0, 0.0, 0.05, 0.2) == pytest.approx(
        (20.0, 20.0)
    )


def test_in_place_left_turn_has_opposite_wheel_speeds():
    assert wheel_angular_velocities(0.0, 1.0, 0.05, 0.2) == pytest.approx(
        (-2.0, 2.0)
    )


def test_combined_motion_uses_differential_drive_equations():
    assert wheel_angular_velocities(1.0, 0.5, 0.05, 0.2) == pytest.approx(
        (19.0, 21.0)
    )


def test_stable_drive_ramps_speed_and_limits_high_speed_turning():
    command = StableDriveCommand()
    linear, angular = command.update(
        pressed=frozenset({"W", "A"}),
        max_linear_speed=5.0,
        low_speed_angular_speed=2.0,
        high_speed_angular_speed=0.5,
        linear_acceleration=2.5,
        braking_acceleration=5.0,
        angular_acceleration=3.0,
        dt=0.2,
    )
    assert (linear, angular) == pytest.approx((0.5, 0.6))

    for _ in range(20):
        linear, angular = command.update(
            pressed=frozenset({"W", "A"}),
            max_linear_speed=5.0,
            low_speed_angular_speed=2.0,
            high_speed_angular_speed=0.5,
            linear_acceleration=2.5,
            braking_acceleration=5.0,
            angular_acceleration=3.0,
            dt=0.2,
        )
    assert linear == pytest.approx(5.0)
    assert angular == pytest.approx(0.5)


def test_large_turn_request_brakes_before_starting_skid_steer_pivot():
    command = StableDriveCommand(linear_velocity=1.0)
    values = dict(
        max_linear_speed=4.0,
        low_speed_angular_speed=0.6,
        high_speed_angular_speed=0.4,
        linear_acceleration=1.0,
        braking_acceleration=2.0,
        angular_acceleration=1.0,
        dt=0.1,
        turn_in_place_angular_speed=0.14,
        turn_in_place_entry_speed=0.15,
    )
    linear, angular = command.update(pressed=frozenset({"W", "A"}), **values)
    assert (linear, angular) == pytest.approx((0.8, 0.0))
    for _ in range(5):
        linear, angular = command.update(pressed=frozenset({"W", "A"}), **values)
    assert linear == pytest.approx(0.0)
    assert angular > 0.0


def test_immediate_brake_sends_zero_wheel_command_before_large_turn():
    command = StableDriveCommand(linear_velocity=3.0, angular_velocity=0.2)
    values = dict(
        max_linear_speed=4.0,
        low_speed_angular_speed=0.6,
        high_speed_angular_speed=0.4,
        linear_acceleration=1.8,
        braking_acceleration=2.5,
        angular_acceleration=1.0,
        dt=1.0 / 60.0,
        turn_in_place_angular_speed=0.14,
        turn_in_place_entry_speed=0.15,
        immediate_brake_on_stop=True,
    )
    linear, angular = command.update(pressed=frozenset({"W", "A"}), **values)
    assert (linear, angular) == pytest.approx((0.0, 0.0))
    _, angular = command.update(pressed=frozenset({"W", "A"}), **values)
    assert angular > 0.0


def test_forward_drive_waits_for_residual_pivot_to_decay():
    command = StableDriveCommand(angular_velocity=0.4)
    linear, angular = command.update_twist(
        requested_linear=2.0,
        requested_angular=0.0,
        max_linear_speed=4.0,
        low_speed_angular_speed=0.6,
        high_speed_angular_speed=0.4,
        linear_acceleration=1.8,
        braking_acceleration=2.5,
        angular_acceleration=1.0,
        dt=0.1,
        turn_in_place_angular_speed=0.1,
        turn_in_place_entry_speed=0.15,
    )
    assert linear == pytest.approx(0.0)
    assert angular < 0.4


def test_stable_drive_brakes_more_rapidly_than_it_accelerates():
    command = StableDriveCommand(linear_velocity=2.0)
    linear, _ = command.update(
        pressed=frozenset(),
        max_linear_speed=5.0,
        low_speed_angular_speed=2.0,
        high_speed_angular_speed=0.5,
        linear_acceleration=2.5,
        braking_acceleration=5.0,
        angular_acceleration=3.0,
        dt=0.2,
    )
    assert linear == pytest.approx(1.0)


@pytest.mark.parametrize("radius, track", [(0.0, 0.2), (0.05, 0.0)])
def test_non_positive_wheel_dimensions_are_rejected(radius, track):
    with pytest.raises(ValueError, match="positive"):
        wheel_angular_velocities(1.0, 0.0, radius, track)
