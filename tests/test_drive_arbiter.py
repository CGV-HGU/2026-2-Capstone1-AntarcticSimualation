import pytest

from scripts.differential_drive import ExclusiveDriveArbiter


def test_fresh_cmd_vel_is_selected_when_manual_is_idle():
    arbiter = ExclusiveDriveArbiter(cmd_vel_timeout=0.5)
    arbiter.receive_cmd_vel(1.25, -0.2, received_at=10.0)

    selected = arbiter.select(
        pressed=frozenset(),
        now=10.25,
        manual_linear_speed=4.0,
        manual_angular_speed=0.6,
    )

    assert (selected.source, selected.linear, selected.angular) == (
        "cmd_vel", 1.25, -0.2
    )


def test_manual_input_exclusively_overrides_fresh_cmd_vel():
    arbiter = ExclusiveDriveArbiter(cmd_vel_timeout=0.5)
    arbiter.receive_cmd_vel(-2.0, -0.3, received_at=10.0)

    selected = arbiter.select(
        pressed=frozenset({"W", "A"}),
        now=10.1,
        manual_linear_speed=4.0,
        manual_angular_speed=0.6,
    )

    assert selected.source == "manual"
    assert selected.linear == pytest.approx(4.0)
    assert selected.angular == pytest.approx(0.6)


def test_stale_cmd_vel_fails_safe_to_stop():
    arbiter = ExclusiveDriveArbiter(cmd_vel_timeout=0.5)
    arbiter.receive_cmd_vel(3.0, 0.4, received_at=10.0)

    selected = arbiter.select(
        pressed=frozenset(),
        now=10.501,
        manual_linear_speed=4.0,
        manual_angular_speed=0.6,
    )

    assert (selected.source, selected.linear, selected.angular) == (
        "stopped", 0.0, 0.0
    )


def test_zero_cmd_vel_remains_an_active_ros_command_until_timeout():
    arbiter = ExclusiveDriveArbiter(cmd_vel_timeout=0.5)
    arbiter.receive_cmd_vel(0.0, 0.0, received_at=10.0)

    selected = arbiter.select(
        pressed=frozenset(),
        now=10.5,
        manual_linear_speed=4.0,
        manual_angular_speed=0.6,
    )

    assert selected.source == "cmd_vel"


def test_cmd_vel_is_clamped_to_the_warthog_safety_envelope():
    arbiter = ExclusiveDriveArbiter(cmd_vel_timeout=0.5)
    arbiter.receive_cmd_vel(100.0, -100.0, received_at=10.0)

    selected = arbiter.select(
        pressed=frozenset(),
        now=10.1,
        manual_linear_speed=4.0,
        manual_angular_speed=0.6,
    )

    assert (selected.linear, selected.angular) == (4.0, -0.6)
