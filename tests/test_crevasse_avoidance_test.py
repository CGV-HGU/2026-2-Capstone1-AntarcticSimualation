import math

import pytest

from scripts.crevasse_avoidance_test import (
    CrevasseAvoidanceTestController,
    CrevasseFallDetector,
    LongRunRaycastAvoidanceController,
    LongRunRoute,
    TestRoute,
    ray_bundle_is_dangerous,
    yaw_from_wxyz,
)


def test_quaternion_yaw_uses_isaac_scalar_first_order():
    half = math.sqrt(0.5)
    assert yaw_from_wxyz((half, 0.0, 0.0, half)) == pytest.approx(math.pi / 2.0)


def test_ray_bundle_requires_two_distance_jumps_but_keeps_no_return_as_immediate_danger():
    baselines = [2.0, 2.0, 2.0]
    assert not ray_bundle_is_dangerous(
        [3.2, 2.0, 2.0], baselines, max_distance_m=8.0, jump_threshold_m=0.9
    )
    assert ray_bundle_is_dangerous(
        [3.2, 3.1, 2.0], baselines, max_distance_m=8.0, jump_threshold_m=0.9
    )
    assert ray_bundle_is_dangerous(
        [2.0, 8.0, 2.0], baselines, max_distance_m=8.0, jump_threshold_m=0.9
    )


def test_outer_wheel_guard_ray_can_stop_for_a_single_edge_drop():
    distances = [3.1, 2.0, 2.0, 2.0, 2.0]
    baselines = [2.0] * 5
    assert not ray_bundle_is_dangerous(
        distances, baselines, max_distance_m=15.0, jump_threshold_m=0.9
    )
    assert ray_bundle_is_dangerous(
        distances, baselines, max_distance_m=15.0, jump_threshold_m=0.9,
        outer_guard_indices=(0, 4),
    )
    # A gradual downhill lengthening must not repeatedly re-trigger the
    # outer-wheel guard.  The same ray still stops the rover when it jumps
    # by the configured amount between two consecutive forward samples.
    assert not ray_bundle_is_dangerous(
        distances, baselines, max_distance_m=15.0, jump_threshold_m=0.9,
        outer_guard_indices=(0, 4),
        previous_distances=[2.85, 2.0, 2.0, 2.0, 2.0],
        outer_guard_step_threshold_m=0.30,
    )
    assert ray_bundle_is_dangerous(
        distances, baselines, max_distance_m=15.0, jump_threshold_m=0.9,
        outer_guard_indices=(0, 4),
        previous_distances=[2.70, 2.0, 2.0, 2.0, 2.0],
        outer_guard_step_threshold_m=0.30,
    )


def test_candidate_immediately_releases_to_the_east_side_without_scan():
    route = TestRoute()
    controller = CrevasseAvoidanceTestController(route)

    linear, angular = controller.update(
        x=2950.0,
        y=210.0,
        yaw=math.pi / 2.0,
        probe_detected=True,
        probe_scanning=True,
        probe_scan_confirmed=None,
        dt=1.0 / 60.0,
    )
    assert controller.phase == "BYPASS_SIDE"
    assert controller.target[0] == pytest.approx(3010.0)
    assert controller.target[1] == pytest.approx(210.0)


def test_bypass_route_returns_to_goal_after_safe_forward_passage():
    route = TestRoute()
    controller = CrevasseAvoidanceTestController(route)
    controller._event_pose = (2950.0, 210.0, math.pi / 2.0)
    controller._set_detour_targets()

    controller.update(
        x=3010.0,
        y=210.0,
        yaw=0.0,
        probe_detected=False,
        probe_scanning=False,
        probe_scan_confirmed=True,
        dt=1.0 / 60.0,
    )
    assert controller.phase == "BYPASS_FORWARD"
    assert controller.target == pytest.approx((3010.0, 380.0))

    controller.update(
        x=3010.0,
        y=380.0,
        yaw=math.pi / 2.0,
        probe_detected=False,
        probe_scanning=False,
        probe_scan_confirmed=True,
        dt=1.0 / 60.0,
    )
    assert controller.phase == "GOAL"
    assert controller.target == pytest.approx((2950.0, 430.0))


def test_fall_detector_requires_rapid_drop_and_downward_velocity():
    detector = CrevasseFallDetector()
    assert not detector.update(z_m=100.0, vertical_speed_mps=0.0, dt=0.1)
    # A steep but ordinary terrain descent is not a crevasse fall.
    assert not detector.update(z_m=97.8, vertical_speed_mps=-1.6, dt=0.8)
    assert not detector.update(z_m=96.9, vertical_speed_mps=-1.7, dt=0.4)
    # A rapid 3 m loss of support is still recorded and terminates safely.
    assert detector.update(z_m=93.5, vertical_speed_mps=-3.4, dt=0.2)


def test_long_route_is_exactly_ten_km_and_stays_inside_the_map():
    route = LongRunRoute()
    assert math.dist((route.start_x, route.start_y), (route.goal_x, route.goal_y)) == pytest.approx(10_000.0)
    assert all(0.0 < value < 10_000.0 for value in (route.start_x, route.start_y, route.goal_x, route.goal_y))


def test_long_controller_uses_the_final_goal_not_map_waypoints():
    route = LongRunRoute(
        start_x=0.0, start_y=0.0, goal_x=20.0, goal_y=0.0,
        waypoints=((10.0, 0.0), (20.0, 0.0)), arrival_radius_m=1.0,
    )
    controller = LongRunRaycastAvoidanceController(route)
    assert controller.target == pytest.approx((20.0, 0.0))
    controller.update(
        x=20.0, y=0.0, yaw=0.0, probe_detected=False, probe_scanning=False,
        probe_scan_confirmed=None, dt=1.0 / 60.0,
    )
    assert controller.complete


def test_goal_drive_tolerates_small_terrain_yaw_before_requesting_a_pivot():
    route = LongRunRoute(
        goal_x=100.0,
        goal_y=0.0,
        goal_drive_heading_tolerance_degrees=8.0,
        scan_heading_tolerance_degrees=2.0,
    )
    controller = LongRunRaycastAvoidanceController(route)
    linear, angular = controller.update(
        x=0.0, y=0.0, yaw=math.radians(5.0), probe_detected=False,
        probe_scanning=False, probe_scan_confirmed=None, dt=1.0,
    )
    assert linear > 0.0
    assert angular == pytest.approx(0.0)
    # A genuinely large departure still uses the existing stop-and-pivot
    # primitive; only the ordinary grade-induced 2--5 degree wobble is kept
    # in forward drive.
    linear, angular = controller.update(
        x=0.0, y=0.0, yaw=math.radians(9.0), probe_detected=False,
        probe_scanning=False, probe_scan_confirmed=None, dt=1.0,
    )
    assert linear == pytest.approx(0.0)
    assert angular < 0.0


def test_goal_drive_waits_for_measured_yaw_to_settle_after_a_pivot():
    """A finished pivot must not overlap residual physical yaw with drive."""
    route = LongRunRoute(
        goal_x=100.0,
        goal_y=0.0,
        goal_drive_heading_tolerance_degrees=8.0,
        scan_heading_tolerance_degrees=2.0,
        post_pivot_settle_yaw_rate_degrees_per_s=1.5,
        post_pivot_settle_seconds=0.2,
    )
    controller = LongRunRaycastAvoidanceController(route)
    # Start a fixed clockwise pivot for a 10 degree goal-heading departure.
    linear, angular = controller.update(
        x=0.0, y=0.0, yaw=math.radians(10.0), probe_detected=False,
        probe_scanning=False, probe_scan_confirmed=None, angular_speed_rps=0.0, dt=1.0,
    )
    assert linear == pytest.approx(0.0)
    assert angular < 0.0
    # IMU reports the requested yaw reached, but the body is still rotating.
    linear, angular = controller.update(
        x=0.0, y=0.0, yaw=math.radians(1.0), probe_detected=False,
        probe_scanning=False, probe_scan_confirmed=None,
        angular_speed_rps=math.radians(8.0), dt=0.1,
    )
    assert (linear, angular) == pytest.approx((0.0, 0.0))
    assert controller.stationary_hold_active
    # The hold remains until the yaw rate has stayed below the physical
    # threshold for the configured interval.
    linear, angular = controller.update(
        x=0.0, y=0.0, yaw=math.radians(1.0), probe_detected=False,
        probe_scanning=False, probe_scan_confirmed=None,
        angular_speed_rps=0.0, dt=0.1,
    )
    assert (linear, angular) == pytest.approx((0.0, 0.0))
    linear, angular = controller.update(
        x=0.0, y=0.0, yaw=math.radians(1.0), probe_detected=False,
        probe_scanning=False, probe_scan_confirmed=None,
        angular_speed_rps=0.0, dt=0.1,
    )
    assert linear > 0.0
    assert angular == pytest.approx(0.0)


def test_long_controller_reverses_five_metres_then_starts_left_30_degree_trial():
    controller = LongRunRaycastAvoidanceController(
        LongRunRoute(goal_x=1000.0, goal_y=500.0)
    )
    controller.update(
        x=500.0, y=500.0, yaw=0.0, probe_detected=True, probe_scanning=True,
        probe_scan_confirmed=None, dt=1.0 / 60.0,
    )
    assert controller.phase == "EMERGENCY_BRAKE"
    assert controller.emergency_brake_active
    # A hard brake settles before the 5 m retreat; there is no left/right
    # survey and no sensor fan scan.
    controller.update(
        x=500.0, y=500.0, yaw=0.0, probe_detected=False, probe_scanning=False,
        probe_scan_confirmed=None, probe_forward_sample_id=1, linear_speed_mps=0.0, dt=0.5,
    )
    assert controller.phase == "REVERSE_5M"
    linear, angular = controller.update(
        x=500.0, y=500.0, yaw=0.0, probe_detected=False, probe_scanning=False,
        probe_scan_confirmed=None, dt=1.0 / 60.0,
    )
    assert linear < 0.0
    assert angular == pytest.approx(0.0)
    controller.update(
        x=495.0, y=500.0, yaw=0.0, probe_detected=False, probe_scanning=False,
        probe_scan_confirmed=None, dt=1.0 / 60.0,
    )
    assert controller.phase == "ALIGN_TRIAL"
    controller.update(
        x=495.0, y=500.0, yaw=math.radians(30.0), probe_detected=False, probe_scanning=False,
        probe_scan_confirmed=None, angular_speed_rps=0.0, linear_speed_mps=0.0, dt=1.0 / 60.0,
    )
    assert controller.phase == "DETOUR_DRIVE"
    assert controller.rotation_scan_active is False


def test_timed_brake_does_not_wait_forever_for_a_physics_settle_gate():
    controller = LongRunRaycastAvoidanceController(LongRunRoute())
    controller.update(
        x=0.0, y=0.0, yaw=0.0, probe_detected=True, probe_scanning=False,
        probe_scan_confirmed=None, dt=0.1,
    )
    controller.update(
        x=0.0, y=0.0, yaw=0.0, probe_detected=False, probe_scanning=False,
        probe_scan_confirmed=None, linear_speed_mps=2.0, angular_speed_rps=1.0,
        dt=0.5,
    )
    assert controller.phase == "REVERSE_5M"


def test_trial_pivot_is_fixed_rate_and_does_not_depend_on_a_settle_gate():
    route = LongRunRoute(
        pivot_max_angular_speed_degrees=12.0,
        pivot_angular_acceleration_degrees_per_s2=18.0,
    )
    controller = LongRunRaycastAvoidanceController(route)
    controller.phase = "ALIGN_TRIAL"
    controller._planned_bypass_heading = math.radians(30.0)
    # The minimal sequencer intentionally does not wait for a separate
    # physics-settle FSM state.  It starts the fixed turn primitive directly.
    linear, angular = controller.update(
        x=0.0, y=0.0, yaw=0.0, probe_detected=False, probe_scanning=False,
        probe_scan_confirmed=None, linear_speed_mps=0.2, angular_speed_rps=0.0,
        dt=0.1,
    )
    assert linear == pytest.approx(0.0)
    assert 0.0 < angular <= math.radians(12.0)
    # The rate remains bounded by the dedicated route parameters rather than
    # the much larger generic drive turn limit.
    linear, angular = controller.update(
        x=0.0, y=0.0, yaw=0.0, probe_detected=False, probe_scanning=False,
        probe_scan_confirmed=None, linear_speed_mps=0.0, angular_speed_rps=0.0,
        dt=1.0,
    )
    assert linear == pytest.approx(0.0)
    assert 0.0 < angular <= math.radians(12.0)


def test_trial_pivot_keeps_one_fixed_wheel_turn_rate_until_imu_angle_is_reached():
    controller = LongRunRaycastAvoidanceController(LongRunRoute())
    controller.phase = "ALIGN_TRIAL"
    controller._planned_bypass_heading = math.radians(30.0)
    _, first_rate = controller.update(
        x=0.0, y=0.0, yaw=0.0, probe_detected=False, probe_scanning=False,
        probe_scan_confirmed=None, linear_speed_mps=0.0, angular_speed_rps=0.0,
        dt=1.0,
    )
    # At 25 degrees there are only 5 degrees remaining, but the primitive
    # must still issue its original fixed left/right wheel command instead of
    # weakening proportional to the remaining yaw error.
    _, late_rate = controller.update(
        x=0.0, y=0.0, yaw=math.radians(25.0), probe_detected=False,
        probe_scanning=False, probe_scan_confirmed=None, linear_speed_mps=0.0,
        angular_speed_rps=0.0, dt=0.1,
    )
    assert late_rate == pytest.approx(first_rate)
    _, stopped_rate = controller.update(
        x=0.0, y=0.0, yaw=math.radians(30.0), probe_detected=False,
        probe_scanning=False, probe_scan_confirmed=None, linear_speed_mps=0.0,
        angular_speed_rps=0.0, dt=0.1,
    )
    assert stopped_rate == pytest.approx(0.0)


def test_redetection_before_four_point_five_metres_switches_to_opposite_60_degree_trial():
    controller = LongRunRaycastAvoidanceController(
        LongRunRoute(rapid_redetection_distance_m=4.5)
    )
    controller.phase = "DETOUR_DRIVE"
    controller._trial_reference_heading = 0.0
    controller._trial_side = 1.0
    controller._planned_bypass_heading = math.radians(30.0)
    controller._last_detour_position = (0.0, 0.0)
    controller.update(
        x=4.0, y=0.0, yaw=math.radians(30.0), probe_detected=True,
        probe_scanning=False, probe_scan_confirmed=None, dt=0.2,
    )
    assert controller.phase == "EMERGENCY_BRAKE"
    assert controller._detour_distance_m == pytest.approx(0.0)
    assert controller._trial_side == -1.0
    assert controller._planned_bypass_heading == pytest.approx(math.radians(-30.0))
    assert controller._opposite_trial_used


def test_redetection_after_four_point_five_metres_is_a_new_normal_cycle():
    controller = LongRunRaycastAvoidanceController(
        LongRunRoute(rapid_redetection_distance_m=4.5)
    )
    controller.phase = "DETOUR_DRIVE"
    controller._planned_bypass_heading = math.radians(30.0)
    controller._last_detour_position = (0.0, 0.0)
    controller.update(
        x=5.8, y=0.0, yaw=math.radians(30.0), probe_detected=True,
        probe_scanning=False, probe_scan_confirmed=None, dt=0.2,
    )
    assert controller.phase == "EMERGENCY_BRAKE"
    assert controller._trial_side == 1.0
    assert controller._planned_bypass_heading == pytest.approx(
        math.radians(60.0)
    )


def test_clear_trial_interval_checks_goal_heading_before_resuming():
    controller = LongRunRaycastAvoidanceController(
        LongRunRoute(
            goal_x=100.0,
            goal_y=0.0,
            goal_reacquire_distance_m=15.0,
            goal_heading_clear_samples=3,
        )
    )
    controller.phase = "DETOUR_DRIVE"
    controller._planned_bypass_heading = math.radians(30.0)
    controller._last_detour_position = (0.0, 0.0)
    controller.update(
        x=15.1, y=0.0, yaw=math.radians(30.0), probe_detected=False,
        probe_scanning=False, probe_scan_confirmed=None, dt=0.2,
    )
    assert controller.phase == "CHECK_GOAL_ALIGN"
    controller.update(
        x=15.1, y=0.0, yaw=0.0, probe_detected=False,
        probe_scanning=False, probe_scan_confirmed=None, probe_forward_sample_id=1, dt=0.2,
    )
    assert controller.phase == "CHECK_GOAL_SAMPLE"
    for sample_id in (2, 3, 4):
        controller.update(
            x=15.1, y=0.0, yaw=0.0, probe_detected=False,
            probe_scanning=False, probe_scan_confirmed=None,
            probe_forward_sample_id=sample_id, dt=0.2,
        )
    assert controller.phase == "GOAL"


def test_blocked_goal_heading_returns_to_bypass_without_forward_motion():
    controller = LongRunRaycastAvoidanceController(LongRunRoute(goal_x=100.0, goal_y=0.0))
    controller.phase = "CHECK_GOAL_SAMPLE"
    controller._planned_bypass_heading = math.radians(30.0)
    linear, angular = controller.update(
        x=0.0, y=0.0, yaw=0.0, probe_detected=True,
        probe_scanning=False, probe_scan_confirmed=None, dt=0.2,
    )
    assert controller.phase == "ALIGN_TRIAL"
    assert linear == pytest.approx(0.0)
    assert angular == pytest.approx(0.0)
