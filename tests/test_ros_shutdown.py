from pathlib import Path


def test_ros_helper_nodes_handle_external_shutdown_without_double_shutdown():
    for script_path in (
        "scripts/wheel_status_rviz.py",
        "scripts/static_sensor_tf.py",
        "scripts/crevasse_detector.py",
    ):
        source = Path(script_path).read_text()
        assert "ExternalShutdownException" in source
        assert "except (KeyboardInterrupt, ExternalShutdownException):" in source
        assert "if rclpy.ok():" in source
