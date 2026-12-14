import os
import subprocess
from pathlib import Path


LAUNCHER = Path("scripts/run_rgb_camera.sh")


def test_launcher_rejects_missing_isaac_root():
    env = os.environ.copy()
    env.pop("ISAAC_SIM_ROOT", None)
    result = subprocess.run(
        ["bash", str(LAUNCHER)], env=env, text=True, capture_output=True
    )
    assert result.returncode == 2
    assert "ISAAC_SIM_ROOT" in result.stderr


def test_launcher_rejects_root_without_python_sh(tmp_path):
    result = subprocess.run(
        ["bash", str(LAUNCHER), str(tmp_path)], text=True, capture_output=True
    )
    assert result.returncode == 2
    assert "python.sh" in result.stderr


def test_launcher_can_source_jazzy_with_unset_ament_trace_variable(tmp_path):
    python_sh = tmp_path / "python.sh"
    python_sh.write_text(
        "#!/usr/bin/env bash\n"
        "printf '%s %s %s\\n' \"$ROS_DISTRO\" \"$RMW_IMPLEMENTATION\" \"$ROS_DOMAIN_ID\"\n"
    )
    python_sh.chmod(0o755)
    env = os.environ.copy()
    env.pop("AMENT_TRACE_SETUP_FILES", None)
    env["WHEEL_STATUS_ENABLED"] = "0"

    result = subprocess.run(
        ["bash", str(LAUNCHER), str(tmp_path)],
        env=env,
        text=True,
        capture_output=True,
    )

    assert result.returncode == 0
    assert "jazzy rmw_fastrtps_cpp 0" in result.stdout
