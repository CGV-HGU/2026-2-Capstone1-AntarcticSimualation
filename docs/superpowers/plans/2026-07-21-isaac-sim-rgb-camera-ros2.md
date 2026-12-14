# Isaac Sim RGB Camera to ROS 2 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a script-controlled Isaac Sim 5.1 scene that publishes an independent RGB camera and camera calibration data to ROS 2 Jazzy for display in RViz2.

**Architecture:** A dependency-free configuration module defines and validates runtime settings. An Isaac Sim standalone script creates a lit scene and camera, then uses the Isaac Sim 5.1 Replicator ROS 2 writers programmatically to publish RGB, camera info, and simulation clock without GUI-authored Action Graphs. A shell launcher and RViz profile provide repeatable startup.

**Tech Stack:** Python 3, Isaac Sim 5.1 `SimulationApp`, `isaacsim.sensors.camera.Camera`, Omni Replicator ROS 2 writers, ROS 2 Jazzy, pytest, Bash, RViz2.

## Global Constraints

- Target Isaac Sim 5.1 and ROS 2 Jazzy on Linux.
- Use Fast DDS and `ROS_DOMAIN_ID=0` by default.
- Run in Isaac Sim GUI mode by default.
- Publish `/camera/color/image_raw`, `/camera/color/camera_info`, and `/clock`.
- Use frame identifier `camera_rgb`, resolution 640 by 480, and target 30 Hz.
- Do not require the user to create or edit an Action Graph in the GUI.
- Do not add depth, point-cloud, robot, navigation, or command interfaces.

---

### Task 1: Dependency-free camera configuration

**Files:**
- Create: `scripts/__init__.py`
- Create: `scripts/config.py`
- Create: `tests/test_config.py`

**Interfaces:**
- Produces: immutable `CameraConfig` dataclass and `CameraConfig.validate() -> None`.
- Produces: `DEFAULT_CONFIG: CameraConfig` consumed by the Isaac Sim runtime.

- [ ] **Step 1: Write failing default-value tests**

```python
from scripts.config import DEFAULT_CONFIG


def test_default_ros_interface():
    assert DEFAULT_CONFIG.image_topic == "/camera/color/image_raw"
    assert DEFAULT_CONFIG.camera_info_topic == "/camera/color/camera_info"
    assert DEFAULT_CONFIG.clock_topic == "/clock"
    assert DEFAULT_CONFIG.frame_id == "camera_rgb"


def test_default_render_settings():
    assert DEFAULT_CONFIG.width == 640
    assert DEFAULT_CONFIG.height == 480
    assert DEFAULT_CONFIG.publish_hz == 30
    assert DEFAULT_CONFIG.headless is False
```

- [ ] **Step 2: Run tests and verify import failure**

Run: `python3 -m pytest tests/test_config.py -v`

Expected: FAIL because `scripts.config` does not exist.

- [ ] **Step 3: Implement immutable defaults**

```python
from dataclasses import dataclass


@dataclass(frozen=True)
class CameraConfig:
    image_topic: str = "/camera/color/image_raw"
    camera_info_topic: str = "/camera/color/camera_info"
    clock_topic: str = "/clock"
    frame_id: str = "camera_rgb"
    width: int = 640
    height: int = 480
    publish_hz: int = 30
    headless: bool = False

DEFAULT_CONFIG = CameraConfig()
```

- [ ] **Step 4: Run tests and verify they pass**

Run: `python3 -m pytest tests/test_config.py -v`

Expected: 2 passed.

- [ ] **Step 5: Add failing validation tests**

```python
import pytest

from scripts.config import CameraConfig


@pytest.mark.parametrize(
    "config, message",
    [
        (CameraConfig(width=0), "width and height"),
        (CameraConfig(height=-1), "width and height"),
        (CameraConfig(publish_hz=0), "positive divisor"),
        (CameraConfig(publish_hz=25), "positive divisor"),
        (CameraConfig(image_topic="camera/image"), "absolute ROS 2 topic"),
        (CameraConfig(frame_id="/camera"), "must not start"),
    ],
)
def test_invalid_config_is_rejected(config, message):
    with pytest.raises(ValueError, match=message):
        config.validate()
```

- [ ] **Step 6: Run validation tests and verify missing-method failure**

Run: `python3 -m pytest tests/test_config.py -v`

Expected: FAIL because `CameraConfig.validate` does not exist.

- [ ] **Step 7: Implement validation and validate defaults**

```python
    def validate(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("camera width and height must be positive")
        if self.publish_hz <= 0 or 60 % self.publish_hz != 0:
            raise ValueError("publish_hz must be a positive divisor of 60")
        for name, topic in (
            ("image_topic", self.image_topic),
            ("camera_info_topic", self.camera_info_topic),
            ("clock_topic", self.clock_topic),
        ):
            if not topic.startswith("/") or topic == "/":
                raise ValueError(f"{name} must be an absolute ROS 2 topic")
        if not self.frame_id or self.frame_id.startswith("/"):
            raise ValueError("frame_id must be non-empty and must not start with '/'")


DEFAULT_CONFIG = CameraConfig()
DEFAULT_CONFIG.validate()
```

- [ ] **Step 8: Run all configuration tests and verify they pass**

Run: `python3 -m pytest tests/test_config.py -v`

Expected: 8 passed.

- [ ] **Step 9: Record change**

Git is unavailable in this workspace. Record completion by checking this task in the plan; do not initialize or mutate repository metadata.

---

### Task 2: Isaac Sim scene and ROS 2 publishers

**Files:**
- Create: `scripts/rgb_camera_ros2.py`
- Test: `tests/test_runtime_source.py`

**Interfaces:**
- Consumes: `DEFAULT_CONFIG: CameraConfig`.
- Produces: executable `main() -> int` for Isaac Sim's `python.sh`.
- Produces: RGB publisher on `CameraConfig.image_topic`, camera-info publisher on `CameraConfig.camera_info_topic`, and `/clock` publisher.

- [ ] **Step 1: Write a failing source-contract test**

The installed system Python cannot import Isaac Sim modules, so this test verifies the standalone script's critical ordering and API contract without importing it.

```python
from pathlib import Path


RUNTIME = Path("scripts/rgb_camera_ros2.py")


def test_simulation_app_is_created_before_isaac_runtime_imports():
    source = RUNTIME.read_text()
    app_creation = source.index("simulation_app = SimulationApp")
    runtime_import = source.index("from isaacsim.core.api import SimulationContext")
    assert app_creation < runtime_import


def test_runtime_uses_ros2_replicator_writers():
    source = RUNTIME.read_text()
    assert 'rep.writers.get(rgb_rendervar + "ROS2PublishImage")' in source
    assert 'rep.writers.get("ROS2PublishCameraInfo")' in source
    assert '"isaacsim.ros2.bridge.ROS2PublishClock"' in source


def test_runtime_closes_simulation_app_in_finally_block():
    source = RUNTIME.read_text()
    assert "finally:" in source
    assert "simulation_app.close()" in source
```

- [ ] **Step 2: Run source-contract tests and verify file-not-found failure**

Run: `python3 -m pytest tests/test_runtime_source.py -v`

Expected: FAIL because `scripts/rgb_camera_ros2.py` does not exist.

- [ ] **Step 3: Implement standalone application initialization**

Create the script with `SimulationApp({"renderer": "RayTracedLighting", "headless": DEFAULT_CONFIG.headless})` before all runtime imports. Enable `isaacsim.ros2.bridge` via `enable_extension`, wait for the application to update, and create `SimulationContext(stage_units_in_meters=1.0, physics_dt=1/60, rendering_dt=1/60)`.

Use `UsdGeom` and `UsdLux` to create a ground plane, a red cube centered at `(0, 0, 0.5)`, and a distant light. Create `Camera(prim_path="/World/camera_rgb", position=[0, 0, 5], frequency=30, resolution=(640, 480), orientation=[1, 0, 0, 0])`. An unrotated USD camera looks along negative Z, so this deterministic top-down pose sees the cube without look-at math. Call `camera.initialize()` and verify `camera._render_product_path` is non-empty.

- [ ] **Step 4: Add RGB and camera-info writers**

Use the 5.1 official writer API:

```python
rgb_rendervar = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(
    sd.SensorType.Rgb.name
)
rgb_writer = rep.writers.get(rgb_rendervar + "ROS2PublishImage")
rgb_writer.initialize(
    frameId=config.frame_id,
    nodeNamespace="",
    queueSize=1,
    topicName=config.image_topic,
)
rgb_writer.attach([camera._render_product_path])

camera_info, _ = read_camera_info(
    render_product_path=camera._render_product_path
)
info_writer = rep.writers.get("ROS2PublishCameraInfo")
info_writer.initialize(
    frameId=config.frame_id,
    nodeNamespace="",
    queueSize=1,
    topicName=config.camera_info_topic,
    width=camera_info.width,
    height=camera_info.height,
    projectionType=camera_info.distortion_model,
    k=camera_info.k.reshape([1, 9]),
    r=camera_info.r.reshape([1, 9]),
    p=camera_info.p.reshape([1, 12]),
    physicalDistortionModel=camera_info.distortion_model,
    physicalDistortionCoefficients=camera_info.d,
)
info_writer.attach([camera._render_product_path])
```

Because 60 Hz simulation is divisible by 30 Hz publication, set each writer's upstream `IsaacSimulationGate.inputs:step` to `2` using `SyntheticData._get_node_path` and `og.Controller.attribute(...).set(2)`.

- [ ] **Step 5: Add clock publisher and safe simulation loop**

Create `/ROS2ClockGraph` with the execution evaluator and the following exact OmniGraph nodes and connections from the Isaac Sim 5.1 ROS camera tutorial:

```python
og.Controller.edit(
    {
        "graph_path": "/ROS2ClockGraph",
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
            ("RosPublisher.inputs:topicName", config.clock_topic),
        ],
        og.Controller.Keys.CONNECT: [
            ("OnTick.outputs:tick", "RosPublisher.inputs:execIn"),
            ("IsaacClock.outputs:simulationTime", "RosPublisher.inputs:timeStamp"),
        ],
    },
)
```

Initialize physics, start `simulation_context.play()`, and loop while `simulation_app.is_running()` using `simulation_context.step(render=True)`. In `finally`, stop the simulation context when started, detach the RGB and camera-info writers when created, and close `simulation_app`.

- [ ] **Step 6: Run source-contract and syntax tests**

Run: `python3 -m pytest tests/test_runtime_source.py -v`

Expected: 3 passed.

Run: `python3 -m py_compile scripts/config.py scripts/rgb_camera_ros2.py`

Expected: exit code 0. This checks syntax only; Isaac imports are resolved only under Isaac Sim's `python.sh`.

- [ ] **Step 7: Record change**

Git is unavailable in this workspace. Record completion by checking this task in the plan.

---

### Task 3: Launch wrapper

**Files:**
- Create: `scripts/run_rgb_camera.sh`
- Create: `tests/test_launcher.py`

**Interfaces:**
- Consumes: `ISAAC_SIM_ROOT` or the first command-line argument.
- Produces: a validated invocation of `<root>/python.sh scripts/rgb_camera_ros2.py` with ROS 2 Jazzy and Fast DDS defaults.

- [ ] **Step 1: Write failing launcher behavior tests**

```python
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
```

- [ ] **Step 2: Run launcher tests and verify file-not-found failure**

Run: `python3 -m pytest tests/test_launcher.py -v`

Expected: FAIL because the launcher does not exist.

- [ ] **Step 3: Implement launcher validation and execution**

Create a Bash script using `set -euo pipefail`. Resolve its own directory, accept `${1:-${ISAAC_SIM_ROOT:-}}`, print a clear error and exit 2 when empty, and verify `${isaac_root}/python.sh` is executable. Set `ROS_DISTRO=jazzy`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, and `ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}`. Source `/opt/ros/jazzy/setup.bash` when it exists, then use `exec "${isaac_root}/python.sh" "${script_dir}/rgb_camera_ros2.py"`.

- [ ] **Step 4: Run tests and shell syntax check**

Run: `python3 -m pytest tests/test_launcher.py -v`

Expected: 2 passed.

Run: `bash -n scripts/run_rgb_camera.sh`

Expected: exit code 0.

- [ ] **Step 5: Make launcher executable**

Run: `chmod +x scripts/run_rgb_camera.sh`

Expected: `test -x scripts/run_rgb_camera.sh` exits 0.

- [ ] **Step 6: Record change**

Git is unavailable in this workspace. Record completion by checking this task in the plan.

---

### Task 4: RViz profile and operator documentation

**Files:**
- Create: `rviz/rgb_camera.rviz`
- Create: `README.md`
- Test: `tests/test_assets.py`

**Interfaces:**
- Consumes: default ROS topics from `CameraConfig`.
- Produces: `rviz2 -d rviz/rgb_camera.rviz` visualization workflow.

- [ ] **Step 1: Write failing asset consistency tests**

```python
from pathlib import Path

from scripts.config import DEFAULT_CONFIG


def test_rviz_profile_uses_default_image_topic():
    profile = Path("rviz/rgb_camera.rviz").read_text()
    assert DEFAULT_CONFIG.image_topic in profile
    assert "rviz_default_plugins/Image" in profile


def test_readme_contains_launch_and_verification_commands():
    readme = Path("README.md").read_text()
    assert "scripts/run_rgb_camera.sh" in readme
    assert "ros2 topic hz /camera/color/image_raw" in readme
    assert "rviz2 -d rviz/rgb_camera.rviz" in readme
```

- [ ] **Step 2: Run asset tests and verify missing-file failure**

Run: `python3 -m pytest tests/test_assets.py -v`

Expected: FAIL because the RViz profile and README do not exist.

- [ ] **Step 3: Create RViz profile**

Add an `rviz_common/Displays` panel, `rviz_common/Views` panel, and one enabled `rviz_default_plugins/Image` display. Configure its topic value as `/camera/color/image_raw`, reliability as Best Effort, history as Keep Last, and queue size as 5. Use `world` as the fixed frame even though the Image display itself does not require TF.

- [ ] **Step 4: Write operator documentation**

Document prerequisites, `ISAAC_SIM_ROOT`, launching the simulation, opening a sourced Jazzy terminal, listing and measuring topics, launching the included RViz profile, expected output, and troubleshooting for missing topics. Explicitly state that Play is controlled by the script and no GUI Action Graph setup is needed.

- [ ] **Step 5: Run full dependency-free verification**

Run: `python3 -m pytest -v`

Expected: all tests pass.

Run: `python3 -m py_compile scripts/config.py scripts/rgb_camera_ros2.py`

Expected: exit code 0.

Run: `bash -n scripts/run_rgb_camera.sh`

Expected: exit code 0.

- [ ] **Step 6: Perform Isaac Sim integration verification when runtime is available**

Run:

```bash
scripts/run_rgb_camera.sh /absolute/path/to/isaac-sim
```

In a second ROS 2 Jazzy terminal, run:

```bash
ros2 topic list
ros2 topic hz /camera/color/image_raw
ros2 topic echo /camera/color/camera_info --once
rviz2 -d rviz/rgb_camera.rviz
```

Expected: both camera topics and `/clock` appear, RGB publishes near 30 Hz, camera info prints once, and RViz shows the red cube.

- [ ] **Step 7: Record change**

Git is unavailable in this workspace. Record completion by checking this task in the plan.
