# Antarctic Sun and HDR Lighting Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the standalone RGB camera render the packaged HDR sky and deterministic Antarctic sunlight at 35 degrees elevation and 30 degrees azimuth.

**Architecture:** Store portable lighting values in `CameraConfig`, calculate the sunlight ray direction in a dependency-free helper, and apply that direction plus the HDR asset to the terrain-authored `/World/DomeLight` and `/World/SunLight`. Scene setup will stop creating competing lights.

**Tech Stack:** Python 3.10, pytest, OpenUSD `UsdLux`/`UsdGeom`/`Gf`/`Sdf`, Isaac Sim 5.1.

## Global Constraints

- HDR relative path is `assets/autumn_field_puresky_4k.exr`.
- DomeLight intensity is `500` and `inputs:visibleInPrimaryRay` is `true`.
- SunLight intensity is `500`, angular diameter is `0.5` degrees, solar elevation is `35` degrees, and azimuth is `30` degrees.
- `/World/KeyLight` and `/World/AmbientLight` must not be created.
- A missing HDR must raise `FileNotFoundError` containing its expected absolute path.
- The workspace is not a Git repository, so commit steps are intentionally omitted.

---

### Task 1: Lighting configuration and direction calculation

**Files:**
- Create: `scripts/lighting.py`
- Modify: `scripts/config.py`
- Modify: `tests/test_config.py`
- Create: `tests/test_lighting.py`

**Interfaces:**
- Produces: `sun_ray_direction(elevation_degrees: float, azimuth_degrees: float) -> tuple[float, float, float]`.
- Produces: `CameraConfig` fields `hdr_relative_path`, `dome_intensity`, `sun_intensity`, `sun_angular_diameter_degrees`, `sun_elevation_degrees`, and `sun_azimuth_degrees`.

- [ ] **Step 1: Write failing configuration tests**

Add assertions for all six defaults to `test_default_render_settings`. Extend the invalid-config parameterization with empty HDR path, non-positive intensities, angular diameters below `0` or above `180`, elevation outside `[-90, 90]`, and azimuth outside `[0, 360)`.

- [ ] **Step 2: Run the configuration tests and verify RED**

Run: `pytest -q tests/test_config.py`

Expected: FAIL because `CameraConfig` does not accept the lighting fields.

- [ ] **Step 3: Add the configuration fields and validation**

Add the exact defaults from Global Constraints. Validate paths and numeric ranges with messages naming the invalid field category.

- [ ] **Step 4: Run the configuration tests and verify GREEN**

Run: `pytest -q tests/test_config.py`

Expected: all configuration tests PASS.

- [ ] **Step 5: Write failing pure direction tests**

Create `tests/test_lighting.py` with `pytest.approx` checks:

```python
from scripts.lighting import sun_ray_direction


def test_overhead_sun_rays_point_down():
    assert sun_ray_direction(90.0, 0.0) == pytest.approx((0.0, 0.0, -1.0))


def test_horizon_north_sun_rays_point_south():
    assert sun_ray_direction(0.0, 0.0) == pytest.approx((0.0, -1.0, 0.0))


def test_antarctic_sun_direction_is_normalized():
    direction = sun_ray_direction(35.0, 30.0)
    assert math.sqrt(sum(component * component for component in direction)) == pytest.approx(1.0)
    assert direction[2] == pytest.approx(-math.sin(math.radians(35.0)))
```

- [ ] **Step 6: Run the direction tests and verify RED**

Run: `pytest -q tests/test_lighting.py`

Expected: collection ERROR because `scripts.lighting` does not exist.

- [ ] **Step 7: Implement the pure direction helper**

Use azimuth clockwise from north (`+Y`) and return the ray direction from sun to scene:

```python
def sun_ray_direction(elevation_degrees, azimuth_degrees):
    elevation = math.radians(elevation_degrees)
    azimuth = math.radians(azimuth_degrees)
    horizontal = math.cos(elevation)
    return (
        -horizontal * math.sin(azimuth),
        -horizontal * math.cos(azimuth),
        -math.sin(elevation),
    )
```

- [ ] **Step 8: Run both unit-test files and verify GREEN**

Run: `pytest -q tests/test_config.py tests/test_lighting.py`

Expected: all tests PASS.

---

### Task 2: Apply portable HDR and Antarctic sun to the stage

**Files:**
- Modify: `scripts/rgb_camera_ros2.py`
- Modify: `tests/test_runtime_source.py`
- Modify: `tests/test_assets.py`

**Interfaces:**
- Consumes: `sun_ray_direction(...)` and the new `DEFAULT_CONFIG` lighting fields from Task 1.
- Produces: `_resolve_hdr_path() -> Path` and `_configure_lighting(stage, hdr_path: Path) -> None`.

- [ ] **Step 1: Write failing asset and source-contract tests**

Assert that the packaged EXR exists, that runtime source contains `/World/DomeLight`, `/World/SunLight`, `inputs:visibleInPrimaryRay`, and `sun_ray_direction`, and that it does not contain `/World/KeyLight` or `/World/AmbientLight`.

- [ ] **Step 2: Run the focused tests and verify RED**

Run: `pytest -q tests/test_assets.py tests/test_runtime_source.py`

Expected: FAIL on the new lighting contracts because the runtime still creates the two competing lights.

- [ ] **Step 3: Resolve the HDR asset with a clear failure**

Implement `_resolve_hdr_path()` beside `_resolve_terrain_path()`, resolving the project root plus `DEFAULT_CONFIG.hdr_relative_path` and raising `FileNotFoundError(f"HDR sky texture not found: {hdr_path}")` when absent.

- [ ] **Step 4: Configure the authored lights**

After `_load_terrain`, define `/World/DomeLight` and `/World/SunLight` at their existing paths. Set intensities and angular diameter. Author the HDR as an `Sdf.AssetPath(str(hdr_path))` and set `inputs:visibleInPrimaryRay` true. Clear the SunLight transform order, calculate the ray direction, construct `Gf.Rotation(Gf.Vec3d(0, 0, -1), Gf.Vec3d(*direction))`, and author its quaternion with one orient op.

- [ ] **Step 5: Remove competing light creation and call the configurator**

Delete `/World/KeyLight` and `/World/AmbientLight` definitions from `_create_scene`. Resolve the HDR, load terrain, configure lighting, and include the HDR path in the function return so startup can print it.

- [ ] **Step 6: Run the focused tests and verify GREEN**

Run: `pytest -q tests/test_assets.py tests/test_runtime_source.py`

Expected: all focused tests PASS.

---

### Task 3: Documentation and end-to-end verification

**Files:**
- Modify: `README.md`

**Interfaces:**
- Consumes: the final launch command and runtime diagnostics.
- Produces: portable-asset instructions and expected ROS/RViz results.

- [ ] **Step 1: Add a failing README contract**

In `tests/test_assets.py`, require `assets/autumn_field_puresky_4k.exr`, `35`, and `/World/SunLight` in the README.

- [ ] **Step 2: Run the README test and verify RED**

Run: `pytest -q tests/test_assets.py`

Expected: FAIL because the lighting documentation is absent.

- [ ] **Step 3: Document the portable sky and expected output**

Explain the exact EXR location, fixed sun settings, and that RViz should show terrain plus the HDR sky rather than a black background.

- [ ] **Step 4: Run all local tests and syntax checks**

Run: `pytest -q && python3 -m py_compile scripts/config.py scripts/lighting.py scripts/terrain_framing.py && bash -n scripts/run_rgb_camera.sh`

Expected: all tests PASS, with no syntax-check output.

- [ ] **Step 5: Run Isaac Sim smoke verification**

Start `scripts/run_rgb_camera.sh /home/hayoung/isaac-sim/isaac-sim-standalone-5.1.0-linux-x86_64`. In a ROS Jazzy terminal, verify `ros2 topic list` includes `/camera/color/image_raw`, `/camera/color/camera_info`, and `/clock`; verify `ros2 topic hz /camera/color/image_raw` reports approximately 30 Hz; open RViz and visually verify both terrain and sky are visible.
