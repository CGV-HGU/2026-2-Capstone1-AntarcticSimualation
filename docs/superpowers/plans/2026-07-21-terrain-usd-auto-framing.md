# Terrain USD Auto-Framing Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the generated cube scene with `assets/ROS_terrain/terrain1.usd` and automatically position the ROS 2 RGB camera above the full terrain.

**Architecture:** A dependency-free geometry module calculates the required camera distance and clipping planes from terrain bounds and camera field of view. The Isaac Sim runtime references the project-local terrain, normalizes its up axis and units, computes world bounds, and applies the calculated top-down camera pose while retaining the existing ROS topics.

**Tech Stack:** Python 3, Isaac Sim 5.1, OpenUSD `Usd`/`UsdGeom`/`Sdf`, NumPy, ROS 2 Jazzy, pytest.

## Global Constraints

- Keep `/camera/color/image_raw`, `/camera/color/camera_info`, and `/clock` unchanged.
- Keep 640 by 480 output and frame ID `camera_rgb`.
- Resolve `assets/ROS_terrain/terrain1.usd` relative to the project root.
- Use Z-up and one meter per stage unit in the runtime stage.
- Rotate Y-up terrain to Z-up and scale authored units to meters.
- Frame the full terrain with a 15 percent margin.
- Do not add physics collisions, robots, navigation, depth, or point clouds.

---

### Task 1: Terrain configuration and camera framing math

**Files:**
- Modify: `scripts/config.py`
- Create: `scripts/terrain_framing.py`
- Modify: `tests/test_config.py`
- Create: `tests/test_terrain_framing.py`

**Interfaces:**
- Produces: `CameraConfig.terrain_relative_path == "assets/ROS_terrain/terrain1.usd"`.
- Produces: `CameraConfig.framing_margin == 1.15`.
- Produces: `FramingResult(camera_z, near_clip, far_clip)`.
- Produces: `calculate_top_down_framing(size_x, size_y, size_z, max_z, horizontal_fov, vertical_fov, margin) -> FramingResult`.

- [ ] Add failing tests for the terrain path, margin, symmetric field-of-view framing, vertical field-of-view limiting, and invalid non-positive sizes/FOV/margin.
- [ ] Run `python3 -m pytest tests/test_config.py tests/test_terrain_framing.py -v`; expect failures because the fields and module do not exist.
- [ ] Implement the immutable configuration fields and pure framing function using `distance = max((size_x/2)/tan(horizontal_fov/2), (size_y/2)/tan(vertical_fov/2)) * margin`, `camera_z = max_z + distance`, `near_clip = max(0.01, distance * 0.01)`, and `far_clip = distance + size_z + max(1.0, distance * 0.10)`.
- [ ] Run the two test files; expect all framing and configuration tests to pass.
- [ ] Record task completion in this plan because Git metadata is unavailable.

---

### Task 2: Reference terrain and apply automatic camera pose

**Files:**
- Modify: `scripts/rgb_camera_ros2.py`
- Modify: `tests/test_runtime_source.py`

**Interfaces:**
- Consumes: `DEFAULT_CONFIG.terrain_relative_path`, `DEFAULT_CONFIG.framing_margin`, and `calculate_top_down_framing`.
- Produces: a terrain sublayer with its default prim normalized in the session layer.
- Produces: top-down `Camera` centered on the terrain world bounds with derived clipping range.

- [ ] Add failing source-contract tests requiring `subLayerPaths.append`, `UsdGeom.BBoxCache`, explicit `UsdGeom.SetStageUpAxis(...z)`, `UsdGeom.SetStageMetersPerUnit(...1.0)`, and removal of `/World/Ground` and `/World/TargetCube` creation.
- [ ] Run `python3 -m pytest tests/test_runtime_source.py -v`; expect the new contract tests to fail.
- [ ] Add `_resolve_terrain_path()` using `Path(__file__).resolve().parents[1]`, rejecting a missing file with `Terrain USD not found`.
- [ ] Add `_load_terrain()` that opens the terrain stage for metadata validation, requires a default prim, accepts only Y or Z up, validates positive `metersPerUnit`, references it on `/World/Terrain`, applies +90 degrees X rotation for Y-up and uniform `metersPerUnit` scale, waits for stage loading, and calculates finite world bounds with `BBoxCache`.
- [ ] Replace generated floor/cube creation with terrain loading while retaining a distant light and a neutral dome light.
- [ ] Change `_create_camera(bounds)` to initialize the camera, obtain horizontal and vertical FOV, call `calculate_top_down_framing`, center it at `(bounds.center.x, bounds.center.y, camera_z)`, use `camera_axes="usd"`, and set clipping range from the result.
- [ ] Print the resolved terrain path, bounds, and calculated camera height before the existing publishing message.
- [ ] Run `python3 -m pytest tests/test_runtime_source.py -v` and `python3 -m py_compile scripts/*.py`; expect exit code 0.
- [ ] Record task completion in this plan.

---

### Task 3: Documentation and end-to-end verification

**Files:**
- Modify: `README.md`
- Modify: `tests/test_assets.py`

**Interfaces:**
- Produces: documented asset layout and expected auto-framed RViz output.

- [ ] Add a failing documentation test requiring `assets/ROS_terrain/terrain1.usd`, `Terrain bounds:`, and an explanation that the complete terrain is framed automatically.
- [ ] Run `python3 -m pytest tests/test_assets.py -v`; expect the new assertions to fail.
- [ ] Update README with the required asset location, preservation of referenced sibling files, startup log examples, and expected RViz view.
- [ ] Run `python3 -m pytest -v`, `python3 -m py_compile scripts/*.py`, and `bash -n scripts/run_rgb_camera.sh`; expect all checks to pass.
- [ ] Restart Isaac Sim and wait for `Terrain bounds:` and `Publishing RGB camera:`.
- [ ] Inspect one ROS image frame; expect `max > 0` and `mean > 0`, then open RViz and confirm the full terrain is visible with margin.
- [ ] Record task completion in this plan.
