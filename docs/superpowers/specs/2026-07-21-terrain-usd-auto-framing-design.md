# Terrain USD Auto-Framing Design

## Goal

Replace the generated ground and red cube with the project-local terrain at
`assets/ROS_terrain/terrain1.usd`. Automatically place the independent RGB
camera so the complete terrain is visible in RViz2 without manually entering
a camera pose.

## Loading model

The runtime will continue to create a fresh stage containing `/World`. It will
compose the terrain layer as a sublayer, preserving sibling material prims
such as `/Looks` as well as the ROS 2 clock graph and camera prims owned by the script. The terrain path will be
resolved relative to the Python script's project root, so moving the complete
project directory does not require changing an absolute path.

The loader will fail with a clear error if the main USD file does not exist,
the reference cannot be resolved, or the loaded terrain has no finite,
renderable world-space bounds.

## Coordinate handling

The runtime will inspect the terrain layer's `upAxis` and `metersPerUnit`
metadata before referencing it.

- Z-up terrain will not be rotated.
- Y-up terrain will be rotated into the script's Z-up world.
- Terrain units will be scaled so one stage unit represents one meter.
- Unsupported up-axis metadata or non-positive units will stop startup with a
  descriptive error.

The fresh stage will explicitly use Z-up and one meter per unit.

## Automatic camera framing

After the terrain is loaded, a world-space bounding box will provide its
center and dimensions. The camera will be positioned above the horizontal
center and aimed straight down using USD camera axes.

The camera height will be computed from the larger horizontal half-extent,
the camera's horizontal/vertical field of view, and a 15 percent framing
margin. The terrain's maximum elevation and depth extent will be included so
the nearest terrain point remains in front of the camera. Near and far
clipping planes will be derived from the resulting terrain distance.

The existing 640 by 480 resolution, `camera_rgb` frame ID, and ROS topics will
remain unchanged:

- `/camera/color/image_raw`
- `/camera/color/camera_info`
- `/clock`

## Scene appearance

A distant light and neutral dome/ambient lighting will remain script-owned so
terrain without authored lighting is visible. Materials and textures authored
by the terrain USD will remain untouched. The generated ground and red cube
will be removed.

## Components

- `scripts/config.py` will expose the relative terrain path and framing margin.
- `scripts/rgb_camera_ros2.py` will load and normalize the terrain, calculate
  bounds, and derive the camera pose and clipping range.
- Dependency-free tests will validate configuration and the framing math.
- Runtime source-contract tests will verify that the terrain is referenced and
  the camera pose uses USD axes.
- `README.md` will describe the required asset layout and the expected RViz
  result.

## Verification

Automated tests will cover path defaults, field-of-view framing calculations,
invalid bounds, and runtime integration contracts. Isaac Sim integration will
be verified by checking that the image topic contains non-black pixels and
that RViz displays the full terrain with a visible border around its bounds.

## Out of scope

Physics collision generation, robot spawning, navigation maps, semantic
labels, depth images, point clouds, and interactive camera controls are not
part of this change.
