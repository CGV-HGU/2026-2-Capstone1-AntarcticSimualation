# Antarctic Sun and HDR Lighting Design

## Goal

Make the standalone Isaac Sim RGB camera script reproduce the terrain's intended
sky background and deterministic Antarctic sunlight without relying on lighting
settings previously entered in the Isaac Sim GUI.

## Scene composition

The script loads `assets/ROS_terrain/terrain1.usd` as it does now. After the
terrain layer has composed, it configures the existing `/World/DomeLight` and
`/World/SunLight` prims. If either prim is absent, defining it at the same path
creates it. The script removes its current extra `/World/KeyLight` and
`/World/AmbientLight` definitions so that multiple active distant or dome lights
do not compete.

## HDR sky

The DomeLight uses the portable project asset
`assets/autumn_field_puresky_4k.exr`. Its intensity is `500`, and
`inputs:visibleInPrimaryRay` is `true`, so the HDR sky is visible in the RGB
camera as well as contributing illumination.

The script resolves the EXR from the project root and writes that resolved path
to `inputs:texture:file`. If the file is missing, startup stops with a
`FileNotFoundError` that includes the expected absolute path.

## Sun

The DistantLight at `/World/SunLight` has:

- intensity `500`
- angular diameter `0.5` degrees
- solar elevation `35` degrees above the horizon
- azimuth `30` degrees

The script calculates the light orientation from elevation and azimuth instead
of treating the DistantLight angle as its elevation. The resulting transform is
written deterministically each time the script starts, replacing any authored
orientation at that prim.

## Configuration boundary

Lighting constants live in `scripts/config.py` so the elevation, azimuth,
intensities, angular diameter, and HDR relative path can be changed without
editing scene-construction code. Validation rejects missing paths, non-positive
intensities, angular diameters outside `[0, 180]`, elevations outside
`[-90, 90]`, and azimuths outside `[0, 360)`.

## Verification

Unit tests verify configuration defaults and validation. Pure geometry tests
verify representative elevation/azimuth conversions independently of Isaac
Sim. Runtime source-contract tests verify that the intended DomeLight and
SunLight paths are used and that the previous duplicate light paths are absent.

An Isaac Sim smoke run must report all ROS topics and publish non-black RGB
frames. Visual acceptance is an RViz image showing both the terrain and the HDR
sky, with directional lighting consistent with a low sun at 35 degrees.
