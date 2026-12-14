from __future__ import annotations
import json
from pathlib import Path
try:
    from pxr import Usd, UsdGeom
    APP = None
except ModuleNotFoundError:
    from isaacsim import SimulationApp
    APP = SimulationApp({"headless": True})
    from pxr import Usd, UsdGeom
from crevasse_geometry import convex_hull, merge_components_by_xy_gap, polygon_area, steep_face_components
from tile_manifest import scan_tiles
from warthog_config import DEFAULT_CONFIG
ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "assets/ROS_terrain/tile_stream_crevasse_danger_zones.json"
def extract(tile, ox, oy):
    stage = Usd.Stage.Open(str(tile.collision_path), load=Usd.Stage.LoadAll)
    meshes = [p for p in Usd.PrimRange(stage.GetPseudoRoot()) if p.IsA(UsdGeom.Mesh)]
    mesh = UsdGeom.Mesh(max(meshes, key=lambda p: len(UsdGeom.Mesh(p).GetFaceVertexCountsAttr().Get() or [])))
    points = list(mesh.GetPointsAttr().Get() or [])
    counts, indices = mesh.GetFaceVertexCountsAttr().Get() or [], mesh.GetFaceVertexIndicesAttr().Get() or []
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    valid = []
    for component, faces in steep_face_components(points, counts, indices, 0.2):
        if faces < 8: continue
        cx, cy = [points[i][0] for i in component], [points[i][1] for i in component]
        if min(cx) > min(xs)+1 and max(cx) < max(xs)-1 and min(cy) > min(ys)+1 and max(cy) < max(ys)-1: valid.append(component)
    loops, heights = [], []
    for component in merge_components_by_xy_gap(valid, points, 5.0):
        hull = convex_hull([(float(points[i][0]), float(points[i][1])) for i in component])
        if len(hull) >= 3 and polygon_area(hull) >= 4.0:
            loops.append([[x+ox, y+oy] for x, y in hull]); heights.append(max(float(points[i][2]) for i in component)+0.25)
    return loops, heights
def main():
    loops, heights = [], []
    for tile in scan_tiles(ROOT / DEFAULT_CONFIG.tile_stream_relative_path).values():
        ox = (tile.x-DEFAULT_CONFIG.tile_stream_start_x)*DEFAULT_CONFIG.tile_stream_tile_size_m
        oy = (tile.y-DEFAULT_CONFIG.tile_stream_start_y)*DEFAULT_CONFIG.tile_stream_tile_size_m
        a, b = extract(tile, ox, oy); loops.extend(a); heights.extend(b)
    if not loops: raise RuntimeError("No crevasse walls found")
    OUTPUT.write_text(json.dumps({"frame_id":"World", "buffer_radius_m":5.0, "source":"tile collision meshes", "boundary_loops_xy":loops, "boundary_heights_z":heights}, indent=2)+"\n")
    print(f"Exported {len(loops)} tile geofences to {OUTPUT}")
if __name__ == "__main__":
    try: main()
    finally:
        if APP is not None: APP.close()
