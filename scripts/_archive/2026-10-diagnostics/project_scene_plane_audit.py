#!/usr/bin/env python3
"""Project physics-scene A/B: terrain USD scene settings, flat ground only."""
from __future__ import annotations
import csv
from datetime import datetime
import math
from pathlib import Path
from isaacsim import SimulationApp

app = SimulationApp({"headless": True})
import numpy as np
import omni.usd
from isaacsim.core.api import SimulationContext
from isaacsim.core.prims import SingleArticulation
from pxr import Gf, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parents[1]

def yaw(q):
    w,x,y,z=(float(v) for v in q)
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

def main():
    omni.usd.get_context().new_stage(); app.update()
    stage=omni.usd.get_context().get_stage()
    stage.GetRootLayer().subLayerPaths.append(str(ROOT/'assets/ROS_terrain/testing_warthog.usd'))
    for _ in range(60): app.update()
    terrain=stage.GetPrimAtPath('/World/environment/terrain')
    if terrain.IsValid(): terrain.SetActive(False)
    legacy=stage.GetPrimAtPath('/World/Robots/Warthog')
    if legacy.IsValid(): legacy.SetActive(False)
    physics_prim=stage.GetPrimAtPath('/World/physicScene')
    scene_api=UsdPhysics.Scene(physics_prim)
    scene_api.CreateGravityDirectionAttr().Set(Gf.Vec3f(0,0,-1))
    scene_api.CreateGravityMagnitudeAttr().Set(9.81)
    physics_values={}
    for attr in physics_prim.GetAttributes():
        name=attr.GetName().lower()
        if any(key in name for key in ('gravity','solver','friction','bounce','ccd','iteration','stabil')):
            physics_values[attr.GetName()]=attr.Get()
    robot_prim=stage.DefinePrim('/World/Robots/AuditWarthog','Xform')
    robot_prim.GetReferences().AddReference(str(ROOT/'assets/warthog/warthog.usd'))
    # Two-triangle flat mesh: same collision class as terrain, without relief.
    ground=UsdGeom.Mesh.Define(stage,'/World/AuditGround')
    ground.CreatePointsAttr().Set([Gf.Vec3f(-100,-100,0),Gf.Vec3f(100,-100,0),Gf.Vec3f(100,100,0),Gf.Vec3f(-100,100,0)])
    ground.CreateFaceVertexCountsAttr().Set([4])
    ground.CreateFaceVertexIndicesAttr().Set([0,1,2,3])
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(ground.GetPrim()).CreateApproximationAttr().Set(UsdPhysics.Tokens.none)
    for _ in range(60): app.update()
    ctx=SimulationContext(stage_units_in_meters=1.0,physics_dt=1/60,rendering_dt=1/60,physics_prim_path='/World/physicScene')
    ctx.initialize_physics(); ctx.play(); ctx.step(render=False)
    r=SingleArticulation('/World/Robots/AuditWarthog/base_link',name='audit')
    r.initialize(); r.set_world_pose(np.array([0.,0.,.75]),np.array([1.,0.,0.,0.]))
    inds=[r.get_dof_index(n) for n in ('front_left_wheel_joint','front_right_wheel_joint','rear_left_wheel_joint','rear_right_wheel_joint')]
    for _ in range(180): r._articulation_view.set_joint_velocity_targets(np.zeros(4),joint_indices=inds);ctx.step(render=False)
    for _ in range(180): r._articulation_view.set_joint_velocity_targets(np.array([-.85,.85,-.85,.85]),joint_indices=inds);ctx.step(render=False)
    for _ in range(120): r._articulation_view.set_joint_velocity_targets(np.zeros(4),joint_indices=inds);ctx.step(render=False)
    rows=[]
    for _ in range(480):
        r._articulation_view.set_joint_velocity_targets(np.full(4,1.4),joint_indices=inds);ctx.step(render=False)
        p,q=r.get_world_pose();rows.append((*p,yaw(q)))
    s,e=rows[0],rows[-1]; course=math.degrees(math.atan2(e[1]-s[1],e[0]-s[0])); head=math.degrees(e[3])
    out=ROOT/'outputs/project_scene_plane'/datetime.now().strftime('%Y%m%d_%H%M%S');out.mkdir(parents=True,exist_ok=True)
    with (out/'result.csv').open('w',newline='') as f: csv.writer(f).writerows([('x','y','z','yaw'),*rows])
    print(f'PROJECT_SCENE_PHYSICS {physics_values}',flush=True)
    print(f'PROJECT_SCENE_PLANE course={course:.2f} heading={head:.2f} csv={out}/result.csv',flush=True)
    ctx.stop(); return 0
if __name__=='__main__':
    try: raise SystemExit(main())
    finally: app.close()
