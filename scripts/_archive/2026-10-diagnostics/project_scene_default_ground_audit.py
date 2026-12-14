#!/usr/bin/env python3
"""Terrain-authored Physics scene + Isaac default ground A/B."""
from pathlib import Path
import math
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from pxr import Gf, UsdPhysics
root=Path(__file__).resolve().parents[1]
def yaw(q):
 w,x,y,z=(float(v) for v in q);return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
try:
 omni.usd.get_context().new_stage();app.update();stage=omni.usd.get_context().get_stage()
 stage.GetRootLayer().subLayerPaths.append(str(root/'assets/ROS_terrain/testing_warthog.usd'))
 for _ in range(60):app.update()
 p=stage.GetPrimAtPath('/World/environment/terrain');p.SetActive(False) if p.IsValid() else None
 p=stage.GetPrimAtPath('/World/Robots/Warthog');p.SetActive(False) if p.IsValid() else None
 s=UsdPhysics.Scene.Define(stage,'/World/physicScene');s.CreateGravityDirectionAttr().Set(Gf.Vec3f(0,0,-1));s.CreateGravityMagnitudeAttr().Set(9.81)
 world=World(stage_units_in_meters=1.0,physics_dt=1/60,rendering_dt=1/60,physics_prim_path='/World/physicScene')
 world.scene.add_default_ground_plane();add_reference_to_stage(str(root/'assets/warthog/warthog.usd'),'/World/Robots/AuditWarthog')
 for _ in range(60):app.update()
 r=SingleArticulation('/World/Robots/AuditWarthog/base_link',name='audit');world.scene.add(r);world.reset();r.initialize();r.set_world_pose(np.array([0.,0.,.75]),np.array([1.,0.,0.,0.]))
 ids=[r.get_dof_index(n) for n in ('front_left_wheel_joint','front_right_wheel_joint','rear_left_wheel_joint','rear_right_wheel_joint')]
 for _ in range(180):r._articulation_view.set_joint_velocity_targets(np.zeros(4),joint_indices=ids);world.step(render=False)
 for _ in range(180):r._articulation_view.set_joint_velocity_targets(np.array([-.85,.85,-.85,.85]),joint_indices=ids);world.step(render=False)
 for _ in range(120):r._articulation_view.set_joint_velocity_targets(np.zeros(4),joint_indices=ids);world.step(render=False)
 ps=[]
 for _ in range(480):
  r._articulation_view.set_joint_velocity_targets(np.full(4,1.4),joint_indices=ids);world.step(render=False);p,q=r.get_world_pose();ps.append((*p,yaw(q)))
 a,b=ps[0],ps[-1];print(f'PROJECT_DEFAULT_GROUND course={math.degrees(math.atan2(b[1]-a[1],b[0]-a[0])):.2f} heading={math.degrees(b[3]):.2f}',flush=True)
finally:app.close()
