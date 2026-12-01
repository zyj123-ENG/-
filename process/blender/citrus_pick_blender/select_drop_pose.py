"""Test vertical fruit clearance around both jaws and the wrist."""

import json
import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree


HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from arm_geometry import RAIL_DIRECTION, pose_chain, tool_pose

scene=bpy.context.scene
scene.frame_set(211)
ref=json.loads((HERE/"twist_arm_plan.json").read_text(encoding="utf-8"))
ref_angles=next(angles for frame,angles in ref if frame==199)
cad={int(obj.name.split(" | ")[0]):obj for obj in bpy.data.objects
     if "STEP product" in obj and obj.type=="MESH"}
dep=bpy.context.evaluated_depsgraph_get()


def transform(pair):
    r,t=pair
    return Matrix(tuple(tuple(r[i])+(t[i],) for i in range(3))+((0.,0.,0.,1.),))


ref_matrix=[transform(pair) for pair in pose_chain(ref_angles)]
stage_parts={
    2: (*range(116,140),166,170,176,179,180),
    3: (112,113),
    4: (114,115,*range(141,160)),
}
trees=[]
for stage, indices in stage_parts.items():
    for index in indices:
        obj=cad[index]
        trees.append((index,stage,BVHTree.FromObject(obj,dep),
                      obj.matrix_world.inverted() @ ref_matrix[stage]))

jaw_sign={**dict.fromkeys((148,149,154,156,159),1),
          **dict.fromkeys((150,153,155,157,158),-1)}
axis=Vector(RAIL_DIRECTION)
answers=[]
for pose in json.loads((HERE/"low_drop_candidates.json").read_text(encoding="utf-8")):
    matrices=[transform(pair) for pair in pose_chain(pose)]
    inverts=[m.inverted() for m in matrices]
    p=Vector(tool_pose(pose)[0])
    clearance=.05
    for step in range(33):
        time=step*.005
        z_drop=4.905*time*time
        point=p+Vector((0,0,-z_drop))
        # The jaws are still opening for the first 45 ms of the fall.
        stroke=.0245+(.0324-.0245)*min(1,time/.045)
        for index,stage,tree,rest_to_local in trees:
            mesh_point=inverts[stage]@point
            if index in jaw_sign:
                mesh_point-=axis*(stroke-.029)*jaw_sign[index]
            _,_,_,distance=tree.find_nearest(rest_to_local@mesh_point,clearance)
            if distance is not None:
                clearance=min(clearance,distance)
    answers.append((clearance,pose))

for value, pose in sorted(answers,key=lambda a:-a[0])[:18]:
    pos,out,rail=tool_pose(pose)
    print(round(value*1000,2),[round(v,3) for v in pose],
          "out",np.round(out,3),"rail",np.round(rail,3))
(HERE/"checked_drop_candidates.json").write_text(
    json.dumps(sorted(answers,key=lambda a:-a[0])[:18]),encoding="utf-8")
