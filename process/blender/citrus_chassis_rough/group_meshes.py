"""Associate STEP surface shells with the measured rigid suspension links."""

import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from rough_kinematics import AXLE_DIRECTIONS, PIN_DATA_MM, WHEELS_MM


HERE = Path(__file__).resolve().parent
SOLIDS = HERE/"solids"
OUT = HERE/"groups"

# These bodies are identified by their hinge-bearing surfaces in the STEP.
MAJOR = {
    "near": {
        "La":(798,535,290), "Lb":(372,636,708),
        "Lc":(452,286,779), "Ld":(401,299,802),
        "Le":(349,), "Lf":(697,), "Lg":(65,702,224),
        "Lh":(651,690,782,736,287,52),
        "Li":(392,), "Lj":(803,), "Lk":(445,285,448),
        "left_mount":(36,575,179), "right_mount":(590,455,408),
        "left_yaw":(86,282,83,546,468), "right_yaw":(683,550,207,168),
        "left_spin":(758,649,37,84,110,132,159,180,230,675),
        "right_spin":(307,254,362,411,537,653,659,688,789),
        "middle_spin":(375,377,423,425,471,473,559,641,713),
    },
    "far": {
        "La":(37,264), "Lc":(333,), "Ld":(377,),
        "Le":(421,), "Lf":(122,), "Lg":(671,120,536),
        "Lh":(160,128,479), "Li":(384,), "Lj":(31,), "Lk":(340,481,337),
        "left_mount":(695,228,716,361), "right_mount":(214,330,722,197),
        "left_yaw":(650,484,654,251), "right_yaw":(135,247,553,422),
        "left_spin":(67,162,143,529,572,591,610,633,652,693),
        "right_spin":(45,152,158,262,367,408,460,512),
        "middle_spin":(112,172,238,313,315,352,354,393,395),
    },
}
RUBBER = {"near":{758,307}, "far":{67,460}}


def wheel_area(part,side):
    x,y,z = part["center"]
    if abs(y) > 218 and -79 < x < 49 and z < 120:
        if abs(y) > 222.5 or np.hypot(x+16.225,z-57.553)>36.5:
            return "middle_spin"
        return "Lh"
    if abs(y)<195.0:
        return None
    if x < -177:
        name,deck_height = "left",140.9
    elif x > 174:
        name,deck_height = "right",136.1
    else:
        return None
    if z > deck_height:
        return name+"_mount"
    center = np.array(WHEELS_MM[name][:3])
    center[1] *= -1 if side=="near" else 1
    delta = np.asarray(part["center"])-center
    axis = AXLE_DIRECTIONS[side]
    axial = delta.dot(axis)
    radial = np.linalg.norm(delta-axial*axis)
    cyclic = any(abs(np.dot(cylinder[2],axis))>.997
                 and np.linalg.norm(np.cross(np.asarray(cylinder[1])-center,axis))<1.
                 and cylinder[0]>10 for cylinder in part["cylinders"])
    if z < 112 and ((radial <= 56.5 and abs(axial)<=29. and z<98)
                    or (cyclic and radial<56.5)
                    or (abs(z-center[2])<52 and radial>36 and abs(axial)<8.5)):
        return name+"_spin"
    return name+"_yaw"


def finish_color(part,group,side):
    if part["id"] in RUBBER[side]:
        return "rubber"
    if group == "middle_spin":
        x,y,z = part["center"]
        radial = np.hypot(x+16.22468,z-57.55266)
        if radial>39 and 9<part["extent"][1]<24 and max(part["extent"])<31:
            return "roller"
        return "metal"
    if group.endswith("_spin"):
        return "metal" if part["triangles"]>210 else "fastener"
    if group.endswith("_yaw"):
        return "yaw"
    if group.endswith("_mount"):
        return "stator" if part["center"][2]>155 else "mount"
    if group in ("La","Lb","Lc","Ld","Le","Lf","Lg","Lh","Li","Lj","Lk"):
        return group
    return "metal"


def trees_from_anchors(inventory,known):
    anchors = defaultdict(list)
    for part in inventory:
        group = known.get(part["id"])
        if group is not None and not group.endswith(("_yaw","_mount","_spin")):
            with np.load(SOLIDS/part["file"]) as mesh:
                sample = mesh["points"]
                anchors[group].append(sample[::max(1,len(sample)//5000)])
    return {group:cKDTree(np.concatenate(points)) for group,points in anchors.items()}


def choose_remaining(part,side,trees):
    wheel_group = wheel_area(part,side)
    if wheel_group:
        return wheel_group
    x,y,z = part["center"]
    # Hinge washers share the axis with both links. Clip rings go with the pin.
    for pin,owner in (("O","Lb"),("U","Lb"),("AU","Li"),("BU","Le"),
                      ("AX","Li"),("BX","Le"),("LT","Lk"),("RT","Lg"),
                      ("LB","Lk"),("RB","Lg")):
        px,pz = PIN_DATA_MM[pin]
        if np.hypot(px-x,pz-z)<.85 and max(part["extent"])<29:
            return owner
    if np.hypot(x+111.2176,z-146.3015)<34 and abs(y) >= 180.:
        return "Lh"
    if np.hypot(x+16.22468,z-57.55266)<51 and abs(y)>199:
        return "Lh"
    with np.load(SOLIDS/part["file"]) as mesh:
        vertices = mesh["points"]
    sample = vertices[::max(1,len(vertices)//47)]
    return min(trees,key=lambda group:float(np.median(trees[group].query(sample)[0])))


def group_side(side):
    inventory = json.loads((SOLIDS/f"{side}_inventory.json").read_text(encoding="utf-8"))
    known = {part_id:group for group,parts in MAJOR[side].items() for part_id in parts}
    trees = trees_from_anchors(inventory,known)
    buckets = defaultdict(list)
    for part in inventory:
        group = known.get(part["id"])
        if group is None:
            group = choose_remaining(part,side,trees)
        material = finish_color(part,group,side)
        buckets[group,material].append(part)
    records = []
    for (group,material),parts in sorted(buckets.items()):
        points, triangles = [], []
        offset = 0
        for part in parts:
            with np.load(SOLIDS/part["file"]) as mesh:
                points.append(mesh["points"])
                triangles.append(mesh["triangles"]+offset)
                offset += len(points[-1])
        pts,tris = np.concatenate(points),np.concatenate(triangles)
        name = f"{side}_{group}_{material}.npz"
        np.savez(OUT/name,points=pts,triangles=tris)
        records.append({"group":group,"material":material,"mesh":name,"triangles":len(tris),
                        "shells":[p["id"] for p in parts]})
        print(side,group,material,len(parts),len(tris))
    assert sum(item["triangles"] for item in records)==sum(item["triangles"] for item in inventory)
    return records


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    groups = {side:group_side(side) for side in ("near","far")}
    (OUT/"groups.json").write_text(json.dumps(groups),encoding="utf-8")
