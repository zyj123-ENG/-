"""Build the movable and locked chassis scenes from STEP-derived bodies."""

import json
import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector


HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
sys.path.insert(0,str(HERE.parent/"citrus_pick_blender"))
from scene_common import (
    box, cad_mesh, camera, collection, color_material, cylinder, frame_key,
    load_robot, material, pivot, set_shade_workbench,
)
from rough_kinematics import (
    AXLE_DIRECTIONS, BUMP, DIP, DRIVE_START, FORWARD_X, FPS, FRAMES, GROUP_PIVOTS,
    PINS, ROAD_LIMITS, STEER_AXIS, STEER_LINES_MM, TRAVEL_START, WHEEL_GROUPS,
    WHEELS_MM, road_height,
)


GROUP_NAMES = {
    "La":"La 主摇臂与右侧固连延伸段","Lb":"Lb 车架固定铰座",
    "Lc":"Lc 左内侧上连杆","Ld":"Ld 右内侧上连杆",
    "Le":"Le 右三孔三角板","Lf":"Lf 右外侧连杆","Lg":"Lg 右轮端平行连杆",
    "Lh":"Lh 双轮摇臂","Li":"Li 左三孔三角板",
    "Lj":"Lj 左外侧连杆","Lk":"Lk 左轮端平行连杆",
}
TAGS = {"near":"近侧","far":"远侧","left":"车头舵轮","middle":"中间全向轮","right":"果箱端舵轮"}
PANEL_HEIGHT = 318


def palette():
    rgb = {
        "La":(.045,.37,.55),"Lb":(.45,.56,.63),"Lc":(.16,.37,.50),
        "Ld":(.16,.37,.50),"Le":(.22,.48,.18),"Lf":(.37,.45,.53),
        "Lg":(.34,.30,.43),"Lh":(.62,.22,.067),"Li":(.22,.48,.18),
        "Lj":(.37,.45,.53),"Lk":(.34,.30,.43),"yard":(.255,.30,.32),
        "metal":(.53,.58,.61),"rubber":(.043,.047,.051),"roller":(.083,.09,.096),
        "fastener":(.26,.34,.39),"yaw":(.28,.38,.43),"mount":(.47,.52,.57),
        "stator":(.22,.28,.33),"carbon":(.082,.095,.10),"box":(.095,.20,.157),
        "gate":(.87,.48,.057),"road":(.52,.45,.34),"slab":(.43,.40,.355),
        "crest":(.67,.44,.275),"trough":(.35,.43,.47),
        "edge":(.74,.73,.66),"green":(.072,.73,.31),"red":(.96,.12,.053),
        "amber":(1.0,.59,.105),
    }
    return {k:color_material(f"展示材质｜{k}",v) for k,v in rgb.items()}


def pose_scene(scene, name):
    scene.name = name
    scene.frame_start = 1
    scene.frame_end = FRAMES
    scene.render.fps = FPS
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.resolution_percentage = 100
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.file_format = "PNG"
    scene.render.filepath = "//越障预览/"
    set_shade_workbench(scene)
    scene.display.shading.color_type = "MATERIAL"
    scene.display.render_aa = "FXAA"
    scene.display.shading.studio_light = "paint.sl"
    scene.display.shading.shadow_intensity = .32
    world = bpy.data.worlds.new(name+"｜背景")
    world.color = (.205,.275,.35)
    scene.world = world
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.view_settings.exposure = .27
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.length_unit = "MILLIMETERS"


def mesh_object(name, mesh, parent, location, coll, mat):
    obj = bpy.data.objects.new(name,mesh)
    coll.objects.link(obj)
    obj.location = location
    obj.parent = parent
    material(obj,mat)
    return obj


def load_group_assets(materials):
    result = {}
    path = HERE/"groups"
    manifest = json.loads((path/"groups.json").read_text(encoding="utf-8"))
    for side, records in manifest.items():
        result[side] = []
        for record in records:
            mesh = cad_mesh(f"{side} {record['group']} {record['material']}",path/record["mesh"])
            result[side].append((record,mesh,materials[record["material"]]))
    return result


def append_vehicle_body(coll,root,materials,template):
    if template is not None:
        source, old_root = template
        clones = {}
        parent_map = {old_root:root}
        for index, original in source.items():
            obj = original.copy()
            coll.objects.link(obj)
            obj.parent = parent_map[original.parent]
            obj.matrix_basis = original.matrix_basis
            parent_map[original] = obj
            clones[index] = obj
        return clones,root
    manifest = HERE.parent/"citrus_pick_blender"/"mesh"/"assembly.json"
    objects = load_robot(manifest,coll,root,skip=(1,2))
    for i,obj in objects.items():
        if obj.type != "MESH":
            continue
        name = obj["STEP product"]
        if i == 162:
            mat = materials["box"]
        elif i == 184:
            mat = materials["gate"]
        elif any(term in name for term in ("碳","壳","电机","图传")):
            mat = materials["carbon"]
        else:
            mat = materials["metal"]
        material(obj,mat)
    return objects,root


def shaft_angle(side):
    a = Vector(AXLE_DIRECTIONS[side]).normalized()
    target = Vector((0,1,0))
    s = Vector(STEER_AXIS).normalized()
    signed = math.atan2(s.dot(a.cross(target)),a.dot(target))
    return signed


def rest_point(point, side):
    x,y,z,*_ = point
    return Vector((x,-y if side=="near" else y,z))*.001


def steer_arrow(name, steering, coll, material_color, side):
    axis = Vector(STEER_AXIS).normalized()
    axle = Vector(AXLE_DIRECTIONS[side]).normalized()
    heading = axle.cross(axis).normalized()*FORWARD_X
    across = axis.cross(heading)
    roof = axis*.108
    plan = [(-.019,-.0036),(.031,-.0036),(.031,-.013),
            (.055,0),(.031,.013),(.031,.0036),(-.019,.0036)]
    poly = [roof+heading*x+across*y for x,y in plan]
    points = poly + [p+axis*.0028 for p in poly]
    faces = [tuple(range(6,-1,-1)),tuple(range(7,14))]
    faces += [(i,(i+1)%7,(i+1)%7+7,i+7) for i in range(7)]
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points,[],faces)
    obj = mesh_object(name,mesh,steering,(0,0,0),coll,material_color)
    for frame, hidden in ((1,False),(DRIVE_START,True)):
        frame_key(obj,"hide_render",frame,hidden)
        frame_key(obj,"hide_viewport",frame,hidden)


def make_side(side,root,coll,group_assets,materials,show_arrows):
    sign = -1 if side=="near" else 1
    controls, origins = {},{}
    for name,pin in GROUP_PIVOTS.items():
        x,z = PINS[pin]
        origin = Vector((x,sign*.1665,z))
        controls[name] = pivot(f"{TAGS[side]}｜{GROUP_NAMES[name]}",origin,coll,root,size=.021)
        controls[name]["闭环铰点"] = pin
        origins[name] = origin
    for name in ("left","middle","right"):
        carrier = WHEEL_GROUPS[name]
        pos = rest_point(WHEELS_MM[name],side)
        if name == "middle":
            spinning_parent = controls[carrier]
            parent_origin = origins[carrier]
        else:
            steering_origin = rest_point(STEER_LINES_MM[name],side)
            steering = pivot(f"{TAGS[side]}｜{TAGS[name]}舵向轴",
                             steering_origin-origins[carrier],coll,controls[carrier],size=.018)
            steering.rotation_mode = "AXIS_ANGLE"
            steering["运动"] = "沿舵向电机轴独立转向"
            controls[name+"_yaw"] = steering
            origins[name+"_yaw"] = steering_origin
            controls[name+"_mount"] = controls[carrier]
            origins[name+"_mount"] = origins[carrier]
            if show_arrows and side=="near":
                steer_arrow(f"{TAGS[name]}｜朝向箭头",steering,coll,materials["amber"],side)
            spinning_parent,parent_origin = steering,steering_origin
        wheel = pivot(f"{TAGS[side]}｜{TAGS[name]}滚动轴",
                      pos-parent_origin,coll,spinning_parent,size=.019)
        wheel.rotation_mode = "AXIS_ANGLE"
        wheel["名义滚动半径 mm"] = WHEELS_MM[name][-1]
        controls[name+"_spin"] = wheel
        origins[name+"_spin"] = pos
    for record,mesh,mat in group_assets[side]:
        group = record["group"]
        obj = mesh_object(f"{TAGS[side]}｜{group}｜{record['material']}",
                          mesh,controls[group],-origins[group],coll,mat)
        obj["源 CAD 曲面编号"] = ",".join(map(str,record["shells"]))
    return controls,origins


def test_track(coll,materials):
    xs = np.linspace(*ROAD_LIMITS,785)
    zs = road_height(xs)
    y = .352
    z0 = -.080
    verts = []
    faces = []
    material_keys = ("road","slab","crest","trough")
    indices = []
    for x,z in zip(xs,zs):
        verts += [(x,-y,z),(x,y,z),(x,-y,z0),(x,y,z0)]
    for i,x in enumerate(xs[:-1]):
        k = i*4
        color_index = 0
        if abs(x-BUMP[0]) < BUMP[1]:
            color_index = 2
        elif abs(x-DIP[0]) < DIP[1]:
            color_index = 3
        faces.extend(((k,k+4,k+5,k+1),(k+2,k+6,k+4,k),(k+1,k+5,k+7,k+3)))
        indices.extend((color_index,color_index if color_index else 1,
                        color_index if color_index else 1))
    faces.extend(((0,1,3,2),tuple((len(xs)-1)*4+j for j in (0,2,3,1))))
    indices.extend((1,1))
    mesh = bpy.data.meshes.new("两侧同高的试验路面")
    mesh.from_pydata(verts,[],faces)
    obj = bpy.data.objects.new("试验路｜45 mm 凸起与 33 mm 浅坑",mesh)
    coll.objects.link(obj)
    for key in material_keys:
        mesh.materials.append(materials[key])
    for poly,color_id in zip(mesh.polygons,indices):
        poly.material_index = color_id
    obj.color = materials["road"].diffuse_color
    box("实验台基座",coll,((xs[0]+xs[-1])*.5,0,-.104),
        (xs[-1]-xs[0]+.11,.785,.048),materials["yard"],bevel=.009)
    verts,faces = [],[]
    for side in (-1,1):
        for index,(x,z) in enumerate(zip(xs,zs)):
            verts.extend(((x,side*.343,z+.001),(x,side*.333,z+.001)))
            i=len(verts)-2
            if index:
                faces.append((i-2,i,i+1,i-1))
    mesh = bpy.data.meshes.new("同一路面边缘线")
    mesh.from_pydata(verts,[],faces)
    mesh_object("试验路缘线",mesh,None,(0,0,0),coll,materials["edge"])


def contact_guides(coll,materials):
    markers = {}
    for name in WHEELS_MM:
        green = cylinder(TAGS[name]+"｜接地点",coll,(0,0,0),.0055,.0015,
                         materials["green"],axis=(0,1,0),sides=24)
        line = cylinder(TAGS[name]+"｜离地间隙",coll,(0,0,0),.0025,1.,
                        materials["red"],sides=16)
        end = cylinder(TAGS[name]+"｜间隙上端",coll,(0,0,0),.0046,.0015,
                       materials["red"],axis=(0,1,0),sides=20)
        foot = cylinder(TAGS[name]+"｜间隙下端",coll,(0,0,0),.0039,.0015,
                        materials["red"],axis=(0,1,0),sides=20)
        markers[name] = (green,line,end,foot)
    return markers


def animate_contact(guide,wheel,frame):
    gap = max(0.,wheel["gap"])
    x,z = wheel["contact"]
    y = -.371
    green,line,end,foot = guide
    frame_key(green,"location",frame,(x,y,z+.0035))
    frame_key(foot,"location",frame,(x,y,z+.002))
    frame_key(end,"location",frame,(x,y,z+gap+.002))
    frame_key(line,"location",frame,(x,y,z+gap*.5+.002))
    frame_key(line,"scale",frame,(1,1,max(.001,gap)))
    is_open = gap>.001
    for part in guide:
        hidden = (frame < DRIVE_START or (is_open if part==green else not is_open))
        frame_key(part,"hide_render",frame,hidden)
        frame_key(part,"hide_viewport",frame,hidden)


def animate_rough(root,rigs,markers,rows,phase):
    axis = Vector(STEER_AXIS).normalized()
    for row in rows:
        frame = row["frame"]
        phase_pose = row[phase]
        frame_key(root,"location",frame,(row["x"],0,phase_pose["lift"]))
        frame_key(root,"rotation_euler",frame,(0,-row["pitch"],0))
        root["La 摆角（度）"] = math.degrees(phase_pose["alpha"])
        root["Lh 相对 La 摆角（度）"] = math.degrees(phase_pose["beta"])
        for prop in ("La 摆角（度）","Lh 相对 La 摆角（度）"):
            root.keyframe_insert(data_path=f'["{prop}"]',frame=frame)
        for side,(controls,origins) in rigs.items():
            for name,(x,z,angle) in phase_pose["links"].items():
                frame_key(controls[name],"location",frame,(x,origins[name].y,z))
                frame_key(controls[name],"rotation_euler",frame,(0,-angle,0))
            for i,name in enumerate(("left","right")):
                yaw = shaft_angle(side)+math.radians(row["steering"][i])
                frame_key(controls[name+"_yaw"],"rotation_axis_angle",frame,(yaw,*axis))
            for name,wheel in phase_pose["wheels"].items():
                axle = (0,1,0) if name=="middle" else AXLE_DIRECTIONS[side]
                frame_key(controls[name+"_spin"],"rotation_axis_angle",frame,
                          (wheel["roll"],*axle))
        for name,guide in markers.items():
            animate_contact(guide,phase_pose["wheels"][name],frame)


def make_cameras(scene,coll,rows,show_intro):
    x0 = TRAVEL_START
    lead = FORWARD_X*.032
    wide = camera("越障跟拍｜侧视", (x0+lead,-2.3,.111),
                  (x0+lead,0,.111),coll,ortho=1.28)
    for row in rows:
        frame_key(wide,"location",row["frame"],(row["x"]+lead,-2.3,.111))
    scene.camera = wide
    shot = scene.timeline_markers.new("同一试验路面｜对照从这里开始",frame=DRIVE_START)
    shot.camera = wide
    if show_intro:
        focus = camera("舵轮转角特写", (x0+FORWARD_X*.57,-1.23,.65),
                       (x0+FORWARD_X*.006,-.04,.169),coll,ortho=.95)
        opening = scene.timeline_markers.new("独立舵向轴转动",frame=1)
        opening.camera = focus
        scene.camera = focus
    for title,frame in (("凸起段",95),("浅坑段",186),("恢复平地",304)):
        scene.timeline_markers.new(title,frame=frame)


def build_scene(scene,phase,materials,assets,motion,vehicle_template=None):
    bpy.context.window.scene = scene
    name = "01 本方案｜悬架活动" if phase=="moving" else "02 对照工况｜悬架锁定"
    pose_scene(scene,name)
    body_coll = collection("01 原始 STEP 车身")
    moving_coll = collection("02 两侧独立悬架件")
    road_coll = collection("03 同高双轮道")
    contact_coll = collection("04 轮地间隙标记")
    camera_coll = collection("05 镜头")
    root = pivot("车架运动基准｜Lb 固定在此", (0,0,0),moving_coll,size=.04)
    template = append_vehicle_body(body_coll,root,materials,vehicle_template)
    rigs = {side:make_side(side,root,moving_coll,assets,materials,phase=="moving")
            for side in ("near","far")}
    test_track(road_coll,materials)
    markers = contact_guides(contact_coll,materials)
    animate_rough(root,rigs,markers,motion,phase)
    make_cameras(scene,camera_coll,motion,phase=="moving")
    scene["验证方式"] = "同一路线、同一纵向速度和同一车架俯仰参考。以轮廓几何计算轮地接触间隙。"
    scene["悬架约束"] = "单侧 La 绕 Lb 下轴，Lh 相对 La 绕共轴铰点摆动。孔位来自 STEP，四个闭环逐帧求解。"
    scene["左右轮道"] = "横向同高的两条轮道，使用对称工况。舵轮转向与车轮滚动分别设轴。"
    scene["路面"] = "凸起 45 mm，浅坑 33 mm。"
    scene["行驶方向"] = "夹爪端为车头，果箱位于车尾，先过凸起再过浅坑。"
    scene.frame_set(1)
    return template


def build(destination):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    moving_scene = bpy.context.scene
    materials = palette()
    assets = load_group_assets(materials)
    motion = json.loads((HERE/"rough_motion.json").read_text(encoding="utf-8"))["frames"]
    template = build_scene(moving_scene,"moving",materials,assets,motion)
    locked_scene = bpy.data.scenes.new("02 同路对照")
    build_scene(locked_scene,"locked",materials,assets,motion,template)
    bpy.context.window.scene = moving_scene
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=="VIEW_3D":
                area.spaces.active.region_3d.view_perspective = "CAMERA"
                area.spaces.active.shading.color_type = "MATERIAL"
                area.spaces.active.overlay.show_extras = False
    bpy.ops.object.select_all(action="DESELECT")
    destination.parent.mkdir(parents=True,exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(destination),compress=True)


if __name__ == "__main__":
    build(Path(sys.argv[sys.argv.index("--")+1]).resolve())
