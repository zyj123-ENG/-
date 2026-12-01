"""Build the editable Blender animation from the submitted robot assembly."""

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bpy
import numpy as np
from mathutils import Quaternion, Vector
from arm_geometry import JOINT_AXES, JOINT_CENTERS, RAIL_DIRECTION

from orchard_props import light_orchard, make_cart, make_orchard, orange, orchard_materials
from scene_common import (
    aim, cad_point, camera, collection, color_material, cylinder, frame_key, load_robot,
    material, matrix_parent, pivot, set_shade_workbench,
)


HERE = Path(__file__).resolve().parent
FPS = 20
LAST = 400
HOLD = 58
DETACH = 92
RELEASE = 207
CART_APPROACH = 223
CART_DOCK = 287
GATE_START = 300
GATE_OPEN = 330
GATE_HOLD = 347
GATE_CLOSED = 364
DEPART = 363
PICK = cad_point(4, 454.5, -107.2)
OUTLET = cad_point(-60.75, -43.07, 557.72)
BIN_UP = Vector((-.2489, 0, .9686)).normalized()
BIN_X = Vector((BIN_UP.z, 0, -BIN_UP.x))
BIN_Y = Vector((0, 1, 0))
TIRE_RADIUS = .033
DOCK_X = .452


def color_robot(objects):
    satin = color_material("采摘车｜缎面铝", (.43, .48, .50), metallic=.66, roughness=.35)
    anodized = color_material("采摘车｜岩灰阳极氧化", (.103, .155, .168),
                             metallic=.61, roughness=.47)
    dark = color_material("采摘车｜碳纤维板与电机壳", (.063, .072, .069),
                         metallic=.19, roughness=.48)
    rubber = color_material("采摘车｜深灰轮胎", (.027, .032, .028), roughness=.82)
    sleeve = color_material("采摘车｜柔性夹爪接触垫", (.70, .595, .405), roughness=.78)
    jaws = color_material("采摘车｜橙色夹爪基座", (.46, .091, .020),
                          metallic=.2, roughness=.42)
    bin_mat = color_material("采摘车｜墨绿果箱", (.099, .203, .153),
                             metallic=.18, roughness=.53)
    gate_mat = color_material("采摘车｜琥珀色旋转挡板", (.87, .435, .033),
                              metallic=.18, roughness=.42)
    for index, obj in objects.items():
        if obj.type != "MESH":
            continue
        name = obj["STEP product"]
        if index == 162:
            chosen = bin_mat
        elif index == 184:
            chosen = gate_mat
        elif index in (149,153):
            chosen = sleeve
        elif index in (154,157):
            chosen = jaws
        elif index in (1,2,3,141):
            chosen = anodized
        elif any(term in name for term in ("碳", "电机", "壳", "相机图传", "填充")):
            chosen = dark
        else:
            chosen = satin
        material(obj, chosen)

    for index in (1, 2):
        obj = objects[index]
        mesh = obj.data
        coords = np.empty((len(mesh.vertices), 3), dtype=np.float32)
        vertices = np.empty(len(mesh.loops), dtype=np.int32)
        mesh.vertices.foreach_get("co", coords.ravel())
        mesh.loops.foreach_get("vertex_index", vertices)
        centers = coords[vertices.reshape((-1, 3))].mean(axis=1)
        world = np.asarray(obj.matrix_world, dtype=np.float32)
        centers = centers @ world[:3, :3].T + world[:3, 3]
        x, y, z = centers.T
        indices = np.zeros(len(mesh.polygons), dtype=np.int32)
        mesh.materials.append(satin)
        mesh.materials.append(rubber)
        for center_x in (-.247, -.018, .230):
            radial = np.hypot(x-center_x, z-.053)
            wheel = (radial < .073) & (z < .106) & (abs(y) > .195)
            indices[wheel] = 1
            indices[wheel & (radial > .047)] = 2
        mesh.polygons.foreach_set("material_index", indices)


def rotate_axis(obj, axis, keys):
    obj.rotation_mode = "AXIS_ANGLE"
    axis = Vector(axis).normalized()
    for frame, deg in keys:
        frame_key(obj, "rotation_axis_angle", frame, (math.radians(deg), *axis))


def rig_picker(objects, root, coll):
    base_center, shoulder_center, elbow_center, wrist_center, roll_center = [
        Vector(center) for center in JOINT_CENTERS
    ]
    base = pivot("J0 回转轴｜树枝与果箱之间转送", base_center, coll, root)
    matrix_parent(objects[44], base)
    shoulder = pivot("J1 肩轴｜降低放果位置", shoulder_center-base_center, coll, base)
    for index in (59,60,61,62,63,64,65,68,79,80,81,82,83,103,104,109):
        matrix_parent(objects[index], shoulder)

    elbow = pivot("J3 肘轴｜采摘机械臂", elbow_center-shoulder_center, coll, shoulder)
    distal = (66,67,69,70,71,72,73,74,84,85,86,87,88,89,90,91,92,
              93,94,95,96,97,98,99,100,101,105,106,107,111,140,163)
    for index in distal:
        matrix_parent(objects[index], elbow)
    wrist = pivot("腕部俯仰轴｜向果箱放果", wrist_center-elbow_center, coll, elbow)
    for index in (112, 113):
        matrix_parent(objects[index], wrist)
    roll = pivot("末端旋转轴｜夹紧后扭摘", roll_center-wrist_center, coll, wrist)
    for index in (114,115,140):
        matrix_parent(objects[index], roll)
    grip_center = pivot("夹持中心｜果实跟随参考", PICK-roll_center, coll, roll, .012)

    high = pivot("夹爪上滑块", (0,0,0), coll, roll, .019)
    low = pivot("夹爪下滑块", (0,0,0), coll, roll, .019)
    for index in (148,149,154,156,159):
        matrix_parent(objects[index], high)
    for index in (150,153,155,157,158):
        matrix_parent(objects[index], low)
    gear = pivot("夹爪齿轮轴", cad_point(38.22,465.22,-62.97)-roll_center, coll, roll, .014)
    matrix_parent(objects[142], gear)

    gate = pivot("舵机轴｜箱底旋转挡板", OUTLET, coll, root, .022)
    for index in (183,184):
        matrix_parent(objects[index], gate)

    poses = json.loads((HERE/"twist_arm_plan.json").read_text(encoding="utf-8"))
    for joint_index, co in enumerate((base,shoulder,elbow,wrist,roll)):
        rotate_axis(co, JOINT_AXES[joint_index],
                    [(frame, angles[joint_index]) for frame, angles in poses])
    slide_direction = Vector(RAIL_DIRECTION)
    grip_keys = [(1,.024),(45,.024),(HOLD,.0090),(205,.0090),(206,.010),
                 (RELEASE,.0245),(208,.0324),(228,.0324),(240,.017),(LAST,.017)]
    for frame, stroke in grip_keys:
        frame_key(high,"location",frame,slide_direction*stroke)
        frame_key(low,"location",frame,-slide_direction*stroke)
    rotate_axis(gear, (.987,.126,.105),
                [(frame,-math.degrees(stroke/.018)) for frame, stroke in grip_keys])
    rotate_axis(gate, BIN_UP,
                [(1,0),(GATE_START,0),(GATE_OPEN,-109),(GATE_HOLD,-109),
                 (GATE_CLOSED,0),(LAST,0)])
    return grip_center, gate


def animate_cart(root, wheels):
    positions = [(1,1.65), (CART_APPROACH,1.65), (CART_APPROACH+16,1.50), (CART_DOCK,DOCK_X),
                 (DEPART,DOCK_X), (LAST,1.27)]
    for frame, x in positions:
        frame_key(root, "location", frame, (x,0,0))
        for wheel in wheels:
            frame_key(wheel, "rotation_euler", frame, (0,(x-1.65)/TIRE_RADIUS,0))


def bin_coordinates(position):
    rel = position - OUTLET
    return Vector((rel.dot(BIN_X), rel.y, rel.dot(BIN_UP)))


def from_bin(position):
    return OUTLET + BIN_X*position.x + BIN_Y*position.y + BIN_UP*position.z


BIN_PLANES = (
    (Vector((1,0,1/3)).normalized(), -.050/Vector((1,0,1/3)).length),
    (Vector((-1,0,0)), -.048),
    (Vector((0,1,0)), .014),
    (Vector((0,-1,0)), -.2126),
)


def plane_contact(position, velocity, normal, plane_offset, radius, bounce, friction):
    penetration = plane_offset + radius - position.dot(normal)
    if penetration > 0:
        position += normal * penetration
        normal_speed = velocity.dot(normal)
        if normal_speed < 0:
            velocity -= normal * normal_speed * (1 + bounce)
            tangent = velocity - normal * velocity.dot(normal)
            velocity -= tangent * friction


def advance_fruit(state, gate_angle, cart_x, step_seconds):
    r = state["radius"]
    gravity = Vector((-9.81*BIN_X.z, 0, -9.81*BIN_UP.z))
    cos_gate, sin_gate = math.cos(gate_angle), math.sin(gate_angle)
    dt = step_seconds / 10
    for _ in range(10):
        position, velocity = state["position"], state["velocity"]
        velocity += (gravity if not state["below"] else Vector((0,0,-9.81))) * dt
        position += velocity*dt
        if not state["below"]:
            if -r < position.z < .301 + r:
                for normal, offset in BIN_PLANES:
                    plane_contact(position,velocity,normal,offset,r,.25,.10)
                gate_x = position.x*cos_gate + position.y*sin_gate
                gate_y = -position.x*sin_gate + position.y*cos_gate
                if -.051-r*.22 <= gate_x <= .049+r*.22 and -.015 <= gate_y <= .214:
                    plane_contact(position,velocity,Vector((0,0,1)),.002,r,.22,.34)
            elif position.z <= -r:
                state["position"] = from_bin(position)
                state["velocity"] = BIN_X*velocity.x + BIN_Y*velocity.y + BIN_UP*velocity.z
                state["below"] = True
        else:
            in_tray = cart_x-.149-r < position.x < cart_x+.148+r and abs(position.y) < .12+r
            if in_tray:
                plane_contact(position,velocity,Vector((0,0,1)),.065,r,.22,.36)
                if position.z < .103+r:
                    for normal, offset in (
                        (Vector((1,0,0)),cart_x-.144), (Vector((-1,0,0)),-cart_x-.144),
                        (Vector((0,1,0)),-.112), (Vector((0,-1,0)),-.112),
                    ):
                        plane_contact(position,velocity,normal,offset,r,.25,.23)
            else:
                plane_contact(position,velocity,Vector((0,0,1)),0,r,.21,.27)


def align_segment(segment, start, end, rest_length, frame):
    delta = end-start
    frame_key(segment, "location", frame, (start+end)*.5)
    frame_key(segment, "rotation_quaternion", frame, delta.to_track_quat("Z","Y"))
    frame_key(segment, "scale", frame, (1,1,delta.length/rest_length))


def animate_stem(scene, coll, twig_info, grip, stem_material):
    twig, anchor, rest_tip = twig_info
    first = cylinder("枝端果柄｜弯曲段", coll, rest_tip, .00165, 1., stem_material, sides=10)
    second = cylinder("枝端果柄｜分离端", coll, rest_tip, .00136, 1., stem_material, sides=10)
    for segment in (twig,first,second):
        segment.rotation_mode = "QUATERNION"
    stalk_offset = Vector((.0008,0,.0238))
    rest_contact = PICK + stalk_offset
    twig_length = (rest_tip-anchor).length
    flex_at_break = Vector((0,0,0))
    before_break = rest_contact-rest_tip
    for frame in range(1,DETACH+15):
        scene.frame_set(frame)
        if frame < HOLD:
            tip, contact = rest_tip, rest_contact
        elif frame < DETACH:
            contact = grip.matrix_world @ stalk_offset
            flex_at_break = (contact-rest_contact)*.51
            tip = rest_tip + flex_at_break
            before_break = contact-tip
        else:
            age = frame-DETACH
            rebound = math.exp(-age*.31)*math.cos(age*.53)
            tip = rest_tip + flex_at_break*rebound
            broken_end = before_break.normalized().lerp((rest_contact-rest_tip).normalized(),
                                                        min(1,age/8))
            contact = tip + broken_end*.012
        bend = min(1, (contact-rest_contact).length/.033) if frame < DETACH else .15
        mid = tip.lerp(contact,.51) + Vector((-.0011*bend,.0040*bend,0))
        align_segment(twig,anchor,tip,twig_length,frame)
        align_segment(first,tip,mid,1.,frame)
        align_segment(second,mid,contact,1.,frame)


def animate_oranges(scene, coll, grip, gate, cart, peel, stem):
    records = []
    fruit_data = [
        ("本次采摘柑橘", .022),
        ("箱内已采果 A", .0205),
        ("箱内已采果 B", .0215),
    ]
    states = []
    for index, (name, radius) in enumerate(fruit_data):
        fruit = orange(name, coll, PICK, radius, peel, stem)
        state = {
            "fruit": fruit, "radius": radius, "below": False, "velocity": Vector((0,0,0)),
            "position": Vector((-.050+radius, (.112,.051,.173)[index], .002+radius)),
        }
        states.append(state)
        fruit.rotation_mode = "QUATERNION"
    previous_cart = 1.65
    for frame in range(1, LAST+1):
        scene.frame_set(frame)
        drop = grip.matrix_world.translation.copy()
        for index, state in enumerate(states):
            fruit = state["fruit"]
            if index == 0 and frame < HOLD:
                pos = PICK
            elif index == 0 and frame <= RELEASE:
                pos = drop
                if frame == RELEASE:
                    state["position"] = bin_coordinates(pos)
                frame_key(fruit,"rotation_quaternion",frame,grip.matrix_world.to_quaternion())
            elif frame > DEPART:
                if state["below"]:
                    state["position"].x += cart.location.x - previous_cart
                pos = state["position"] if state["below"] else from_bin(state["position"])
            else:
                dt = (.51 if GATE_START <= frame < GATE_OPEN+20 else 1) / FPS
                advance_fruit(state, gate.rotation_axis_angle[0], cart.location.x, dt)
                pos = state["position"] if state["below"] else from_bin(state["position"])
                if state["velocity"].length > .13:
                    velocity = state["velocity"] if state["below"] else BIN_X*state["velocity"].x
                    turn_axis = Vector((-velocity.y, velocity.x, 0))
                    if turn_axis.length > .005:
                        spin = Quaternion(turn_axis.normalized(), min(.6,turn_axis.length*dt/state["radius"]))
                        frame_key(fruit,"rotation_quaternion",frame,spin @ fruit.rotation_quaternion)
            frame_key(fruit,"location",frame,pos)
        if frame in (HOLD,76,DETACH,108,149,199,RELEASE,219,232,CART_DOCK,GATE_START,
                     GATE_START+9,GATE_START+17,GATE_OPEN+1,GATE_HOLD,DEPART,LAST):
            records.append({
                "frame":frame, "gate":round(math.degrees(gate.rotation_axis_angle[0]),2),
                "cart_x":round(cart.location.x,5),
                "fruits":[[round(v,5) for v in state["fruit"].location] for state in states],
                "cleared_hopper":[state["below"] for state in states],
            })
        previous_cart = cart.location.x
    (HERE/"motion_samples.json").write_text(json.dumps(records,indent=2),encoding="utf-8")
    return [state["fruit"] for state in states]


def set_cameras(scene, coll):
    shots = [
        ("果园作业全景",1,31,(-1.04,-1.59,.94),(-.205,.0,.374),
         (-.99,-1.49,.87),(-.218,.0,.39),40),
        ("夹紧、扭转与断柄",32,110,(-.536,-.840,.745),(-.296,-.045,.638),
         (-.498,-.746,.723),(-.280,-.066,.642),66),
        ("J0 回转送果",111,181,(.53,-1.72,1.11),(-.04,-.022,.421),
         (.58,-1.66,1.14),(.049,-.027,.429),37),
        ("贴近箱口放果",182,227,(.973,.087,.880),(.230,-.029,.477),
         (.899,.104,.845),(.241,-.012,.445),59),
        ("接货车驶入与对位",228,284,(1.05,-1.27,.665),(.586,.0,.285),
         (1.015,-1.24,.63),(.490,0,.248),44),
        ("舵机开闸与落果",285,353,(1.034,-.423,.288),(.398,-.007,.147),
         (.999,-.380,.300),(.407,-.006,.150),60),
        ("接货车运出",354,LAST,(1.30,-1.23,.703),(.482,0,.209),
         (1.72,-1.26,.724),(.864,0,.172),40),
    ]
    first = None
    for name, start, end, loc_a, target_a, loc_b, target_b, lens in shots:
        cam = camera(name, loc_a, target_a, coll, lens=lens)
        if first is None:
            first = cam
        for frame, pos, look in ((start,loc_a,target_a),(end,loc_b,target_b)):
            frame_key(cam,"location",frame,pos)
            aim(cam,look)
            cam.keyframe_insert("rotation_euler",frame=frame)
        marker = scene.timeline_markers.new(name,frame=start)
        marker.camera = cam
    scene.camera = first
    for name, frame in (("夹爪夹紧",HOLD),("末端开始扭转",65),("果柄扭断",DETACH),
                        ("松爪放果",RELEASE),("接货车到位",CART_DOCK),
                        ("舵机开启挡板",GATE_START),("接货车离开",DEPART)):
        scene.timeline_markers.new(name, frame=frame)


def configure_render(scene):
    set_shade_workbench(scene)
    scene.display.render_aa = "FXAA"
    scene.display.shading.studio_light = "paint.sl"
    scene.display.shading.shadow_intensity = .29
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.resolution_percentage = 100
    scene.render.fps = FPS
    scene.frame_start = 1
    scene.frame_end = LAST
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.length_unit = "MILLIMETERS"
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.view_settings.exposure = .54
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"


def build(destination):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = "柑橘扭摘、近箱口放果与双车交接"
    configure_render(scene)
    cad_coll = collection("01 采摘机器人｜原始 STEP 总装")
    rig_coll = collection("02 采摘机器人｜活动零件控制")
    cart_coll = collection("03 接货机器人｜托盘车")
    fruits_coll = collection("04 柑橘｜果实运动")
    orchard_coll = collection("05 果园作业环境")
    camera_coll = collection("06 镜头")
    light_coll = collection("07 照明")
    root = pivot("采摘车车架｜世界基准", (0,0,0), rig_coll, size=.032)
    objects = load_robot(HERE/"mesh"/"assembly.json",cad_coll,root)
    color_robot(objects)
    print("Loaded and colored original assembly", flush=True)
    grip, gate = rig_picker(objects, root, rig_coll)
    cart, wheels = make_cart(cart_coll)
    animate_cart(cart, wheels)
    materials = orchard_materials()
    twig_info = make_orchard(orchard_coll, PICK, materials)
    light_orchard(scene, light_coll)
    set_cameras(scene, camera_coll)
    animate_stem(scene, orchard_coll, twig_info, grip, materials[-1])
    animate_oranges(scene, fruits_coll, grip, gate, cart, materials[-2], materials[-1])
    scene["模型来源"] = "用户提交的总装.STEP。按毫米导入，保留原装配拆分。"
    scene["动画说明"] = "J0 回转转送，肩轴和腕轴协同压低放果位置。夹爪夹紧后的末端旋转带动果实，枝端果柄弯曲后分离。落果采用重力与近似接触运动。"
    scene["运动设定"] = "铰轴和导轨依据 STEP 几何定位。末端扭摘角度、布置与转动范围用于概念演示。"
    scene["演示果实"] = "连续跟踪本次采摘的一颗柑橘，箱内预置两颗已采果，三颗一起卸至接货车。"
    scene.frame_set(1)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.region_3d.view_perspective = "CAMERA"
                area.spaces.active.shading.color_type = "OBJECT"
                area.spaces.active.overlay.show_extras = False
    bpy.ops.object.select_all(action="DESELECT")
    destination.parent.mkdir(parents=True,exist_ok=True)
    scene.render.filepath = "//frames/"
    bpy.ops.wm.save_as_mainfile(filepath=str(destination), compress=True)
    print(f"Saved {destination}", flush=True)


if __name__ == "__main__":
    build(Path(sys.argv[sys.argv.index("--")+1]).resolve())
