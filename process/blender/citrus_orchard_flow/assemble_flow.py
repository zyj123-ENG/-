"""Combine the confirmed picking animation with both orchard vehicle routes."""

import json
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector


HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE),str(HERE.parent/"citrus_pick_blender"),
                str(HERE.parent/"citrus_chassis_rough")]
from make_rough_blender import animate_rough, load_group_assets, make_side, palette
from orchard_set import plant_rows
from route_model import CART_DOCK_X, DRIVE_END, FPS, LAST, PICK_OFFSET, pick_frame
from scene_common import aim, camera, collection, frame_key


STEM_OBJECTS = {
    "采摘枝条","结果短枝","结果短枝｜叶片","邻果｜保留在枝条",
    "枝端果柄｜弯曲段","枝端果柄｜分离端",
}
CLOSE_CAMERAS = ("夹紧、扭转与断柄","贴近箱口放果","舵机开闸与落果")
FRUIT_NAMES = ("本次采摘柑橘","箱内已采果 A","箱内已采果 B")
DEPART = pick_frame(363)


def all_curves(action):
    for layer in action.layers:
        for strip in layer.strips:
            for channelbag in strip.channelbags:
                yield from channelbag.fcurves


def shift_confirmed_animation(scene):
    # Capture the settled fruit positions before rescheduling the docked frame.
    scene.frame_set(363)
    settled = {}
    for name in FRUIT_NAMES:
        obj = bpy.data.objects[name]
        settled[name] = (obj.matrix_world.translation-Vector((CART_DOCK_X,0,0)),
                         obj.matrix_world.to_quaternion().copy())
    for action in list(bpy.data.actions):
        for curve in all_curves(action):
            for point in curve.keyframe_points:
                old_frame = point.co.x
                delta = pick_frame(old_frame)-old_frame
                left, right = point.handle_left.x,point.handle_right.x
                point.co.x = old_frame+delta
                point.handle_left.x = left+delta
                point.handle_right.x = right+delta
            curve.update()
    return settled


def keep_original_twig(scene):
    env = next(c for c in scene.collection.children if c.name.startswith("05 果园"))
    for obj in list(env.objects):
        if obj.name in STEM_OBJECTS:
            continue
        if obj.parent is not None and obj.parent.name=="邻果｜保留在枝条":
            continue
        bpy.data.objects.remove(obj,do_unlink=True)
    env.name = "05 柑橘树行与果园土路"
    return env


def mount_road_suspension(routes):
    root = bpy.data.objects["采摘车车架｜世界基准"]
    for index in (1,2):
        obj = next(o for o in bpy.context.scene.objects if o.name.startswith(f"{index:03d} | "))
        mesh = obj.data
        bpy.data.objects.remove(obj,do_unlink=True)
        if mesh.users==0:
            bpy.data.meshes.remove(mesh)
    mount_coll = collection("08 La、Lh 联动悬架与四个独立舵轮")
    materials = palette()
    colors = {
        "La":(.070,.282,.366),
        "Lc":(.173,.338,.398),
        "Ld":(.173,.338,.398),
        "Li":(.236,.371,.193),
        "Le":(.236,.371,.193),
        "Lh":(.478,.216,.083),
        "Lg":(.248,.240,.291),
        "Lk":(.248,.240,.291),
    }
    for name,rgb in colors.items():
        materials[name].diffuse_color = (*rgb,1.)
    assets = load_group_assets(materials)
    rigs = {side:make_side(side,root,mount_coll,assets,materials,False)
            for side in ("near","far")}
    animate_rough(root,rigs,{},routes["picker"],"moving")
    return root


def cart_actions(routes,settled):
    cart = bpy.data.objects["接货车移动"]
    wheels = [o for o in cart.children if o.name.startswith("接货车轮轴")]
    assert len(wheels)==4
    cart.animation_data_clear()
    for wheel in wheels:
        wheel.animation_data_clear()
    keys = routes["cart"]
    for row in keys:
        frame,pitch = row["frame"],row["pitch"]
        frame_key(cart,"location",frame,(row["x"],0,row["z"]))
        frame_key(cart,"rotation_euler",frame,(0.,-pitch,0.))
        for wheel in wheels:
            axle = 0 if wheel.location.x<0 else 1
            frame_key(wheel,"rotation_euler",frame,(0,row["roll"][axle],0))
    for name in FRUIT_NAMES:
        obj = bpy.data.objects[name]
        fz = next(f for f in all_curves(obj.animation_data.action)
                  if f.data_path=="location" and f.array_index==2)
        for point in fz.keyframe_points:
            if pick_frame(300)<=point.co.x<DEPART:
                amount = min(1.,max(0.,(.125-point.co.y)/.031))
                offset = routes["level_bias"]*amount**2*(3-2*amount)
                point.co.y += offset
        fz.update()
        position, rotation = settled[name]
        for row in keys[DEPART-1:]:
            frame,pitch = row["frame"],row["pitch"]
            host = Matrix.Rotation(-pitch,4,"Y")
            host.translation = Vector((row["x"],0,row["z"]))
            frame_key(obj,"location",frame,host@position)
            frame_key(obj,"rotation_quaternion",frame,host.to_quaternion()@rotation)
    return cart


def reset_cameras(scene):
    coll = next(c for c in scene.collection.children if c.name.startswith("06 镜头"))
    preserved = {name:bpy.data.objects[name] for name in CLOSE_CAMERAS}
    for obj in list(coll.objects):
        if obj.name not in preserved:
            bpy.data.objects.remove(obj,do_unlink=True)
    scene.timeline_markers.clear()
    return coll,preserved


def marker(scene, camera_obj, title, frame):
    key = scene.timeline_markers.new(title,frame=frame)
    key.camera = camera_obj


def follow_cam(name, tracks, first, last, offset_a, offset_b, aim_a, aim_b,
               lens, coll, ortho=None):
    steps = list(range(first,last,3))+[last]
    direction_a,direction_b = Vector(offset_a),Vector(offset_b)
    look_a,look_b = Vector(aim_a),Vector(aim_b)
    cam = camera(name,(0,0,1),(0,0,0),coll,lens=lens,ortho=ortho)
    for frame in steps:
        fraction = (frame-first)/max(1,last-first)
        eased = fraction*fraction*(3-2*fraction)
        tracked = Vector((tracks[frame]["x"],0,0))
        pos = tracked+direction_a.lerp(direction_b,eased)
        look = tracked+look_a.lerp(look_b,eased)
        frame_key(cam,"location",frame,pos)
        aim(cam,look)
        cam.keyframe_insert("rotation_euler",frame=frame)
    return cam


def fixed_shot(name, coll, first,last, pos_a,aim_a,pos_b,aim_b,lens):
    obj = camera(name,pos_a,aim_a,coll,lens=lens)
    for frame,pos,look in ((first,pos_a,aim_a),(last,pos_b,aim_b)):
        frame_key(obj,"location",frame,pos)
        aim(obj,look)
        obj.keyframe_insert("rotation_euler",frame=frame)
    return obj


def sequence_cameras(scene,routes):
    coll,close = reset_cameras(scene)
    picker = {r["frame"]:r for r in routes["picker"]}
    for frame in range(DRIVE_END,LAST+1):
        picker[frame] = picker[DRIVE_END]
    cart = {r["frame"]:r for r in routes["cart"]}
    opening = follow_cam("果园小道｜整机驶入",picker,1,54,
                         (-1.77,-.31,1.36),(-1.70,-.36,1.23),
                         (-.01,.01,.338),(-.03,.015,.349),34,coll)
    scene.camera = opening
    marker(scene,opening,"驶入两行柑橘树之间",1)
    chase = follow_cam("贴地镜头｜悬架越过凸起和浅坑",picker,55,177,
                       (-.14,-.497,.379),(-.076,-.491,.379),
                       (-.028,0,.154),(-.023,0,.153),28,coll,ortho=1.00)
    marker(scene,chase,"路面起伏与悬架联动",55)
    arrival = follow_cam("沿小道减速到采摘树",picker,178,274,
                         (1.25,-.29,1.186),(1.19,-.315,1.115),
                         (-.136,.026,.305),(-.112,.028,.317),29,coll)
    marker(scene,arrival,"夹爪端向前到达采摘位",178)
    pull_in = fixed_shot("在果枝前停稳",coll,275,305,
                         (-.42,-1.149,.971),(-.175,.0,.369),
                         (-.48,-1.07,.914),(-.195,.0,.414),34)
    marker(scene,pull_in,"停稳并对准柑橘",PICK_OFFSET+1)
    marker(scene,close["夹紧、扭转与断柄"],"夹紧、扭转、果柄断开",pick_frame(32))
    swing = fixed_shot("J0 低位回转送果",coll,pick_frame(111),pick_frame(181),
                       (-.27,-1.275,1.116),(-.063,0,.406),
                       (-.18,-1.28,1.164),(.031,0,.413),29)
    marker(scene,swing,"J0 回转送果",pick_frame(111))
    marker(scene,close["贴近箱口放果"],"贴近箱口松爪落果",pick_frame(182))
    follow = follow_cam("接货小车从小道驶来",cart,502,579,
                        (-.66,-.34,.405),(-.72,-.42,.416),
                        (-.025,0,.097),(-.035,0,.105),39,coll)
    marker(scene,follow,"接货小车沿原小道驶来",502)
    dock = fixed_shot("两车靠近与对接",coll,580,613,
                       (1.23,-1.07,.697),(.585,0,.232),
                       (1.02,-.960,.636),(.44,-.025,.219),31)
    marker(scene,dock,"接货车对准箱底闸口",580)
    marker(scene,close["舵机开闸与落果"],"舵机旋开挡板，柑橘落入托盘",pick_frame(285))
    departing = fixed_shot("接货车载果沿小道驶离",coll,pick_frame(354),LAST,
                            (.195,-1.65,1.238),(.291,0,.281),
                            (.37,-1.72,1.315),(.591,0,.261),33)
    marker(scene,departing,"闸门回位，接货车载果离开",pick_frame(354))
    for text,frame in (
        ("采摘车停稳",DRIVE_END),("果柄断开",pick_frame(92)),("果实入箱",pick_frame(207)),
        ("接货车到位",pick_frame(287)),("箱底舵机开闸",pick_frame(300)),
    ):
        scene.timeline_markers.new(text,frame=frame)


def configure(scene):
    scene.name = "果园小道｜驶入越障、扭摘入箱与双车卸果"
    scene.frame_start,scene.frame_end = 1,LAST
    scene.render.fps = FPS
    scene.render.resolution_x,scene.render.resolution_y = 1280,720
    scene.render.resolution_percentage = 100
    scene.render.filepath = "//果园流程预览/"
    scene.render.engine = "BLENDER_WORKBENCH"
    scene.render.image_settings.file_format = "PNG"
    scene.display.render_aa = "FXAA"
    scene.display.shading.color_type = "MATERIAL"
    scene.display.shading.show_cavity = True
    scene.display.shading.shadow_intensity = .29
    scene.display.shading.studio_light = "paint.sl"
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.view_settings.exposure = .36
    scene.world.color = (.38,.50,.62)
    scene["动线"] = "采摘车以夹爪端为车头，沿柑橘树行之间的小路通过凸起与浅坑，减速停在目标果枝旁。"
    scene["设备配合"] = "J0 转送到低位箱口，松爪收果。接货小车沿同一路面到达后方，从舵机挡板下方接果。"
    scene["接触模型"] = "低速运动学演示。采摘车按实测孔心闭环求解，接货车由前后车轴的几何支撑求解车身姿态。"


def assemble(destination):
    scene = bpy.context.scene
    routes = json.loads((HERE/"orchard_routes.json").read_text(encoding="utf-8"))
    settled = shift_confirmed_animation(scene)
    configure(scene)
    env = keep_original_twig(scene)
    mount_road_suspension(routes)
    print("Replaced the STEP's merged chassis with the jointed chassis",flush=True)
    cart_actions(routes,settled)
    plant_rows(env,routes["level_bias"])
    sequence_cameras(scene,routes)
    scene.frame_set(1)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=="VIEW_3D":
                area.spaces.active.region_3d.view_perspective="CAMERA"
                area.spaces.active.shading.color_type="MATERIAL"
                area.spaces.active.overlay.show_extras=False
    bpy.ops.object.select_all(action="DESELECT")
    destination.parent.mkdir(parents=True,exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(destination),compress=True)


if __name__=="__main__":
    assemble(Path(sys.argv[sys.argv.index("--")+1]).resolve())
