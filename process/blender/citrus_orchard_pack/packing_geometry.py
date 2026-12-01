"""Build the receiving belt, singulator and transverse carton carrier on the cart."""

from math import atan2, cos, pi, sin, tau

import bpy

from packing_motion import (
    BELT_HALF_WIDTH, BELT_TOP, CHUTE_HEIGHT, CHUTE_TIP, FRONT_STOP, GUIDE,
    PACK_PITCH, PACK_X, POCKET_FLOOR, REAR_STOP, ROLLER_RADIUS, ROLLERS,
    STOP_HALF_THICKNESS, STOP_TIP_HEIGHT, smooth,
)
from scene_common import box, collection, color_material, cylinder, pivot


ROLLER_Z = BELT_TOP - ROLLER_RADIUS
BELT_RUN = ROLLERS[1] - ROLLERS[0]
LOOP_LENGTH = 2. * BELT_RUN + tau * ROLLER_RADIUS
BOX_X = (.142, .212)
BOX_Y = .095
LID_HEIGHT = .1115
LID_OPEN_ANGLE = 115. * pi / 180.
STOP_SWING = -97. * pi / 180.


def belt_path(distance):
    """Point and tangent angle on the upper run, drive roller, return and idler."""
    s = distance % LOOP_LENGTH
    x0, x1 = ROLLERS
    arc = pi * ROLLER_RADIUS
    if s < BELT_RUN:
        return x0 + s, BELT_TOP, 0.
    s -= BELT_RUN
    if s < arc:
        a = s / ROLLER_RADIUS
        return x1 + ROLLER_RADIUS * sin(a), ROLLER_Z + ROLLER_RADIUS * cos(a), a
    s -= arc
    if s < BELT_RUN:
        return x1 - s, ROLLER_Z - ROLLER_RADIUS, pi
    a = pi + (s - BELT_RUN) / ROLLER_RADIUS
    return x0 + ROLLER_RADIUS * sin(a), ROLLER_Z + ROLLER_RADIUS * cos(a), a


def mesh_object(name, coll, parent, verts, faces, mat):
    data = bpy.data.meshes.new(name)
    data.from_pydata(verts, [], faces)
    data.update()
    data.materials.append(mat)
    obj = bpy.data.objects.new(name, data)
    coll.objects.link(obj)
    obj.parent = parent
    return obj


def band(coll, parent, mat):
    verts, faces = [], []
    sections = 160
    for i in range(sections):
        x, z, angle = belt_path(LOOP_LENGTH * i / sections)
        for depth, side in ((0., -1), (0., 1), (.0016, 1), (.0016, -1)):
            verts.append((x - depth * sin(angle), side * BELT_HALF_WIDTH, z - depth * cos(angle)))
    for i in range(sections):
        a, b = 4 * i, 4 * ((i + 1) % sections)
        for k in range(4):
            n = (k + 1) % 4
            faces.append((a + k, b + k, b + n, a + n))
    return mesh_object("食品级双层环形输送带", coll, parent, verts, faces, mat)


def drive_markers(coll, parent, mat, strong):
    spots = []
    for i in range(24):
        verts, faces = [], []
        width = .0022 if i % 4 else .0040
        for side in (-1, 1):
            index = len(verts)
            start = -.5 * width - .001
            verts += [(start, side * .096, .00028), (start + width, side * .096, .00028),
                      (start + width + .002, side * .017, .00028), (start + .002, side * .017, .00028)]
            q = (index, index + 1, index + 2, index + 3)
            faces.append(q if side < 0 else q[::-1])
        slat = mesh_object(f"输送带纹路 {i + 1:02d}", coll, parent, verts, faces, mat if i % 4 else strong)
        slat["环带起始弧长 m"] = LOOP_LENGTH * (i + .5) / 24
        spots.append(slat)
    return spots


def guide_strip(name, coll, parent, side, z_bottom, z_top, width, mat):
    verts, faces = [], []
    for x, y in GUIDE:
        verts.extend(((x, side * y, z_bottom), (x, side * (y + width), z_bottom),
                      (x, side * (y + width), z_top), (x, side * y, z_top)))
    for i in range(len(GUIDE) - 1):
        a = 4 * i
        for k in range(4):
            n = (k + 1) % 4
            faces.append((a + k, a + n, a + n + 4, a + k + 4))
    n = len(verts)
    faces.extend(((0, 3, 2, 1), (n - 4, n - 3, n - 2, n - 1)))
    if side < 0:
        faces = [f[::-1] for f in faces]
    return mesh_object(name, coll, parent, verts, faces, mat)


def stopper(name, x, coll, root, accent, metal, teal):
    pivot_z = .126
    box(name + "｜外侧支座", coll, (x, .112, .088), (.018, .012, .080), teal,
        parent=root, bevel=.002)
    cylinder(name + "｜执行器", coll, (x, .121, pivot_z), .009, .013, metal,
             axis=(0, 1, 0), parent=root, sides=24)
    arm = pivot(name + "｜拨片转轴", (x, 0., pivot_z), coll, root, .006)
    cylinder(name + "｜拨片轴", coll, (0, .048, 0), .0029, .140, metal,
             axis=(0, 1, 0), parent=arm, sides=16)
    length = pivot_z - STOP_TIP_HEIGHT
    box(name + "｜软质挡片", coll, (0., 0., -length / 2),
        (2 * STOP_HALF_THICKNESS, .035, length), accent, parent=arm, bevel=.0013)
    return arm


def cup(coll, carton, y, fiber):
    verts = [(PACK_X, y, POCKET_FLOOR)]
    segments = 32
    for radius, rise in ((.009, 0.), (.017, .0018), (.023, .005), (.028, .013)):
        for index in range(segments):
            a = tau * index / segments
            slot = smooth((-cos(a) - .53) / .35)
            verts.append((PACK_X + radius * cos(a), y + radius * sin(a), POCKET_FLOOR + rise * (1. - slot)))
    faces = [(0, 1 + i, 1 + (i + 1) % segments) for i in range(segments)]
    for section in range(3):
        a = 1 + section * segments
        b = a + segments
        for i in range(segments):
            j = (i + 1) % segments
            faces.append((a + i, b + i, b + j, a + j))
    model = mesh_object("纸浆果托｜前侧开口", coll, carton, verts, faces, fiber)
    solid = model.modifiers.new("纸浆托厚度", "SOLIDIFY")
    solid.thickness = .0018
    for face in model.data.polygons:
        face.use_smooth = True


def lid_frame(coll, carrier, fiber, enamel, metal):
    hinge_x = BOX_X[1]
    hinge = pivot("果盒翻盖｜铰轴", (hinge_x, 0., LID_HEIGHT), coll, carrier, .008)
    depth = hinge_x - BOX_X[0]
    local_x = PACK_X - hinge_x
    verts, faces, vertex_ids = [], [], {}

    def vertex(x, y):
        xy = (round(x, 8), round(y, 8))
        if xy not in vertex_ids:
            vertex_ids[xy] = len(verts)
            verts.append((*xy, 0.))
        return vertex_ids[xy]

    for row in (-1, 0, 1):
        mid_y = row * PACK_PITCH
        span_low = mid_y + BOX_Y if row == -1 else .5 * PACK_PITCH
        span_high = BOX_Y - mid_y if row == 1 else .5 * PACK_PITCH
        corners = {atan2(y, x - local_x) % tau for x in (-depth, 0.) for y in (-span_low, span_high)}
        angles = sorted(corners | {tau * i / 32 for i in range(32)})
        outer, inner = [], []
        for angle in angles:
            u, v = cos(angle), sin(angle)
            half_x = -local_x if u > 0 else local_x + depth
            limit_y = span_high if v > 0 else span_low
            r_out = min(half_x / max(abs(u), 1e-8), limit_y / max(abs(v), 1e-8))
            outer.append(vertex(local_x + r_out * u, mid_y + r_out * v))
            inner.append(vertex(local_x + .0185 * u, mid_y + .0185 * v))
        for i in range(len(angles)):
            j = (i + 1) % len(angles)
            faces.append((outer[i], outer[j], inner[j], inner[i]))
    cover = mesh_object("果盒盖｜三个观察孔", coll, hinge, verts, faces, fiber)
    solid = cover.modifiers.new("扣盖厚度", "SOLIDIFY")
    solid.thickness = .0036
    solid.offset = -.35
    box("果盒盖前挡边", coll, (-depth + .001, 0, -.012), (.0030, .189, .026), fiber,
        parent=hinge, bevel=.0010)
    for side in (-1, 1):
        box("扣盖锁点", coll, (-depth - .001, side * .085, -.013), (.006, .012, .013), enamel,
            parent=hinge, bevel=.0014)
        cylinder("果盒盖铰链", coll, (0., side * .068, 0.), .0037, .023, metal,
                 axis=(0, 1, 0), parent=hinge, sides=20)
    return hinge


def carton_assembly(coll, root, teal, metal, accent, fiber, cup_mat, enamel):
    for x in (.160, .198):
        cylinder("果盒横移导杆", coll, (x, 0., .0455), .0027, .332, metal,
                 axis=(0, 1, 0), parent=root, sides=14)
        for side in (-1, 1):
            box("果盒导杆止挡", coll, (x, side * .166, .0475), (.012, .008, .012), teal,
                parent=root, bevel=.0018)
    box("果盒横移传动｜步进执行器", coll, (.179, .132, .047), (.014, .024, .013), accent,
        parent=root, bevel=.002)
    box("果盒横移传动｜底座", coll, (.176, 0., .049), (.068, .233, .006), teal,
        parent=root, bevel=.0024)
    shuttle = pivot("三工位果盒｜横向滑台", (0, 0, 0), coll, root, .010)
    box("滑台果盒托板", coll, (.177, 0., .054), (.069, .196, .005), metal,
        parent=shuttle, bevel=.0015)
    box("可取果盒｜底面", coll, (PACK_X, 0., .0547), (.070, .190, .004), fiber,
        parent=shuttle, bevel=.0018)
    box("果盒｜后壁", coll, (.209, 0., .083), (.006, .190, .051), fiber, parent=shuttle, bevel=.0016)
    box("果盒｜入果侧矮边", coll, (.143, 0., .058), (.005, .186, .009), fiber,
        parent=shuttle, bevel=.0012)
    for side in (-1, 1):
        box("果盒｜侧壁", coll, (.177, side * .092, .082), (.066, .006, .053), fiber,
            parent=shuttle, bevel=.0016)
        box("果盒｜分格隔板", coll, (.180, side * .5 * PACK_PITCH, .072), (.056, .005, .023), cup_mat,
            parent=shuttle, bevel=.0014)
        box("果盒｜把手", coll, (.179, side * BOX_Y, .080), (.031, .005, .007), enamel,
            parent=shuttle, bevel=.0015)
    for row in (-1, 0, 1):
        cup(coll, shuttle, row * PACK_PITCH, cup_mat)
    return shuttle, lid_frame(coll, shuttle, fiber, enamel, metal)


def build_cart(root):
    old = ("接货车主车架", "接货缓冲托盘底", "接货托盘侧壁", "托盘侧壁包边",
           "托盘防滑条", "托盘前壁", "托盘后壁")
    for obj in list(root.children):
        kind = obj.name.split('.')[0]
        if kind in old:
            bpy.data.objects.remove(obj, do_unlink=True)
        elif kind in ("防撞保险杠", "定位距离传感器", "定位状态灯") and obj.location.x > 0.:
            obj.location.x += .057
            obj.location.z += .024
    cart_coll = root.users_collection[0]
    cart_coll.name = "03 接货机器人｜连续输送与分果装盒"
    conveyor = collection("带式接料和单列导轨", cart_coll)
    output = collection("三工位果盒及滑台", cart_coll)
    teal = bpy.data.materials["接货车｜蓝绿喷涂"]
    enamel = bpy.data.materials["接货车｜暖白护板"]
    metal = bpy.data.materials["接货车｜轮毂"]
    rubber = color_material("接果带｜海松绿防滑胶", (.031, .145, .155), roughness=.84)
    stripe = color_material("接果带｜人字纹", (.117, .298, .302), roughness=.73)
    strong = color_material("接果带｜可见行进标记", (.180, .426, .402), roughness=.69)
    guides = color_material("导轨｜食品级聚合物", (.320, .444, .421), roughness=.37)
    silver = color_material("桥接滑槽｜拉丝铝", (.473, .548, .539), metallic=.59)
    accent = color_material("分果挡片｜琥珀色", (.850, .497, .114), roughness=.52)
    fiber = color_material("包装｜原色瓦楞纸", (.619, .462, .274), roughness=.78)
    cup_mat = color_material("包装｜纸浆果托", (.749, .656, .468), roughness=.84)

    box("接货车下车架", cart_coll, (0., 0., .029), (.292, .218, .013), teal,
        parent=root, bevel=.0025)
    for side in (-1, 1):
        box("输送机侧梁", conveyor, (-.006, side * .111, .051), (.288, .010, .023), teal,
            parent=root, bevel=.002)
        for x in (-.126, -.041):
            cylinder("导轨支点", conveyor, (x, side * .112, .071), .0034, .016, metal,
                     parent=root, sides=16)
        guide_strip("收窄并线导轨", conveyor, root, side, .0706, .0832, .0068, guides)
        guide_strip("收窄并线导轨｜亮边", conveyor, root, side, .0832, .0846, .0068, enamel)
    roller_axes = []
    for index, x in enumerate(ROLLERS):
        r = pivot("头部驱动滚筒" if index else "尾部张紧滚筒", (x, 0., ROLLER_Z), conveyor, root, .010)
        roller_axes.append(r)
        cylinder("铝合金滚筒", conveyor, (0, 0, 0), ROLLER_RADIUS - .0017, .215, silver,
                 axis=(0, 1, 0), parent=r, sides=48)
        for side in (-1, 1):
            cylinder("滚筒轴端", conveyor, (0, side * .114, 0), .006, .008, metal,
                     axis=(0, 1, 0), parent=r, sides=20)
            box("滚筒旋转标记", conveyor, (.0034, side * .1184, .0034), (.004, .001, .0020), accent,
                parent=r, bevel=.0003)
    band(conveyor, root, rubber)
    spots = drive_markers(conveyor, root, stripe, strong)
    x0, x1 = ROLLERS[1] + .0007, CHUTE_TIP
    z0, z1 = BELT_TOP + .00055, CHUTE_HEIGHT
    bridge = box("端部缓降滑槽", conveyor, ((x0 + x1) / 2, 0., (z0 + z1) / 2 - .001),
                 (((x1 - x0) ** 2 + (z1 - z0) ** 2) ** .5, .055, .0022), silver,
                 parent=root, bevel=.0006)
    bridge.rotation_euler.y = atan2(z0 - z1, x1 - x0)
    rear = stopper("上游分果", REAR_STOP, conveyor, root, accent, silver, teal)
    front = stopper("出口放行", FRONT_STOP, conveyor, root, accent, silver, teal)
    shuttle, lid = carton_assembly(output, root, teal, metal, accent, fiber, cup_mat, enamel)
    return roller_axes, spots, {"rear": rear, "front": front, "tray": shuttle, "lid": lid}
