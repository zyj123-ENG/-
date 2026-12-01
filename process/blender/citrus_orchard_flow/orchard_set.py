"""Build dirt, verges, and the two rows of citrus trees around the robots."""

import math
import random

import bpy
import numpy as np
from mathutils import Vector

from orchard_props import crown, leaf_batch, orchard_materials, solid_taper
from route_model import profile, terrain_surface
from scene_common import color_material


def mesh_object(name,vertices,faces,coll,materials,material_indices):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices,[],faces)
    mesh.update()
    obj = bpy.data.objects.new(name,mesh)
    coll.objects.link(obj)
    for mat in materials:
        mesh.materials.append(mat)
    for polygon,index in zip(mesh.polygons,material_indices):
        polygon.material_index = index
    return obj


def orchard_ground(coll,bias):
    soil_shades = (
        (.312,.214,.12),(.352,.249,.146),(.377,.272,.168),
        (.416,.305,.196),(.441,.334,.22),
    )
    verge_shades = ((.150,.173,.075),(.179,.201,.086),(.208,.228,.099))
    mats = [color_material(f"果园土色 {i+1}",rgb,roughness=.96)
            for i,rgb in enumerate((*soil_shades,*verge_shades))]
    xs = np.r_[np.linspace(-6.2,-.85,85,endpoint=False),
               np.linspace(-.85,4.30,611,endpoint=False),np.linspace(4.30,11.0,102)]
    ys = np.r_[np.linspace(-5.7,-1.22,13,endpoint=False),
               np.linspace(-1.22,1.22,74,endpoint=False),np.linspace(1.22,5.7,14)]
    xgrid,ygrid = np.meshgrid(xs,ys,indexing="ij")
    height = terrain_surface(xgrid,ygrid,bias)
    points = np.column_stack((xgrid.ravel(),ygrid.ravel(),height.ravel()))
    faces, assigned = [],[]
    width = len(ys)
    texture_height = profile(xs)*3.2
    for ix,x in enumerate(xs[:-1]):
        trail_edge = .451+.036*math.sin(3.8*x)+.014*math.sin(15.1*x)
        start = ix*width
        for iy,y in enumerate(ys[:-1]):
            j = start+iy
            faces.append((j,j+width,j+width+1,j+1))
            v = .52+.15*math.sin(2.5*x+5.3*y)+.10*math.sin(8.2*x-y*12.1)
            v += .06*math.cos(x*21.0+y*17.1)
            if abs(y) > trail_edge:
                label = 5+int(np.clip(v*3,0,2))
            else:
                wheel_track = math.exp(-((abs(y)-.244)/.067)**2)
                label = int(np.clip((v-.10*wheel_track+texture_height[ix])*5,0,4))
            assigned.append(label)
    obj = mesh_object("连续果园土路｜凸起、浅坑和平缓作业区",
                      points.tolist(),faces,coll,mats,assigned)
    for poly in obj.data.polygons:
        poly.use_smooth=True
    return obj


def grass_verges(coll,bias,rng):
    materials = [color_material(name,rgb,roughness=.89) for name,rgb in (
        ("草叶深绿",(.075,.13,.037)),("草叶暖绿",(.124,.195,.051)),
        ("草叶新绿",(.194,.251,.074)),
    )]
    verts,faces,indices = [],[],[]
    for _ in range(1170):
        x = rng.uniform(-3.3,5.7)
        side = rng.choice((-1,1))
        y = side*(.455 + rng.uniform(0,.86)**1.65)
        for j in range(rng.randint(2,5)):
            a = x+rng.uniform(-.024,.024)
            b = y+rng.uniform(-.021,.021)
            z = float(terrain_surface(a,b,bias))-.002
            spread = rng.uniform(.003,.010)
            high = rng.uniform(.016,.096)
            drift = rng.uniform(-.036,.036)
            i = len(verts)
            verts.extend(((a-spread,b,z),(a+spread,b,z),
                          (a+drift*.52+spread*.33,b+.012,z+high*.57),
                          (a+drift,b+.025,z+high),
                          (a+drift*.52-spread*.33,b+.012,z+high*.57)))
            faces.extend(((i,i+1,i+2,i+4),(i+2,i+3,i+4)))
            shade = rng.choices(range(3),weights=(3,5,2))[0]
            indices.extend((shade,shade))
    mesh_object("路缘草丛",verts,faces,coll,materials,indices)


def pebbles(coll,bias,rng):
    mats = [color_material("土路小石",(.35,.324,.285),roughness=.9),
            color_material("土路浅色碎石",(.49,.443,.37),roughness=.9),
            color_material("土路深色碎石",(.246,.218,.180),roughness=.95)]
    points,faces,inds = [],[],[]
    for _ in range(153):
        x = rng.uniform(-1.92,4.20)
        y = rng.uniform(-.068,.068) if rng.random()<.45 else rng.choice((-1,1))*rng.uniform(.319,.455)
        z = float(terrain_surface(x,y,bias))
        radius = rng.uniform(.006,.021)
        tall = radius*rng.uniform(.22,.61)
        beginning = len(points)
        shade = rng.randrange(3)
        for i in range(6):
            theta = i*math.tau/6
            ext = radius*rng.uniform(.70,1.22)
            points.append((x+ext*math.cos(theta),y+.70*ext*math.sin(theta),z-.002))
        points.append((x+radius*.19,y-radius*.08,z+tall))
        for i in range(6):
            faces.append((beginning+i,beginning+(i+1)%6,beginning+6))
            inds.append(shade)
    mesh_object("夹杂在土里的细碎石砾",points,faces,coll,mats,inds)


def plant_rows(coll,bias):
    orchard_ground(coll,bias)
    seed = random.Random(2317)
    _,_,wood,leaves,peel,stem = orchard_materials()
    grove = (
        (1,((-3.39,1.16),(-2.21,1.10),(-.681,1.09),(.532,1.17),(1.753,1.24),
            (2.935,1.17),(4.145,1.24),(5.388,1.18),(6.68,1.15),(7.94,1.28))),
        (-1,((-3.76,1.20),(-2.51,1.15),(-1.322,1.14),(1.281,1.22),(2.546,1.19),
             (3.800,1.25),(5.029,1.17),(6.24,1.28),(7.45,1.22))),
    )
    for sign,positions in grove:
        for index,(x,size) in enumerate(positions):
            is_target = sign>0 and index==2
            y = sign*(.814 if not is_target else .746)
            y += seed.uniform(-.054,.054) if not is_target else 0
            base = float(terrain_surface(x,y,bias))-.002
            side = "果道里侧" if sign>0 else "果道外侧"
            name = "采摘目标柑橘树" if is_target else f"{side}柑橘树 {index+1}"
            crown(name,(x,y,base),size,coll,wood,leaves,peel,stem,seed,
                  main=is_target,lane_clearance=.438,density=1.52)
    # Join the original animated picking twig to the tree at the end of the lane.
    branches = [
        Vector((-.674,.720,.687)),Vector((-.694,.505,.785)),
        Vector((-.649,.290,.755)),Vector((-.59,.117,.715)),
    ]
    radii = (.021,.017,.013,.010)
    for i,(a,b) in enumerate(zip(branches,branches[1:])):
        solid_taper("接到采摘枝的结果侧枝",coll,a,b,radii[i],radii[i+1],wood,sides=12)
    leaf_points = [
        Vector((seed.uniform(-.775,-.565),seed.uniform(.17,.48),seed.uniform(.77,.93)))
        for _ in range(85)
    ]
    leaf_batch("目标枝旁树叶",leaf_points,coll,leaves,seed,(.049,.103))
    grass_verges(coll,bias,seed)
    pebbles(coll,bias,seed)
