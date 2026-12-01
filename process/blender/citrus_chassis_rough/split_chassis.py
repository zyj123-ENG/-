"""Tessellate individual solids from the two submitted STEP chassis bodies."""

import json
import sys
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool


HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"citrus_pick_blender"))
from convert_step import label_name, labels, transform_rows


def indexed(shape, kind):
    collection = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, kind, collection)
    return [collection.FindKey(i) for i in range(1,collection.Extent()+1)]


def world_points(points, assembly_location):
    transformed = points @ assembly_location[:,:3].T + assembly_location[:,3]
    return transformed[:,[2,0,1]] + (-190.,-52.5,178.2)


def extract_mesh(faces, assembly_location):
    vertices, triangles, cylinders, face_spans = [], [], [], []
    for raw in faces:
        face = TopoDS.Face_s(raw)
        location = TopLoc_Location()
        triangulation = BRep_Tool.Triangulation_s(face, location)
        if triangulation is None:
            continue
        transform = location.Transformation()
        offset = len(vertices)
        face_points = [
            triangulation.Node(i).Transformed(transform).Coord()
            for i in range(1,triangulation.NbNodes()+1)
        ]
        vertices.extend(face_points)
        reverse = face.Orientation() == TopAbs_REVERSED
        start_face = len(triangles)
        for index in range(1,triangulation.NbTriangles()+1):
            a,b,c = triangulation.Triangle(index).Get()
            triangles.append((offset+a-1,offset+(c if reverse else b)-1,
                              offset+(b if reverse else c)-1))
        face_spans.append((start_face,len(triangles)))
        if len(face_points) < 8:
            continue
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() != GeomAbs_Cylinder:
            continue
        cylinder = surface.Cylinder()
        radius = cylinder.Radius()
        if radius < 2.3:
            continue
        vector = assembly_location[:,:3] @ cylinder.Axis().Direction().Coord()
        vector = vector[[2,0,1]]
        anchor = world_points(np.array([cylinder.Axis().Location().Coord()]),
                             assembly_location)[0]
        vertex_mean = world_points(np.asarray(face_points).mean(axis=0)[None,:],
                                  assembly_location)[0]
        center = anchor + vector * vector.dot(vertex_mean-anchor)
        cylinders.append((round(radius,5),center.round(5).tolist(),
                          vector.round(7).tolist(),len(face_points)))
    if not len(triangles):
        return None
    points = world_points(np.asarray(vertices),assembly_location)
    points = np.asarray(points,dtype=np.float32)
    triangles = np.asarray(triangles,dtype=np.int32)
    cylinders.sort(key=lambda cyl:cyl[3], reverse=True)
    # Keep one sample of the cylindrical face per axis/radius for part identification.
    distinct = []
    for cyl in cylinders:
        r,pos,axis,quality = cyl
        if any(abs(r-other[0]) < .04
               and np.linalg.norm(np.cross(np.asarray(pos)-other[1],axis)) < .10
               and abs(np.dot(axis,other[2])) > .9999 for other in distinct):
            continue
        distinct.append(cyl)
    return points, triangles, np.asarray(face_spans,dtype=np.int32), distinct[:38]


def split(shape, location, output, side):
    print(f"Tessellating chassis {side}",flush=True)
    BRepMesh_IncrementalMesh(shape,.27,False,.40,True)
    solids = indexed(shape,TopAbs_SOLID)
    used_faces = TopTools_IndexedMapOfShape()
    pieces = []
    for solid in solids:
        faces = indexed(solid,TopAbs_FACE)
        for face in faces:
            used_faces.Add(face)
        pieces.append((faces,"solid"))
    for shell in indexed(shape,TopAbs_SHELL):
        remaining = [face for face in indexed(shell,TopAbs_FACE) if not used_faces.Contains(face)]
        if remaining:
            pieces.append((remaining,"shell"))
            for face in remaining:
                used_faces.Add(face)
    loose = [face for face in indexed(shape,TopAbs_FACE) if not used_faces.Contains(face)]
    if loose:
        pieces.append((loose,"loose surfaces"))
    print(f"{side}: {len(solids)} solids, {len(pieces)} pieces, {len(loose)} loose faces",
          flush=True)
    inventory = []
    for number,(faces,kind) in enumerate(pieces,1):
        mesh = extract_mesh(faces,location)
        if mesh is None:
            continue
        pts,tris,face_spans,cylinders = mesh
        name = f"{side}_{number:03d}.npz"
        low,high = pts.min(axis=0),pts.max(axis=0)
        np.savez(output/name,points=pts,triangles=tris,spans=face_spans)
        inventory.append({
            "id":number,
            "file":name,
            "kind":kind,
            "center":np.round((low+high)/2,4).tolist(),
            "extent":np.round(high-low,4).tolist(),
            "triangles":len(tris),
            "faces":len(faces),
            "cylinders":cylinders,
        })
    print(f"{side}: kept {len(inventory)} pieces, {sum(p['triangles'] for p in inventory):,} triangles",
          flush=True)
    (output/f"{side}_inventory.json").write_text(json.dumps(inventory),encoding="utf-8")


def run(source, destination):
    destination.mkdir(parents=True,exist_ok=True)
    document = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(False)
    reader.SetLayerMode(False)
    print("Reading STEP",flush=True)
    if reader.ReadFile(str(source)) != IFSelect_RetDone:
        raise RuntimeError("Cannot read the submitted STEP")
    print("Transferring assembly",flush=True)
    if not reader.Transfer(document):
        raise RuntimeError("Cannot transfer the submitted STEP")
    tools = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    roots = TDF_LabelSequence()
    tools.GetFreeShapes(roots)
    top = roots.Value(1)
    instances = TDF_LabelSequence()
    XCAFDoc_ShapeTool.GetComponents_s(top,instances)
    root_rotation = np.asarray(transform_rows(XCAFDoc_ShapeTool.GetLocation_s(top)))
    for item in labels(instances):
        referred = TDF_Label()
        if not XCAFDoc_ShapeTool.GetReferredShape_s(item,referred):
            continue
        name = label_name(referred)
        if name not in ("月球车底盘","月球车底盘2"):
            continue
        side = "far" if name=="月球车底盘" else "near"
        location = np.asarray(transform_rows(XCAFDoc_ShapeTool.GetLocation_s(item)))
        mat = np.vstack((root_rotation,(0,0,0,1))) @ np.vstack((location,(0,0,0,1)))
        shape = XCAFDoc_ShapeTool.GetShape_s(referred).Located(TopLoc_Location())
        split(shape,mat[:3],destination,side)
    for side in ("far","near"):
        assert (destination/f"{side}_inventory.json").is_file()


if __name__ == "__main__":
    run(Path(sys.argv[1]),Path(sys.argv[2]))
