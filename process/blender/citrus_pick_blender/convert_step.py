"""Convert the submitted STEP assembly into indexed meshes and a component tree."""

from __future__ import annotations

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
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence, TDF_Tool
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool


def label_entry(label):
    entry = TCollection_AsciiString()
    TDF_Tool.Entry_s(label, entry)
    return entry.ToCString()


def label_name(label):
    name = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), name):
        return name.Get().ToExtString()
    return label_entry(label)


def transform_rows(location):
    transform = location.Transformation()
    return [[transform.Value(row, column) for column in range(1, 5)]
            for row in range(1, 4)]


def labels(sequence):
    return (sequence.Value(index) for index in range(1, sequence.Length() + 1))


def mesh_part(shape, mesh_path):
    shape = shape.Located(TopLoc_Location())
    BRepMesh_IncrementalMesh(shape, 0.24, False, 0.38, True)
    vertices = []
    triangles = []
    cylindrical_faces = []
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    while faces.More():
        face = TopoDS.Face_s(faces.Current())
        faces.Next()
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is None:
            continue
        start = len(vertices)
        transform = location.Transformation()
        for index in range(1, mesh.NbNodes() + 1):
            point = mesh.Node(index).Transformed(transform)
            vertices.append(point.Coord())
        reversed_face = face.Orientation() == TopAbs_REVERSED
        for index in range(1, mesh.NbTriangles() + 1):
            a, b, c = mesh.Triangle(index).Get()
            if reversed_face:
                b, c = c, b
            triangles.append((start + a - 1, start + b - 1, start + c - 1))

        surface = BRepAdaptor_Surface(face)
        if surface.GetType() == GeomAbs_Cylinder:
            cylinder = surface.Cylinder()
            if cylinder.Radius() >= 3.0:
                local_points = np.asarray(vertices[start:])
                cylindrical_faces.append({
                    "axis": cylinder.Axis().Direction().Coord(),
                    "origin": cylinder.Axis().Location().Coord(),
                    "radius": cylinder.Radius(),
                    "face_center": local_points.mean(axis=0).tolist(),
                    "node_count": len(local_points),
                })

    points = np.array(vertices, dtype=np.float32)
    indices = np.array(triangles, dtype=np.int32)
    if len(indices) == 0:
        return None
    np.savez(mesh_path, points=points, triangles=indices)
    cylindrical_faces.sort(key=lambda face: face["node_count"], reverse=True)
    return {
        "mesh": mesh_path.name,
        "num_vertices": len(points),
        "num_triangles": len(indices),
        "bounds": [points.min(axis=0).tolist(), points.max(axis=0).tolist()],
        "cylinders": cylindrical_faces[:100],
    }


def convert(source, destination):
    destination.mkdir(parents=True, exist_ok=True)
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    reader.SetLayerMode(False)
    document = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    print("Reading STEP", flush=True)
    status = reader.ReadFile(str(source))
    if status != IFSelect_RetDone:
        raise RuntimeError(f"STEP read failed: {status}")
    print("Transferring assembly hierarchy", flush=True)
    if not reader.Transfer(document):
        raise RuntimeError("STEP assembly transfer failed")

    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    components = []
    definitions = {}

    def visit(instance, defined, parent):
        definition = label_entry(defined)
        index = len(components)
        components.append({
            "id": index,
            "parent": parent,
            "part": definition,
            "name": label_name(defined),
            "occurrence": label_name(instance),
            "local": transform_rows(shape_tool.GetLocation_s(instance)),
        })
        if shape_tool.IsAssembly_s(defined):
            children = TDF_LabelSequence()
            shape_tool.GetComponents_s(defined, children)
            for child in labels(children):
                referred = TDF_Label()
                if not shape_tool.GetReferredShape_s(child, referred):
                    referred = child
                visit(child, referred, index)
        elif definition not in definitions:
            definitions[definition] = defined

    roots = TDF_LabelSequence()
    shape_tool.GetFreeShapes(roots)
    for root in labels(roots):
        visit(root, root, None)
    print(f"{len(components)} occurrences, {len(definitions)} part definitions", flush=True)
    (destination / "hierarchy.json").write_text(
        json.dumps(components, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    meshes = {}
    for index, (entry, definition) in enumerate(definitions.items(), start=1):
        shape = shape_tool.GetShape_s(definition)
        if not shape.IsNull():
            result = mesh_part(shape, destination / f"part-{index:03d}.npz")
            if result:
                meshes[entry] = result
        if index % 10 == 0 or index == len(definitions):
            print(f"Tessellated {index}/{len(definitions)}", flush=True)
    (destination / "assembly.json").write_text(
        json.dumps({"components": components, "meshes": meshes}, ensure_ascii=False),
        encoding="utf-8",
    )
    print(f"{len(meshes)} meshes; {sum(m['num_triangles'] for m in meshes.values()):,} triangles", flush=True)


if __name__ == "__main__":
    convert(Path(sys.argv[1]), Path(sys.argv[2]))
