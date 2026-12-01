"""Inspect part names and assembly-space geometry before binding the rig."""

import argparse
import json
from itertools import product
from pathlib import Path

import numpy as np


def load_assembly(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    transforms = {}
    for component in data["components"]:
        relative = np.eye(4)
        relative[:3] = component["local"]
        parent = component["parent"]
        transforms[component["id"]] = relative if parent is None else transforms[parent] @ relative
    return data["components"], data["meshes"], transforms


def transformed_bounds(bounds, matrix):
    points = np.array(list(product(*zip(*bounds)))) @ matrix[:3, :3].T + matrix[:3, 3]
    return points.min(axis=0), points.max(axis=0)


def report(path, detailed):
    components, meshes, transforms = load_assembly(path)
    depths = {}
    for entry in components:
        index, parent = entry["id"], entry["parent"]
        depth = 0 if parent is None else depths[parent] + 1
        depths[index] = depth
        if detailed and index not in detailed:
            continue
        name = entry["name"]
        part = meshes.get(entry["part"])
        prefix = f"{'  '*depth}{index:3} {name}"
        if part is None:
            print(prefix, "<assembly>")
            continue
        transform = transforms[index]
        low, high = transformed_bounds(part["bounds"], transform)
        center = (low + high) / 2.0
        extent = high - low
        if not detailed and np.max(extent) < 29:
            continue
        print(prefix, "c=", np.round(center, 1), "s=", np.round(extent, 1))
        if detailed:
            known = []
            for face in part["cylinders"]:
                axis = transform[:3, :3] @ face["axis"]
                origin = transform[:3, :3] @ face["origin"] + transform[:3, 3]
                point = transform[:3, :3] @ face["face_center"] + transform[:3, 3]
                point_on_axis = origin + axis * axis.dot(point - origin)
                if any(abs(axis.dot(prev_axis)) > .999
                       and np.linalg.norm(np.cross(point_on_axis - prev_point, axis)) < .1
                       and abs(face["radius"] - radius) < .05
                       for prev_axis, prev_point, radius in known):
                    continue
                known.append((axis, point_on_axis, face["radius"]))
                print(" " * 6, "axis", np.round(axis, 3), "point", np.round(point_on_axis, 2),
                      "R", round(face["radius"], 2), "nodes", face["node_count"])
                if len(known) == 11:
                    break


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("assembly")
    cli.add_argument("parts", type=int, nargs="*")
    args = cli.parse_args()
    report(args.assembly, args.parts)
