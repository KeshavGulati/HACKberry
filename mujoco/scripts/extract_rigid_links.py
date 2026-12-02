#!/usr/bin/env python3
"""Extract rigid-link STL meshes from HACKberry STEP assemblies.

Printed socket, wrist, and palm parts are welded into three fixed groups. Finger
parts remain separate because their mechanical joints cannot be inferred safely
from product names alone. STL coordinates are metres, centred on each link's
assembly-axis-aligned bounding-box centre. The manifest stores the translations
needed to reconstruct the original assembly.
"""

import argparse
import hashlib
import json
import re
from collections import defaultdict
from pathlib import Path

import numpy as np
import trimesh
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.collections import Sequence_TDF_Label
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

PART_PATTERN = re.compile(r"^([RL])-(SO|W|H|I|O|T)-(other1|\d+)$")
VERSION_PATTERN = re.compile(r" v\d+(?::\d+)?$")


def label_name(label: TDF_Label) -> str:
    attribute = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attribute):
        return attribute.Get().ToExtString()
    return "<unnamed>"


def product_name(occurrence_name: str) -> str:
    return VERSION_PATTERN.sub("", occurrence_name)


def triangulate(shape, linear_deflection: float, angular_deflection: float):
    """Return vertices and faces in the STEP assembly's millimetre coordinates."""
    BRepMesh_IncrementalMesh(
        shape, linear_deflection, False, angular_deflection, True
    )
    vertices = []
    faces = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        location = TopLoc_Location()
        triangles = BRep_Tool.Triangulation_s(face, location)
        if triangles is not None:
            offset = len(vertices)
            transform = location.Transformation()
            for index in range(1, triangles.NbNodes() + 1):
                point = triangles.Node(index).Transformed(transform)
                vertices.append((point.X(), point.Y(), point.Z()))
            for index in range(1, triangles.NbTriangles() + 1):
                first, second, third = triangles.Triangle(index).Get()
                if face.Orientation() == TopAbs_REVERSED:
                    second, third = third, second
                faces.append(
                    (offset + first - 1, offset + second - 1, offset + third - 1)
                )
        explorer.Next()
    return np.asarray(vertices, dtype=np.float64), np.asarray(faces, dtype=np.int64)


def link_name(part: str, other_instance: int | None) -> str:
    side, group, number = part.split("-", 2)
    prefix = "right" if side == "R" else "left"
    if group == "SO":
        return f"{prefix}/socket"
    if group == "W":
        return f"{prefix}/wrist"
    if group == "H":
        return f"{prefix}/palm"
    if group == "I":
        return f"{prefix}/index/{part.lower()}"
    if group == "T":
        return f"{prefix}/thumb/{part.lower()}"
    if group == "O":
        if other_instance is None:
            raise RuntimeError(f"No repeated-finger instance found for {part}")
        return f"{prefix}/other_{other_instance}/{part.lower()}"
    raise ValueError(part)


def extract(step_file: Path, output_root: Path, linear: float, angular: float):
    document = TDocStd_Document(TCollection_ExtendedString("STEP"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(step_file)) != IFSelect_RetDone:
        raise RuntimeError(f"Could not read {step_file}")
    if not reader.Transfer(document):
        raise RuntimeError(f"Could not transfer {step_file}")

    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    groups = defaultdict(lambda: {"vertices": [], "faces": [], "sources": []})

    def walk(label: TDF_Label, location: TopLoc_Location, other_instance=None):
        components = Sequence_TDF_Label()
        XCAFDoc_ShapeTool.GetComponents_s(label, components)
        for component in components:
            referred = TDF_Label()
            if not XCAFDoc_ShapeTool.GetReferredShape_s(component, referred):
                continue
            occurrence = label_name(component)
            name = product_name(occurrence)
            component_shape = shape_tool.GetShape_s(component)
            global_location = location.Multiplied(component_shape.Location())

            nested_other = other_instance
            occurrence_match = re.match(r"^[RL]-O v\d+:(\d+)$", occurrence)
            if occurrence_match:
                nested_other = int(occurrence_match.group(1))

            if PART_PATTERN.fullmatch(name):
                shape = shape_tool.GetShape_s(referred).Moved(global_location)
                vertices, faces = triangulate(shape, linear, angular)
                if len(faces) == 0:
                    raise RuntimeError(f"No triangles generated for {occurrence}")
                target = groups[link_name(name, nested_other)]
                offset = sum(len(v) for v in target["vertices"])
                target["vertices"].append(vertices)
                target["faces"].append(faces + offset)
                target["sources"].append(occurrence)
                print(f"  {occurrence}: {len(faces):,} triangles", flush=True)
            else:
                walk(referred, global_location, nested_other)

    roots = Sequence_TDF_Label()
    shape_tool.GetFreeShapes(roots)
    for root in roots:
        walk(root, TopLoc_Location())

    output_root.mkdir(parents=True, exist_ok=True)
    manifest = {
        "source_step": str(step_file.resolve()),
        "source_sha256": hashlib.sha256(step_file.read_bytes()).hexdigest(),
        "source_units": "millimetres",
        "mesh_units": "metres",
        "mesh_format": "binary STL",
        "frame_convention": (
            "Each mesh is centred on its assembly-axis-aligned bounding-box "
            "centre. Set the MuJoCo body pos to origin_translation_m and attach "
            "the mesh at pos='0 0 0' to reconstruct the STEP assembly pose."
        ),
        "linear_deflection_mm": linear,
        "angular_deflection_rad": angular,
        "links": {},
    }

    for name in sorted(groups):
        group = groups[name]
        vertices_mm = np.concatenate(group["vertices"], axis=0)
        faces = np.concatenate(group["faces"], axis=0)
        origin_mm = (vertices_mm.min(axis=0) + vertices_mm.max(axis=0)) / 2.0
        mesh = trimesh.Trimesh(
            vertices=(vertices_mm - origin_mm) * 0.001,
            faces=faces,
            process=True,
            validate=False,
        )
        mesh.remove_unreferenced_vertices()
        destination = output_root / f"{name.replace('/', '__')}.stl"
        mesh.export(destination, file_type="stl")
        loaded = trimesh.load_mesh(destination, process=False)
        manifest["links"][name] = {
            "file": str(destination.relative_to(output_root)),
            "origin_translation_m": (origin_mm * 0.001).tolist(),
            "origin_quaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
            "source_occurrences": sorted(group["sources"]),
            "vertices": int(len(loaded.vertices)),
            "triangles": int(len(loaded.faces)),
            "bounds_min_m": loaded.bounds[0].tolist(),
            "bounds_max_m": loaded.bounds[1].tolist(),
        }
        print(f"Wrote {destination} ({len(loaded.faces):,} triangles)", flush=True)

    side = next(iter(groups)).split("/", 1)[0]
    manifest_path = output_root / f"link_manifest_{side}.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"Wrote {manifest_path} with {len(groups)} links")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step_file", type=Path)
    parser.add_argument("output_directory", type=Path)
    parser.add_argument("--linear-deflection", type=float, default=0.15)
    parser.add_argument("--angular-deflection", type=float, default=0.35)
    arguments = parser.parse_args()
    extract(
        arguments.step_file,
        arguments.output_directory,
        arguments.linear_deflection,
        arguments.angular_deflection,
    )
