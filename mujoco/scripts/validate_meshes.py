#!/usr/bin/env python3
"""Validate extracted STL files with MuJoCo and optionally render a preview."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
import trimesh


def load_side(mesh_dir: Path, side: str):
    manifest = json.loads((mesh_dir / f"link_manifest_{side}.json").read_text())
    loaded = []
    for name, record in manifest["links"].items():
        path = mesh_dir / record["file"]
        mesh = trimesh.load_mesh(path, process=False)
        if len(mesh.faces) == 0 or not np.isfinite(mesh.vertices).all():
            raise RuntimeError(f"Invalid mesh: {path}")
        mesh.apply_translation(record["origin_translation_m"])
        loaded.append((name, mesh))
    return manifest, loaded


def validate_with_mujoco(mesh_dir: Path, loaded) -> None:
    assets = []
    bodies = []
    for index, (name, _) in enumerate(loaded):
        record_name = name.replace("/", "__")
        assets.append(f'<mesh name="mesh_{index}" file="{record_name}.stl"/>')
        bodies.append(
            f'<body name="body_{index}" pos="0 0 0">'
            f'<geom type="mesh" mesh="mesh_{index}" contype="0" conaffinity="0"/>'
            "</body>"
        )
    xml = (
        "<mujoco>"
        f'<compiler meshdir="{mesh_dir.resolve()}"/>'
        f'<asset>{"".join(assets)}</asset>'
        f'<worldbody>{"".join(bodies)}</worldbody>'
        "</mujoco>"
    )
    model = mujoco.MjModel.from_xml_string(xml)
    if model.nmesh != len(loaded) or model.ngeom != len(loaded):
        raise RuntimeError("MuJoCo did not load every mesh")


def render_preview(path: Path, side: str, loaded, size: int) -> None:
    from PIL import Image, ImageDraw

    palette = {
        "socket": (173, 139, 105),
        "wrist": (110, 118, 129),
        "palm": (190, 195, 202),
        "index": (218, 137, 62),
        "other": (82, 139, 190),
        "thumb": (76, 158, 116),
    }
    triangles = []
    colors = []
    for name, mesh in loaded:
        triangles.append(mesh.triangles)
        category = next((key for key in palette if key in name), "palm")
        colors.append(np.repeat(np.asarray(palette[category])[None, :], len(mesh.faces), axis=0))
    triangles = np.concatenate(triangles, axis=0)
    colors = np.concatenate(colors, axis=0)

    view = np.asarray([1.0, -1.0, 0.75])
    view /= np.linalg.norm(view)
    right = np.cross(view, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, view)
    vertices = triangles.reshape((-1, 3))
    minimum = vertices.min(axis=0)
    maximum = vertices.max(axis=0)
    centre = (minimum + maximum) / 2.0
    projected = np.stack(((vertices - centre) @ right, (vertices - centre) @ up), axis=1)
    lower = projected.min(axis=0)
    upper = projected.max(axis=0)
    scale = 0.88 * size / max(upper - lower)
    image = Image.new("RGB", (size, size), "white")
    draw = ImageDraw.Draw(image)

    face_vertices = (triangles - centre).reshape((-1, 3))
    xy = np.stack((face_vertices @ right, face_vertices @ up), axis=1)
    xy = xy.reshape((-1, 3, 2))
    depth = ((triangles - centre) @ view).mean(axis=1)
    normals = np.cross(
        triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
    )
    lengths = np.linalg.norm(normals, axis=1)
    lengths[lengths == 0] = 1.0
    normals /= lengths[:, None]
    intensity = 0.55 + 0.45 * np.abs(normals @ view)

    for face_index in np.argsort(depth):
        points = xy[face_index].copy()
        points[:, 0] = (points[:, 0] - (lower[0] + upper[0]) / 2) * scale + size / 2
        points[:, 1] = size / 2 - (points[:, 1] - (lower[1] + upper[1]) / 2) * scale
        colour = tuple(np.clip(colors[face_index] * intensity[face_index], 0, 255).astype(int))
        draw.polygon([tuple(point) for point in points], fill=colour)

    draw.text((20, 18), f"HACKberry {side} — STEP assembly preview", fill="black")
    draw.text((20, 36), f"{len(loaded)} rigid-link meshes; metres; STL", fill="black")
    image.save(path)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mesh-dir", type=Path, default=Path(__file__).parents[1] / "meshes")
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--size", type=int, default=1000)
    args = parser.parse_args()

    for side in ("right", "left"):
        manifest, loaded = load_side(args.mesh_dir, side)
        if len(loaded) != 35:
            raise RuntimeError(f"Expected 35 {side} links, found {len(loaded)}")
        validate_with_mujoco(args.mesh_dir, loaded)
        bounds = np.array([mesh.bounds for _, mesh in loaded])
        print(
            f"{side}: {len(loaded)} links, "
            f"{sum(len(mesh.faces) for _, mesh in loaded):,} triangles; "
            f"assembly bounds {bounds[:, 0, :].min(axis=0)} to "
            f"{bounds[:, 1, :].max(axis=0)} m; MuJoCo load OK"
        )
        if args.preview:
            preview = args.mesh_dir.parent / f"preview_{side}.png"
            render_preview(preview, side, loaded, args.size)
            print(f"Wrote {preview}")


if __name__ == "__main__":
    main()
