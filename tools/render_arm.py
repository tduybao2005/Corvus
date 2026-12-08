"""Render the assembled arm with Blender (headless).

    blender -b -P tools/render_arm.py -- --glb build/arm/render/home.glb --out docs/arm/img --views iso,side,top

The GLB comes from `python -m robotarm.cad.export` (whole arm in world coordinates, Y-up glTF; Blender's importer turns
it back to Z-up). Every node is named after its part (``upper_arm``, ``bearing_608.3`` ...); parts are coloured by
group so the base, turret, links, rods, gripper and bought-in hardware read apart. Runs inside Blender's own Python:
stdlib + bpy only.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

RES = (1600, 1000)
MM = 0.001                       # build123d writes 1 mm as 1 glTF unit (metre): scale to real size
BG = (0.93, 0.93, 0.94)
BG_STRENGTH = 0.55
LOOK = "AgX - Medium High Contrast"
FLOOR_RGB = (0.62, 0.62, 0.64)
FLOOR_MARGIN = 1.5               # floor plane size / model footprint
LENS_MM = 50.0
FIT_MARGIN = 1.06                # frame padding

# (part-name prefixes, RGB, metallic, roughness)
PALETTE = {
    "base":      (("base_housing", "bearing_clamp_ring", "base_motor_shelf", "yaw_endstop_mount", "hub_preload_plate"),
                  (0.20, 0.23, 0.27), 0.0, 0.55),
    "turret":    (("turret_deck", "shoulder_tower", "level_bracket", "arm_endstop_mount"),
                  (0.85, 0.42, 0.12), 0.0, 0.5),
    "upper_arm": (("upper_arm", "shoulder_pulley", "elbow_pulley", "elbow_crank", "belt_clamp"),
                  (0.16, 0.38, 0.72), 0.0, 0.5),
    "forearm":   (("forearm", "elbow_lever", "elbow_triangle", "wrist_plate"),
                  (0.10, 0.58, 0.55), 0.0, 0.5),
    "gripper":   (("gripper_housing", "pinion", "jaw_left", "jaw_right", "gripper_rack"),
                  (0.90, 0.90, 0.88), 0.0, 0.5),
    "tpu":       (("finger_pad",), (0.05, 0.05, 0.05), 0.0, 0.8),
    "rod_end":   (("rod_end",), (0.95, 0.78, 0.15), 0.0, 0.45),
    "aluminium": (("rod_tube", "pulley_"), (0.80, 0.81, 0.83), 1.0, 0.3),
    "steel":     (("bearing_", "shaft_", "guide_rod"), (0.62, 0.63, 0.65), 1.0, 0.25),
    "motor":     (("stepper_motor",), (0.12, 0.12, 0.13), 0.6, 0.4),
    "servo":     (("servo",), (0.10, 0.25, 0.70), 0.0, 0.4),
    "switch":    (("endstop_switch",), (0.70, 0.08, 0.08), 0.0, 0.5),
    "belt":      (("belt_",), (0.03, 0.03, 0.03), 0.0, 0.7),
}
FALLBACK = ((0.5, 0.5, 0.5), 0.0, 0.5)

# view name -> camera direction (from the model towards the camera), up vector, orthographic?
VIEWS = {
    "iso":  ((1.25, 0.95, 0.75), (0.0, 0.0, 1.0), False),   # front-right: gripper, belts and rods face the camera
    "side": ((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), True),     # looks along -x: the arm plane (y, z) at yaw 0
    "top":  ((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), True),     # +y (towards the board) points up in the image
}


def args(argv: list[str]) -> argparse.Namespace:
    ap = argparse.ArgumentParser(prog="render_arm.py")
    ap.add_argument("--glb", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--views", default="iso,side,top")
    ap.add_argument("--prefix", default="", help="file name prefix, e.g. 'reach_'")
    ap.add_argument("--engine", default="BLENDER_EEVEE_NEXT", choices=("BLENDER_EEVEE_NEXT", "CYCLES"))
    return ap.parse_args(argv)


def part_kind(name: str) -> str | None:
    for kind, (prefixes, *_rest) in PALETTE.items():
        if any(name.startswith(p) for p in prefixes):
            return kind
    return None


def material(name: str, rgb, metallic: float, roughness: float) -> bpy.types.Material:
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*rgb, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    return m


def import_model(glb: Path) -> list[bpy.types.Object]:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(glb))
    roots = [o for o in bpy.context.scene.objects if o.parent is None]
    for r in roots:
        r.scale = (r.scale[0] * MM, r.scale[1] * MM, r.scale[2] * MM)
    bpy.context.view_layer.update()
    meshes = [o for o in bpy.context.scene.objects if o.type == "MESH"]
    mats = {k: material(k, rgb, met, rough) for k, (_p, rgb, met, rough) in PALETTE.items()}
    fallback = material("other", *FALLBACK)
    unknown = set()
    for o in meshes:
        kind = part_kind(o.name)
        if kind is None:
            unknown.add(o.name)
        o.data.materials.clear()
        o.data.materials.append(mats[kind] if kind else fallback)
        for poly in o.data.polygons:
            poly.use_smooth = False
    if unknown:
        print("render_arm: no palette entry for", sorted(unknown))
    return meshes


def bounds(objs) -> tuple[Vector, Vector]:
    pts = [o.matrix_world @ Vector(c) for o in objs for c in o.bound_box]
    lo = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
    hi = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
    return lo, hi


def stage(lo: Vector, hi: Vector) -> None:
    scene = bpy.context.scene
    world = bpy.data.worlds.new("studio")
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs["Color"].default_value = (*BG, 1.0)
    world.node_tree.nodes["Background"].inputs["Strength"].default_value = BG_STRENGTH
    scene.world = world
    size = max(hi.x - lo.x, hi.y - lo.y) * FLOOR_MARGIN
    centre = (lo + hi) / 2
    bpy.ops.mesh.primitive_plane_add(size=size, location=(centre.x, centre.y, lo.z))
    bpy.context.object.data.materials.append(material("floor", FLOOR_RGB, 0.0, 0.9))
    span = (hi - lo).length
    for name, energy, loc, rot in (
            ("key", 3.2, (1.0, -1.2, 1.6), (math.radians(45), 0.0, math.radians(40))),
            ("fill", 1.2, (-1.4, -0.6, 1.0), (math.radians(60), 0.0, math.radians(-60))),
            ("rim", 1.4, (0.0, 1.5, 1.4), (math.radians(-50), 0.0, math.radians(180)))):
        light = bpy.data.lights.new(name, "SUN")
        light.energy = energy
        light.angle = math.radians(8)
        obj = bpy.data.objects.new(name, light)
        obj.location = centre + Vector(loc) * span
        obj.rotation_euler = rot
        scene.collection.objects.link(obj)


def place_camera(view: str, lo: Vector, hi: Vector) -> bpy.types.Object:
    direction, up, ortho = VIEWS[view]
    d = Vector(direction).normalized()
    up = Vector(up)
    centre = (lo + hi) / 2
    corners = [Vector((x, y, z)) for x in (lo.x, hi.x) for y in (lo.y, hi.y) for z in (lo.z, hi.z)]
    right = up.cross(d).normalized()
    true_up = d.cross(right).normalized()
    half_w = max(abs((c - centre).dot(right)) for c in corners)
    half_h = max(abs((c - centre).dot(true_up)) for c in corners)
    aspect = RES[0] / RES[1]
    cam_data = bpy.data.cameras.new(view)
    cam_data.sensor_fit = "HORIZONTAL"
    span = (hi - lo).length
    if ortho:
        cam_data.type = "ORTHO"
        cam_data.ortho_scale = 2 * max(half_w, half_h * aspect) * FIT_MARGIN
        dist = span * 2
    else:
        cam_data.lens = LENS_MM
        tan_h = cam_data.sensor_width / 2 / LENS_MM
        # each bbox corner p (offset from centre) must satisfy |p.right| <= (D - p.d) tan_h and |p.up| <= that / aspect
        dist = max((c - centre).dot(d) + FIT_MARGIN * max(abs((c - centre).dot(right)),
                                                          abs((c - centre).dot(true_up)) * aspect) / tan_h
                   for c in corners)
    cam_data.clip_start = span * 0.01
    cam_data.clip_end = span * 10
    cam = bpy.data.objects.new(f"cam_{view}", cam_data)
    cam.location = centre + d * dist
    cam.rotation_euler = (-d).to_track_quat("-Z", "Y").to_euler()
    # to_track_quat keeps world Z as up; the top view needs +y up instead
    if view == "top":
        cam.rotation_euler = (0.0, 0.0, 0.0)
    bpy.context.scene.collection.objects.link(cam)
    return cam


def render(views: list[str], out: Path, prefix: str, engine: str, lo: Vector, hi: Vector) -> list[Path]:
    scene = bpy.context.scene
    scene.render.engine = engine
    scene.render.resolution_x, scene.render.resolution_y = RES
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = LOOK
    if engine == "CYCLES":
        scene.cycles.samples = 64
        scene.cycles.device = "CPU"
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for v in views:
        scene.camera = place_camera(v, lo, hi)
        path = out / f"{prefix}{v}.png"
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        paths.append(path)
        print("render_arm: wrote", path)
    return paths


def main() -> int:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    a = args(argv)
    views = [v.strip() for v in a.views.split(",") if v.strip()]
    bad = [v for v in views if v not in VIEWS]
    if bad:
        raise SystemExit(f"unknown view(s) {bad}; choose from {sorted(VIEWS)}")
    meshes = import_model(a.glb)
    lo, hi = bounds(meshes)
    stage(lo, hi)
    render(views, a.out, a.prefix, a.engine, lo, hi)
    return 0


if __name__ == "__main__":
    main()
