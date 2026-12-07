"""Shared CAD helpers: bed-fit check, cylinder-face queries, box tubes, GT2 tooth rings."""
from __future__ import annotations

import math

from build123d import (Align, Box, Circle, Compound, GeomType, Location, Plane, PolarLocations, Polygon, Pos, Rectangle, Rot,
                       SlotCenterToCenter, extrude)

from ..params import gt2_pd

BED_MM = (300.0, 300.0, 300.0)
CLEAR = {"M2": 2.4, "M3": 3.4, "M4": 4.5, "M5": 5.5, "M6": 6.5, "M8": 8.4}
INSERT = {"M3": 4.2, "M4": 5.6, "M5": 6.4}      # heat-set insert holes
SELF_TAP = {"M2": 1.8, "M3": 2.8, "M4": 3.6}    # thread-forming screw pilots
TESS_TOL_MM = 0.02

GT2_OD_REDUCTION_MM = 0.508      # pulley OD = PD - 2 x pitch-line offset (0.254)
GT2_GROOVE_R_MM = 0.555
GT2_GROOVE_DEPTH_MM = 0.75
GT2_BELT_T_MM = 1.4              # belt thickness over the teeth

# Belt lock on a driven wheel: each belt end goes down its own radial slot into a pocket under the rim and is
# wrapped round a toothed clamp block; tension pulls the wrapped block against the pocket roof.
BELT_LOCK_POCKET_R_MM = (13.0, 6.0)     # pocket spans [r_od - 13, r_od - 6] radially
BELT_LOCK_POCKET_HALF_T_MM = 10.5       # tangential half-width of the pocket
BELT_LOCK_SLOT_T_MM = 6.0               # slot centre lines, parallel to the clamp radius, this far each side
BELT_LOCK_SLOT_W_MM = 2.0
BELT_LOCK_WEB_HALF_T_MM = 1.5           # centre web splits the pocket and anchors the rim tongue between the slots
BELT_LOCK_SLOT_OVER_MM = 1.0            # slot cut runs past the rim
BELT_CLAMP_MM = (5.0, 4.5, 10.0)        # clamp block: tangential x radial x axial


def fits_bed(part, bed: tuple[float, float, float] = BED_MM, step_deg: float = 1.0) -> bool:
    """True if the part fits the build volume for some rotation about Z (0..89 deg)."""
    pts, _ = part.tessellate(TESS_TOL_MM)
    zs = [p.Z for p in pts]
    if max(zs) - min(zs) > bed[2]:
        return False
    xy = _hull([(p.X, p.Y) for p in pts])
    a = 0.0
    while a < 90.0:
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        us = [x * c - y * s for x, y in xy]
        vs = [x * s + y * c for x, y in xy]
        if max(us) - min(us) <= bed[0] and max(vs) - min(vs) <= bed[1]:
            return True
        a += step_deg
    return False


def _hull(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Convex hull (monotone chain); rotated extents only depend on hull vertices."""
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[tuple[float, float]] = []
    upper: list[tuple[float, float]] = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


Vec3 = tuple[float, float, float]


def cyl_faces(part, diameter: float, tol: float = 0.05) -> list[tuple[Vec3, Vec3]]:
    """(point on axis at the face's mid-height, unit axis direction) of each cylindrical face of a diameter."""
    out: list[tuple[Vec3, Vec3]] = []
    seen = set()
    for f in part.faces():
        if f.geom_type != GeomType.CYLINDER or abs(2 * f.radius - diameter) > tol:
            continue
        ax = f.axis_of_rotation
        p0, d = ax.position, ax.direction
        c = f.bounding_box().center()
        t = (c - p0).dot(d)
        p = p0 + d * t
        if d.Z < -1e-9 or (abs(d.Z) <= 1e-9 and (d.Y < -1e-9 or (abs(d.Y) <= 1e-9 and d.X < 0))):
            d = -d
        key = (round(p.X, 3), round(p.Y, 3), round(p.Z, 3), round(d.X, 3), round(d.Y, 3), round(d.Z, 3))
        if key in seen:
            continue
        seen.add(key)
        out.append(((p.X, p.Y, p.Z), (d.X, d.Y, d.Z)))
    return out


def hole_centers(part, diameter: float, tol: float = 0.05) -> list[tuple[float, float]]:
    """Unique XY of cylindrical faces of this diameter whose axis is parallel to Z."""
    pts = sorted({(round(c[0], 4), round(c[1], 4)) for c, d in cyl_faces(part, diameter, tol)
                  if abs(abs(d[2]) - 1.0) < 1e-6})
    return [(float(x), float(y)) for x, y in pts]


SLIVER_MM3 = 1.0                # boolean fragments below this volume are numerical slivers, not features


def drop_slivers(shape, max_mm3: float = SLIVER_MM3):
    """Remove solids smaller than max_mm3 (e.g. a tooth tip cut off between a slot wall and a GT2 groove)."""
    keep = [s for s in shape.solids() if s.volume >= max_mm3]
    return keep[0] if len(keep) == 1 else Compound(keep)


def box_tube(length: float, depth: float, width: float, wall: float):
    """Open rectangular tube along +Y from y=0; width along X, depth along Z, centred on X and Z."""
    align = (Align.CENTER, Align.MIN, Align.CENTER)
    outer = Box(width, length, depth, align=align)
    inner = Pos(0, -1, 0) * Box(width - 2 * wall, length + 2, depth - 2 * wall, align=align)
    return outer - inner


def gt2_ring(teeth: int, width: float, bore: float):
    """Approximate GT2 toothed disc on Z (z = 0..width): OD = PD - 0.508, R0.555 grooves every 2 mm pitch.

    Grooves are offset half a pitch so lands sit on the +/-X extremes.
    """
    r_od = (gt2_pd(teeth) - GT2_OD_REDUCTION_MM) / 2
    r_groove_c = r_od - GT2_GROOVE_DEPTH_MM + GT2_GROOVE_R_MM
    sk = Circle(r_od)
    sk -= PolarLocations(r_groove_c, teeth, start_angle=180.0 / teeth) * Circle(GT2_GROOVE_R_MM)
    if bore > 0:
        sk -= Circle(bore / 2)
    return extrude(sk, width)


def rotate_xyz(part, rot: tuple[float, float, float]):
    return Rot(*rot) * part


def hull2d(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    return _hull(points)


def circle_pts(c: tuple[float, float], r: float, n: int = 32) -> list[tuple[float, float]]:
    return [(c[0] + r * math.cos(2 * math.pi * k / n), c[1] + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def yz_plate(outline: list[tuple[float, float]], x0: float, x1: float):
    """Prism from a (y, z) outline, extruded along +x from x0 to x1."""
    return extrude(Plane.YZ.offset(x0) * Polygon(*outline, align=None), x1 - x0)


def yz_hole(y: float, z: float, d: float, x0: float, x1: float, slot_dir: tuple[float, float] | None = None,
            slot_half: float = 0.0):
    """Cutting tool along x: round hole, or a slot of +/-slot_half along a (y, z) direction."""
    if slot_dir is None or slot_half <= 0:
        sk = Pos(y, z) * Circle(d / 2)
    else:
        ang = math.degrees(math.atan2(slot_dir[1], slot_dir[0]))
        sk = Pos(y, z) * Rot(0, 0, ang) * SlotCenterToCenter(2 * slot_half, d)
    return extrude(Plane.YZ.offset(x0) * sk, x1 - x0)


def xy_slot(x: float, y: float, d: float, z0: float, z1: float, slot_dir: tuple[float, float], slot_half: float):
    """Cutting tool along z: slot of +/-slot_half along an (x, y) direction."""
    ang = math.degrees(math.atan2(slot_dir[1], slot_dir[0]))
    return Pos(0, 0, z0) * extrude(Pos(x, y) * Rot(0, 0, ang) * SlotCenterToCenter(2 * slot_half, d), z1 - z0)


def _lock_dirs(plane: Plane, ang_deg: float):
    a = math.radians(ang_deg)
    u, v = plane.x_dir, plane.y_dir
    return u * math.cos(a) + v * math.sin(a), u * -math.sin(a) + v * math.cos(a)


def belt_lock_cut(plane: Plane, r_od: float, ang_deg: float, depth: float):
    """Cutting tool for a belt lock: two clamp pockets either side of a centre web (which holds the rim tongue between
    the slots to the wheel body) plus two belt slots open to the rim, extruded `depth` along the plane normal from
    the plane. ang_deg is measured in the plane from its x_dir toward its y_dir
    (Plane.YZ: from +Y toward +Z; Plane.XY: from +X toward +Y)."""
    r0, r1 = r_od - BELT_LOCK_POCKET_R_MM[0], r_od - BELT_LOCK_POCKET_R_MM[1]
    s0, s1 = r1 - 0.5, r_od + BELT_LOCK_SLOT_OVER_MM
    web, half = BELT_LOCK_WEB_HALF_T_MM, BELT_LOCK_POCKET_HALF_T_MM
    sk = None
    for s in (-1, 1):
        cut = Pos((r0 + r1) / 2, s * (web + half) / 2) * Rectangle(r1 - r0, half - web)
        cut += Pos((s0 + s1) / 2, s * BELT_LOCK_SLOT_T_MM) * Rectangle(s1 - s0, BELT_LOCK_SLOT_W_MM)
        sk = cut if sk is None else sk + cut
    return extrude(plane * (Rot(0, 0, ang_deg) * sk), depth)


def belt_clamp_locations(plane: Plane, r_od: float, ang_deg: float, depth: float) -> list[Location]:
    """Seated clamp blocks of a belt lock (block frame: X tangential, +Y radially out, Z axial), one under each slot,
    pressed against the pocket roof, centred in the wheel width."""
    radial, tang = _lock_dirs(plane, ang_deg)
    n = plane.z_dir
    h = BELT_CLAMP_MM[1]
    r_c = r_od - BELT_LOCK_POCKET_R_MM[1] - h / 2
    out = []
    for s in (-1, 1):
        c = plane.origin + n * (depth / 2) + radial * r_c + tang * (s * BELT_LOCK_SLOT_T_MM)
        out.append(Location(Plane(origin=c, x_dir=tang, z_dir=-n)))
    return out
