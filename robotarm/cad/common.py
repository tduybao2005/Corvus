"""Shared CAD helpers: bed-fit check, cylinder-face queries, box tubes, GT2 tooth rings."""
from __future__ import annotations

import math

from build123d import (Align, Box, Circle, GeomType, PolarLocations, Pos, Rot, extrude)

from ..params import gt2_pd

BED_MM = (300.0, 300.0, 300.0)
CLEAR = {"M2": 2.4, "M3": 3.4, "M4": 4.5, "M5": 5.5, "M6": 6.5, "M8": 8.4}
TESS_TOL_MM = 0.02

GT2_OD_REDUCTION_MM = 0.508      # pulley OD = PD - 2 x pitch-line offset (0.254)
GT2_GROOVE_R_MM = 0.555
GT2_GROOVE_DEPTH_MM = 0.75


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
