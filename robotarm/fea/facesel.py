"""Face selection shared by robotarm.fea.cases (build123d side) and freecad_job (inside freecad.cmd).

Stdlib only and no package-relative imports: freecad_job imports this file as a top-level module.

A selector is a dict {"kind", "center", "axis", "radius", "window"}; a face descriptor is a dict
{"type": "cylinder"|"plane"|other, "axis", "origin" (cylinders: a point on the axis), "radius", "mid" (centre of mass)}.
"""
from __future__ import annotations

import math

TOL_MM = 0.05
PARALLEL_TOL = 1e-3


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _norm(a):
    return math.sqrt(_dot(a, a))


def _unit(a):
    n = _norm(a)
    return (a[0] / n, a[1] / n, a[2] / n)


def matches(sel: dict, face: dict) -> bool:
    """cylinder: same radius, parallel axis, axis line through sel centre. plane: parallel normal (either sign),
    plane through sel centre. window > 0 additionally bounds the face's centre of mass: along the axis for a
    cylinder, within the plane for a plane."""
    ax = _unit(sel["axis"])
    kind = sel["kind"]
    if kind == "cylinder":
        if face["type"] != "cylinder" or abs(face["radius"] - sel["radius"]) > TOL_MM:
            return False
        fa = _unit(face["axis"])
        if _norm(_cross(ax, fa)) > PARALLEL_TOL:
            return False
        d = _sub(sel["center"], face["origin"])
        t = _dot(d, fa)
        if _norm(_sub(d, (fa[0] * t, fa[1] * t, fa[2] * t))) > TOL_MM:
            return False
    elif kind == "plane":
        if face["type"] != "plane" or _norm(_cross(ax, _unit(face["axis"]))) > PARALLEL_TOL:
            return False
        if abs(_dot(_sub(face["mid"], sel["center"]), ax)) > TOL_MM:
            return False
    else:
        raise ValueError(f"unknown selector kind {kind!r}")
    w = sel.get("window", 0.0)
    if w > 0:
        d = _sub(face["mid"], sel["center"])
        t = _dot(d, ax)
        dist = abs(t) if kind == "cylinder" else _norm(_sub(d, (ax[0] * t, ax[1] * t, ax[2] * t)))
        if dist > w:
            return False
    return True
