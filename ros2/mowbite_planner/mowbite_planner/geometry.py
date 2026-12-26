"""shapely helpers. The planner needs shapely 2.0 or newer (mowbite_planner.REQUIRES, the nodes check it at their
start): strokes.py uses shapely 2's own functions.

buffer() takes the buffer resolution as the second positional argument (`quad_segs`) and the join style as a plain
number everywhere.
"""

import math
from typing import Iterable, Iterator, List, Sequence, Tuple

from shapely.errors import ShapelyError
from shapely.geometry import LineString, MultiPolygon, Point, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import polygonize, unary_union

try:
    from shapely.validation import make_valid
except ImportError:  # shapely before 1.8 (Ubuntu 20.04, ROS Noetic)
    make_valid = None

XY = Tuple[float, float]

JOIN_ROUND = 1
JOIN_MITRE = 2
# segments per quarter circle of a round buffer: 10 degrees per segment, like the arcs of the turns
QUAD_SEGS = 9


# m, the widest gap between areas closed round by two of them or more that's taken as part of them (joined): drawn
# areas meant to meet leave such slivers (a straight line along a curved edge); the body may go over them
JOIN_GAP = 0.05
# m2 an obstacle's line goes round twice for crossed to tell of it
TWICE = 0.05


def joined(polys: Sequence) -> object:
    """The union of areas (valid polygons) with its holes that are no wider than JOIN_GAP and that two of the areas or
    more close round filled; nothing else of it changed (an edge to the outside nor an obstacle)."""
    polys = [p for p in polys if p is not None and not p.is_empty]
    whole = union(polys)
    parts, filled = [], False
    for part in polygons(whole):
        kept = []
        for ring in part.interiors:
            hole = Polygon(ring)
            if hole.buffer(-JOIN_GAP / 2).is_empty and sum(p.distance(hole) <= 1e-9 for p in polys) >= 2:
                filled = True
            else:
                kept.append(ring)
        parts.append(Polygon(part.exterior, kept))
    return union(parts) if filled else whole


def polygons(geom) -> Iterator[Polygon]:
    """The polygons in any geometry (Polygon, MultiPolygon, GeometryCollection), empty ones skipped, by their lower
    left corner (minx, miny): the same order whatever order GEOS gives them in."""
    return iter(sorted(_polygons(geom), key=lambda p: p.bounds[:2]))


def _polygons(geom) -> Iterator[Polygon]:
    if geom is None or geom.is_empty:
        return
    if isinstance(geom, Polygon):
        yield geom
    elif hasattr(geom, 'geoms'):
        for g in geom.geoms:
            yield from _polygons(g)


def polygonal(geom):
    """Only the area of a geometry, as one oriented Polygon or MultiPolygon (outlines ccw, holes cw)."""
    parts = [orient(p, 1.0) for p in polygons(geom) if p.area > 1e-9]
    if not parts:
        return Polygon()
    return parts[0] if len(parts) == 1 else MultiPolygon(parts)


def clean_polygon(points: Sequence[Sequence[float]]):
    """A valid area from a list of (x, y): closing point optional, any orientation, self intersections
    fixed. Empty if there's no area."""
    pts = [(float(p[0]), float(p[1])) for p in points]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if len(pts) < 3 or not all(math.isfinite(c) for p in pts for c in p):
        return Polygon()
    poly = Polygon(pts)
    if not poly.is_valid:
        # a figure eight becomes its two loops (buffer(0) would drop one of them). Without make_valid the
        # faces the outline encloses are the same
        if make_valid is not None:
            poly = make_valid(poly)
        else:
            poly = unary_union(list(polygonize(unary_union(LineString(pts + [pts[0]])))))
    return polygonal(poly)


def closed_polygon(points: Sequence[Sequence[float]]):
    """clean_polygon of an obstacle or an area to keep out of: everything its line goes round, also what it goes round
    twice (recorded driving round it one and a half times or twice: by clean_polygon's rule that's outside of it)."""
    poly = clean_polygon(points)
    if poly.is_empty:
        return poly
    pts = [(float(p[0]), float(p[1])) for p in points]
    if Polygon(pts).is_valid:
        return poly
    whole = polygonal(unary_union(list(polygonize(unary_union(LineString(pts + [pts[0]]))))))
    # (nothing gone round twice: as clean_polygon has it, to the bit)
    return whole if whole.area > poly.area + 1e-9 else poly


def crossed(rings: Sequence[Sequence[Sequence[float]]], area, what: str = 'obstacles') -> List[str]:
    """The warning where the line of some of these rings (obstacles) in area goes round a part of them twice (TWICE m2
    at least: not the bit where a recording ends past its start), see closed_polygon. [] where none."""
    twice = []
    for r in rings:
        whole = closed_polygon(r)
        if not whole.is_empty and whole.area - clean_polygon(r).area >= TWICE and whole.intersects(area):
            twice.append(whole.representative_point())
    if not twice:
        return []
    return [f'{len(twice)} {what} with a line that crosses itself and goes round a part of them twice (recorded '
            'driving round more than once?), kept out of everything inside it: record them again going round once, the '
            f'first at ({twice[0].x:.2f}, {twice[0].y:.2f})']


def shapeless(rings: Sequence[Sequence[Sequence[float]]], area, what: str = 'obstacles') -> List[str]:
    """The warning where some of these rings (obstacles) with a point in area have no area themselves (fewer than 3
    points, or all on one line, see clean_polygon): left out, the plan goes over where they are. [] where none."""
    gone = [r for r in rings if clean_polygon(r).is_empty and any(area.covers(Point(p[0], p[1])) for p in r)]
    if not gone:
        return []
    x, y = gone[0][0][0], gone[0][0][1]
    return [f'{len(gone)} {what} left out, no area (fewer than 3 points, or all on one line), the first at '
            f'({float(x):.2f}, {float(y):.2f})']


def ring_warnings(obstacles, keep_out, unmowed, area) -> List[str]:
    """What a plan of area says of its obstacles' lines, and its areas' to keep out of or not to mow."""
    return shapeless(obstacles, area) + crossed(obstacles, area) + crossed(keep_out, area, 'areas to keep out of') + \
        crossed(unmowed, area, 'areas not to mow')


def union(geoms: Iterable) -> object:
    geoms = [g for g in geoms if g is not None and not g.is_empty]
    if not geoms:
        return Polygon()
    try:
        return unary_union(geoms)
    except ShapelyError:
        # GEOS now and then buffers a way that crosses itself into a polygon crossing itself, the union fails on it:
        # those made valid first (a figure eight its two loops, see clean_polygon)
        return unary_union([g if g.is_valid else make_valid(g) if make_valid is not None else g.buffer(0)
                            for g in geoms])


def subtract(geom, parts: Sequence) -> object:
    """geom minus all the parts. Where GEOS can't take their union away (a TopologyException, seen with
    shapely 1.7 on a few dozen loop strips), one part after the other."""
    whole = union(parts)
    if whole.is_empty:
        return geom
    try:
        return geom.difference(whole)
    except ShapelyError:
        for part in parts:
            geom = geom.difference(part)
        return geom


def inset(geom, distance: float):
    """The area shrunk by `distance` (grown if negative), round where it bends around inside corners."""
    if distance == 0:
        return polygonal(geom)
    return polygonal(geom.buffer(-distance, QUAD_SEGS, join_style=JOIN_ROUND))


def rings(geom) -> List[Tuple[str, List[XY]]]:
    """('outline' | 'hole', closed point list without the repeated end) of every ring, outlines ccw, holes cw. The
    polygons as polygons() gives them, the holes of each by their lower left corner."""
    out = []
    for poly in polygons(geom):
        poly = orient(poly, 1.0)
        out.append(('outline', list(poly.exterior.coords)[:-1]))
        for hole in sorted(poly.interiors, key=lambda h: h.bounds[:2]):
            out.append(('hole', list(hole.coords)[:-1]))
    return out
