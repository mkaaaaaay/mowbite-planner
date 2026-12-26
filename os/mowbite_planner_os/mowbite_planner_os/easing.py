"""Easing onto a pose in the middle of an outermost loop and off it, along the edge's line: driven straight there the
mower's nose swings out over the edge from a few degrees off the line's way on (plan_transit's gentlest merge turns by
15), and turning on the spot there does too. Like the way onto a plan's first loop (mowbite_planner.lead)."""

import math
from typing import Iterator, List, Optional, Sequence, Tuple

from shapely.geometry import Point, Polygon

from mowbite_planner.config import XY
from mowbite_planner.geometry import clean_polygon, closed_polygon, inset, polygons
from mowbite_planner.lead import LEAD_TURN
from mowbite_planner.mathutil import Pose2D, angle_diff

# m along the line and m off the pose's distance from it, on the side away from the edge: the offset (3 - 2 u) u^2 of u
# from 0 at the pose to 1
LENGTHS = (1.5, 2.0, 3.0, 4.0)
OFFS = (0.45, 0.3, 0.2, 0.15)
# m the pose may be off the closest line at most, rad off its way there: else it's on no loop along it
NEAR = 0.35
# m, the corners of the loop towards the lawn rounded so: tried one after the other (the pose no further off it than
# OFF_LINE then), an arc turning LEAD_TURN at most needs some
ROUND = (0.0, 0.7, 1.0)
OFF_LINE = 0.05
ALONG = math.radians(20.0)
# the blade kept off the edge (ahead of the mower's centre), onto a loop: the share of a way's length it's on its line
# for at the end, the centre drawn in behind it (the first that does), and m past that line at most (a mm or two are
# allowed anyway)
BLADE_ON = (0.3, 0.4, 0.5, 0.6, 0.7)
BLADE_PAST = 0.0015


def _loop(at: Pose2D, areas: Sequence[Sequence[Sequence[float]]], obstacles: Sequence[Sequence[Sequence[float]]],
          radius: float) -> Optional[Tuple[object, float, float, bool]]:
    """(the loop as far off the closest line as at, its corners rounded, m along it to at, 1.0 with its points or -1.0,
    whether the edge lies round it: an area's, not an obstacle's), None where at is on none."""
    p, best = Point(at.x, at.y), None
    for k, rings in enumerate((areas, obstacles)):
        for ring in rings:
            for poly in polygons((closed_polygon if k else clean_polygon)(ring)):
                far = poly.exterior.distance(p)
                if far <= NEAR and (best is None or far < best[0]):
                    best = far, Polygon(poly.exterior), k == 0
    if best is None:
        return None
    far, poly, area = best
    loop = inset(poly, far if poly.contains(p) else -far)
    if radius > 0.0 and area:
        loop = inset(inset(loop, radius), -radius)
    line = min((g.exterior for g in polygons(loop)), key=lambda e: e.distance(p), default=None)
    if line is None or line.distance(p) > OFF_LINE:
        return None
    s = line.project(p)
    a, b = (line.interpolate((s + d) % line.length) for d in (-0.05, 0.05))
    way = math.atan2(b.y - a.y, b.x - a.x)
    if angle_diff(way, at.yaw) <= ALONG:
        return line, s, 1.0, area
    if angle_diff(way + math.pi, at.yaw) <= ALONG:
        return line, s, -1.0, area
    return None


def eased(at: Pose2D, onto: bool, areas: Sequence[Sequence[Sequence[float]]],
          obstacles: Sequence[Sequence[Sequence[float]]], step: float, ahead: float = 0.0) -> Iterator[List[Pose2D]]:
    """The ways along the loop at is on, onto it there (onto: ending at at) or off it (starting there), `step` apart,
    turning LEAD_TURN at most from one pose to the next; nothing's checked against the map. ahead: m the blade is ahead
    of the centre, kept off the edge: onto the loop it's on its line first, the centre drawn in behind it (_drawn)."""
    for radius in ROUND:
        got = _loop(at, areas, obstacles, radius)
        if got is not None:
            yield from _along(at, onto, *got, step, ahead if onto else 0.0)


def _drawn(m: int, step: float, ahead: float, off: float) -> Optional[List[float]]:
    """The centre's offsets onto a loop, m steps from its end to where it's off it, the blade ahead going there on
    (3 - 2 u) u^2 and on its line for the last BLADE_ON of the way: the centre o follows as a trailer does, ahead * o' =
    blade - o (driven straight there it swings out over the line, sqrt(R^2 + ahead^2) - R on an arc of R). It ends right
    on the line, the blade past it by what's left of that; None where that's more than BLADE_PAST."""
    fine = 10
    for on in BLADE_ON:
        o, back = off, [off]
        for k in range(m * fine, 0, -1):
            u = max(0.0, ((k - 0.5) / (m * fine) - on) / (1.0 - on))
            o += (off * u * u * (3.0 - 2.0 * u) - o) * (1.0 - math.exp(-step / fine / ahead))
            if (k - 1) % fine == 0:
                back.append(o)
        past = o / (1.0 - math.exp(-m * step / ahead))
        if past <= BLADE_PAST:
            return [q - past * (1.0 - math.exp(-k * step / ahead)) for k, q in zip(range(m, -1, -1), back)][::-1]
    return None


def _along(at: Pose2D, onto: bool, line, s: float, sign: float, area: bool, step: float,
           ahead: float) -> Iterator[List[Pose2D]]:
    ccw = line.is_ccw
    sign = -sign if onto else sign  # (away from at)
    n = int(math.ceil(min(LENGTHS[-1], 0.9 * line.length) / step))
    base: List[XY] = [line.interpolate((s + sign * k * step) % line.length).coords[0] for k in range(-1, n + 2)]
    dx, dy = at.x - base[1][0], at.y - base[1][1]
    side = (1.0 if ccw else -1.0) * (1.0 if area else -1.0) * sign  # (1: away from the edge is to the left, this way)
    normals = []
    for a, b in zip(base, base[2:]):
        far = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.0
        normals.append((-side * (b[1] - a[1]) / far, side * (b[0] - a[0]) / far))
    for length in LENGTHS:
        m = int(round(length / step))
        if m > n:
            return
        for off in OFFS:
            offsets = _drawn(m, step, ahead, off) if ahead > 0 else \
                [off * (k / m) * (k / m) * (3.0 - 2.0 * (k / m)) for k in range(m + 1)]
            if offsets is None:
                continue
            pts = []
            for k in range(m + 1):
                o = offsets[k]
                pts.append((base[k + 1][0] + dx + o * normals[k][0], base[k + 1][1] + dy + o * normals[k][1]))
            if onto:
                pts.reverse()
            yaws = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(pts, pts[1:])]
            way = [Pose2D(x, y, h) for (x, y), h in zip(pts, yaws + yaws[-1:])]
            way[-1 if onto else 0] = at
            if all(angle_diff(a.yaw, b.yaw) <= LEAD_TURN for a, b in zip(way, way[1:])):
                yield way
