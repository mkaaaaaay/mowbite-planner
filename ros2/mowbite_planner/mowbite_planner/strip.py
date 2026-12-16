"""drive strip (PlannerConfig.drive): a narrow area with no room to turn in it (a path), for a robot that backs up where
a plan does (OpenMower's FTC with back_up_with_plan, MowBite OS with drive_strip). Tracks along it: the middle line of
where the centre may go (its longest medial axis) and others beside it, spread across as far as the body fits, each from
the end with room to turn beyond it (the entrance) to the far end. mow_reverse false (mkay 16.12.: the blade off backing
up): each track mowed forwards, the same track backed out to the entrance with the blade off (TRANSIT, maneuver
strip_back), a flat S forwards there onto the next one, inside the area. mow_reverse true (a request's, MowBite OS):
every second track mowed backing up, a flat S backwards at the far end onto it. Backing up ends on the entrance's poses,
never out of the area, BACK_OUT_MAX m at most (as back_out). The body checked (body_fit, spin_margin as slope), the
blade's disc at every pose kept off the areas not to mow and the navigation areas, blade_over_navigation off.
PlanningError where it can't be planned: no plan forwards instead (MowBite OS' contract)."""

import dataclasses
import heapq
import math
import time
from typing import Dict, List, Optional, Sequence, Tuple

import shapely
from shapely.geometry import LineString, MultiPoint, Point

from .backing import S_STEEP, SHIFT, WHY, forced
from .config import DRIVE_SPIN_MARGIN, LANE, TRANSIT, XY, CoveragePlan, PlannerConfig, PlanningError, SegmentInfo
from .geometry import clean_polygon, inset, polygonal, polygons, union
from .handover import _lengths
from .maneuvers import path_length
from .mathutil import Pose2D, angle_diff, normalize_angle
from .space import build_space, margins_of
from .starts import BACK_OUT_MAX
from .sweep import blade, blade_over, body_out, plan_footprint

# m apart the boundary's points the middle line is found from, m between the samples along it (a pose each on every
# track), m across the body's fit is checked in, m along the edges where the strip is as narrow as its narrowest
EDGE_STEP = 0.05
STEP = 0.1
ACROSS = 0.02
NARROWEST = 0.3
# m a track's side gets further out or in at most for each m along the strip (no kinks: FTC turns on the spot where the
# heading jumps)
WIDEN = math.tan(math.radians(25.0))
# how much faster the room across grows than the way along where the middle line runs into a corner (cut there)
TAPER = 0.3
# m the middle line is smoothed over each way (a moving mean, its ends kept); at most so far at its ends it's cut where
# it turns more than END_TURN from one sample to the next (the medial axis bends off into a corner there)
SMOOTH = 0.5
HOOK = 1.0
END_TURN = math.radians(5.0)
# m from an end the robot turns round within at most (it gets to the entrance from there; on a grid this fine): the
# end with room for that is the entrance
TURN_ROOM = 1.5
TURN_STEP = 0.1
# a track turns this much at most from one step to the next (eased, EASES rounds at most: half of it between a
# pose's heading and the way it's driven, either way)
KINK = math.radians(10.0)
EASES = 12
# m a track's side comes in where the body or the blade doesn't fit, at most so many rounds; samples an S onto a track
# gets longer where it doesn't (S_TAG: an S's poses, of the track it goes onto)
S_LONGER = 5
S_TAG = -1
TRIM = 0.02
TRIMS = 30
TRIM_ALONG = 3
# poses a piece backing up has at least (MowBite OS' logic drops shorter ones)
LEAST_BACK = 3
MANEUVER = 'strip_back'


def refused(cfg: PlannerConfig) -> str:
    """Why drive strip can't be planned with cfg ('' where it can): the body unknown, or the blade allowed over the
    navigation areas (the strip's blade is checked against them)."""
    if not cfg.body:
        return 'no body set (robot_width, robot_front, robot_rear or robot_outline) to check'
    if cfg.blade_over_navigation:
        return 'only with blade_over_navigation off (the blade kept off the navigation areas backing up too)'
    return ''


def used(cfg: PlannerConfig) -> PlannerConfig:
    """What a strip is planned with: the body checked, spin_margin at least DRIVE_SPIN_MARGIN."""
    return cfg.with_overrides({'body_fit': True, 'spin_margin': max(cfg.spin_margin, DRIVE_SPIN_MARGIN)})


def centre_room(space, cfg: PlannerConfig):
    """Where the tracks' centres may go: the area as mowed (space.free) up to its line (where the centre drove
    recording it; hard edges half the body further in, the simplified line's slack), the body checked on top: the
    outermost tracks' blade half its width over the line, as on the outermost loop of an area whose line is the
    mower's centre line. A strip like a path is often recorded in and out along almost the same line."""
    return inset(space.free, cfg.simplify_tolerance + cfg.wall_half)


def middle_line(region) -> List[XY]:
    """The longest way along the medial axis of region (one polygon without holes), from one end to the other: the
    Voronoi edges of its outline's points (EDGE_STEP apart) as far as inside it, the longest of the shortest ways
    between them."""
    ring = LineString(region.exterior.coords)
    n = max(8, int(math.ceil(ring.length / EDGE_STEP)))
    pts = MultiPoint([ring.interpolate(ring.length * k / n) for k in range(n)])
    edges = shapely.voronoi_polygons(pts, only_edges=True)
    graph: Dict[XY, List[Tuple[XY, float]]] = {}
    inside = region.intersection(edges)
    for e in getattr(inside, 'geoms', [inside]):
        if e.is_empty or e.geom_type != 'LineString':
            continue
        for a, b in zip(e.coords, e.coords[1:]):
            a, b = (round(a[0], 6), round(a[1], 6)), (round(b[0], 6), round(b[1], 6))
            if a != b:
                d = math.hypot(b[0] - a[0], b[1] - a[1])
                graph.setdefault(a, []).append((b, d))
                graph.setdefault(b, []).append((a, d))
    if not graph:
        c = region.representative_point()
        return [(c.x, c.y)]
    first = min(graph)
    u = _farthest(graph, first)[0]
    v, back = _farthest(graph, u)
    out = [v]
    while out[-1] != u:
        out.append(back[out[-1]])
    return _ends(out, region)


def _ends(line: List[XY], region) -> List[XY]:
    """line without its ends where it runs into a corner of region (the room across growing faster than TAPER along
    it), then straight on from there each way as far as the room across was (to the end of region, not past it)."""
    path = LineString(line)
    n = max(2, int(math.ceil(path.length / EDGE_STEP)))
    pts = [path.interpolate(path.length * k / n) for k in range(n + 1)]
    edge = region.exterior
    r = [edge.distance(p) for p in pts]
    a, b = 0, n
    while a + 2 <= b and r[a + 2] - r[a] > TAPER * 2 * EDGE_STEP:
        a += 1
    while b - 2 >= a and r[b - 2] - r[b] > TAPER * 2 * EDGE_STEP:
        b -= 1
    if b - a < 2:
        c = pts[(a + b) // 2]
        return [(c.x, c.y)]
    out = [(p.x, p.y) for p in pts[a:b + 1]]
    for end, inner, reach in ((0, min(a + 2, b), r[a]), (-1, max(b - 2, a), r[b])):
        (x, y), (ix, iy) = out[end], (pts[inner].x, pts[inner].y)
        d = math.hypot(x - ix, y - iy)
        if d > 1e-9:
            tip = (x + (x - ix) / d * reach, y + (y - iy) / d * reach)
            if end == 0:
                out.insert(0, tip)
            else:
                out.append(tip)
    return out


def _farthest(graph, source):
    """(the node farthest from source along the graph, each node's one before on the way from source)."""
    dist, back, todo = {source: 0.0}, {}, [(0.0, source)]
    while todo:
        d, a = heapq.heappop(todo)
        if d > dist[a]:
            continue
        for b, w in graph[a]:
            if d + w < dist.get(b, math.inf):
                dist[b], back[b] = d + w, a
                heapq.heappush(todo, (d + w, b))
    return max(dist, key=lambda k: (dist[k], k)), back


def samples(line: Sequence[XY]) -> Tuple[List[XY], List[float]]:
    """line smoothed (a moving mean over SMOOTH each way, its ends kept) at points STEP apart: (the points, the
    heading along it at each)."""
    path = LineString(line)
    n = max(1, int(math.ceil(path.length / STEP)))
    raw = [path.interpolate(path.length * k / n) for k in range(n + 1)]
    w = int(round(SMOOTH / STEP))
    pts = []
    for k in range(n + 1):
        r = min(w, k, n - k)
        near = raw[k - r:k + r + 1]
        pts.append((sum(p.x for p in near) / len(near), sum(p.y for p in near) / len(near)))
    heads = []
    for k in range(n + 1):
        a, b = pts[max(0, k - 1)], pts[min(n, k + 1)]
        heads.append(math.atan2(b[1] - a[1], b[0] - a[0]) if (a != b) else (heads[-1] if heads else 0.0))
    # (the medial axis bends off into a corner at its ends: cut where it turns faster there)
    hook = int(round(HOOK / STEP))
    first, last = 0, n
    for k in range(min(hook, n)):
        if angle_diff(heads[k], heads[k + 1]) > END_TURN:
            first = k + 1
    for k in range(n, max(n - hook, first), -1):
        if angle_diff(heads[k - 1], heads[k]) > END_TURN:
            last = k - 1
    return pts[first:last + 1], heads[first:last + 1]


def extents(pts: List[XY], heads: List[float], region, fp) -> List[Optional[List[float]]]:
    """For each sample [a, b], a <= 0 <= b: how far to its left (b) and right (-a) the centre may go across it facing
    along (inside region, the body and the blade fitting: fp, steps of ACROSS), None where not even at the sample."""
    out: List[Optional[List[float]]] = []
    for (x, y), h in zip(pts, heads):
        nx, ny = -math.sin(h), math.cos(h)
        if not region.covers(Point(x, y)) or not fp.fits_pose(x, y, h):
            out.append(None)
            continue
        side = []
        for sign in (-1.0, 1.0):
            t = 0.0
            while True:
                u = t + ACROSS
                px, py = x + sign * u * nx, y + sign * u * ny
                if u > 5.0 or not region.covers(Point(px, py)) or not fp.fits_pose(px, py, h):
                    break
                t = u
            side.append(sign * t)
        out.append(side)
    return out


def smoothed(ext: List[Optional[List[float]]]) -> List[Optional[List[float]]]:
    """ext's sides (within each run of samples it has) widening and narrowing along the strip by WIDEN at most (the
    widest that keeps inside ext), then as narrow as within NARROWEST each way, then a mean over that: never wider
    than ext anywhere (the mean of minima that each count the sample itself), the tracks without kinks."""
    w, n = int(round(NARROWEST / STEP)), len(ext)
    out: List[Optional[List[float]]] = [None if e is None else [0.0, 0.0] for e in ext]
    for side in (0, 1):
        sign = -1.0 if side == 0 else 1.0  # (both sides as widths >= 0)
        v = [None if e is None else sign * e[side] for e in ext]
        for order in (range(1, n), range(n - 2, -1, -1)):
            for k in order:
                j = k - 1 if order.step == 1 else k + 1
                if v[k] is not None and v[j] is not None:
                    v[k] = min(v[k], v[j] + WIDEN * STEP)
        least = [None if v[k] is None else min(x for x in v[max(0, k - w):k + w + 1] if x is not None)
                 for k in range(n)]
        for k in range(n):
            near = [x for x in least[max(0, k - w):k + w + 1] if x is not None]
            if out[k] is not None:
                out[k][side] = sign * sum(near) / len(near)
    return out


def longest_run(ext: List[Optional[List[float]]]) -> Tuple[int, int]:
    """(first, last) sample of the longest run of ones the centre fits at, (0, -1) where there's none."""
    best, start = (0, -1), None
    for k, e in enumerate(list(ext) + [None]):
        if e is not None and start is None:
            start = k
        elif e is None and start is not None:
            if k - 1 - start > best[1] - best[0]:
                best = (start, k - 1)
            start = None
    return best


def tracks(pts, heads, ext, first: int, last: int, spacing: float) -> List[List[XY]]:
    """The tracks over samples first..last, right to left: as many as the widest place needs for spacing apart at
    most, each at its share of the width across every sample (one: the sample's middle of its sides)."""
    widest = max(ext[k][1] - ext[k][0] for k in range(first, last + 1))
    n = max(1, int(math.ceil(widest / spacing - 1e-9)) + 1) if widest > 1e-6 else 1
    out = []
    for j in range(n):
        f = 0.5 if n == 1 else j / (n - 1)
        row = []
        for k in range(first, last + 1):
            (x, y), h, (a, b) = pts[k], heads[k], ext[k]
            t = a + f * (b - a)
            row.append((x - t * math.sin(h), y + t * math.cos(h)))
        out.append(_eased(row))
    return out


def _eased(row: List[XY]) -> List[XY]:
    """row with its inner points moved towards their neighbours (a quarter each way) till it turns KINK at most from one
    step to the next, EASES times at most (the ends where they are)."""
    for _ in range(EASES):
        steps = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(row, row[1:]) if a != b]
        if all(angle_diff(a, b) <= KINK for a, b in zip(steps, steps[1:])):
            break
        row = row[:1] + [(0.25 * a[0] + 0.5 * p[0] + 0.25 * b[0], 0.25 * a[1] + 0.5 * p[1] + 0.25 * b[1])
                         for a, p, b in zip(row, row[1:], row[2:])] + row[-1:]
    return row


def _turn_room(p: Pose2D, fp, transit_space) -> bool:
    """Whether the robot turns round within TURN_ROOM of p (on a grid TURN_STEP apart, where its centre may drive: the
    area, the drivable and the navigation areas next to it), the body fitting (MowBite OS gets it to p from there,
    its arrives says)."""
    n = int(TURN_ROOM / TURN_STEP)
    near = sorted((i * i + j * j, i, j) for i in range(-n, n + 1) for j in range(-n, n + 1) if i * i + j * j <= n * n)
    for _, i, j in near:
        x, y = p.x + i * TURN_STEP, p.y + j * TURN_STEP
        if transit_space.covers(Point(x, y)) and fp.fits_turn(x, y, p.yaw, p.yaw + math.pi) and \
                fp.fits_turn(x, y, p.yaw, p.yaw - math.pi):
            return True
    return False


def _poses(row: Sequence[XY]) -> List[Pose2D]:
    """A track's points as poses facing on along it: between the step to it and the one on from it (the first and
    the last along their one step; driven either way the same body at each point, see _backing)."""
    steps = [math.atan2(b[1] - a[1], b[0] - a[0]) if a != b else None for a, b in zip(row, row[1:])]
    for k in range(len(steps) - 2, -1, -1):  # (where two points are one: the heading after it)
        if steps[k] is None:
            steps[k] = steps[k + 1]
    steps = [0.0 if h is None else h for h in steps] or [0.0]
    out = []
    for k, (x, y) in enumerate(row):
        a, b = steps[max(0, k - 1)], steps[min(k, len(steps) - 1)]
        out.append(Pose2D(x, y, normalize_angle(a + 0.5 * normalize_angle(b - a))))
    return out


def _blend(a: Sequence[XY], b: Sequence[XY], k0: int, k1: int) -> List[XY]:
    """The S from track a at sample k0 to track b at k1 (either way along): at each sample between the share of the
    way across a half cosine of the way along."""
    m = abs(k1 - k0)
    step = 1 if k1 >= k0 else -1
    out = []
    for j in range(m + 1):
        k, s = k0 + j * step, 0.5 - 0.5 * math.cos(math.pi * j / m) if m else 1.0
        out.append((a[k][0] + s * (b[k][0] - a[k][0]), a[k][1] + s * (b[k][1] - a[k][1])))
    return out


def _apart(a: Sequence[XY], b: Sequence[XY], k: int) -> float:
    return math.hypot(b[k][0] - a[k][0], b[k][1] - a[k][1])


def _s_length(a: Sequence[XY], b: Sequence[XY], k: int) -> int:
    """Samples an S from track a to b at sample k takes: about one SHIFT, longer where they're further apart than a
    flat S (S_STEEP) gets across in it."""
    return int(math.ceil(max(SHIFT, 0.5 * math.pi * _apart(a, b, k) / math.tan(S_STEEP)) / STEP))


class _Way:
    """The plan's poses and segments as they're put together, and for each pose (track, sample) it's of (the track an
    S leads to)."""

    def __init__(self, step: float) -> None:
        self.step = step  # (m between poses at most: the plan's waypoint_spacing)
        self.poses: List[Pose2D] = []
        self.segments: List[SegmentInfo] = []
        self.tags: List[Tuple[int, int]] = []

    def add(self, poses: List[Pose2D], tags: List[Tuple[int, int]], kind: str, back: bool, maneuver: str, track: int,
            blade: bool = False) -> None:
        """poses on from the last one (the first of them is it where there is one)."""
        if self.poses:
            poses, tags = poses[1:], tags[1:]
        if not poses:
            return
        start = max(0, len(self.poses) - 1)
        poses, tags = self._dense([self.poses[-1]] + poses if self.poses else poses,
                                  [self.tags[-1]] + tags if self.poses else tags)
        if self.poses:
            poses, tags = poses[1:], tags[1:]
        self.poses += poses
        self.tags += tags
        self.segments.append(SegmentInfo(kind, start, len(self.poses) - 1, back, maneuver, 0, 'lane-%d' % track,
                                         blade))

    def _dense(self, poses: List[Pose2D], tags: List[Tuple[int, int]]):
        """poses with more between where two are further apart than step (on the straight between, the heading turning
        evenly), each tagged as the one before."""
        out, got = [poses[0]], [tags[0]]
        for (a, b), t in zip(zip(poses, poses[1:]), tags[1:]):
            n = int(math.ceil(math.hypot(b.x - a.x, b.y - a.y) / self.step - 1e-9))
            turn = normalize_angle(b.yaw - a.yaw)
            for i in range(1, n):
                f = i / n
                out.append(Pose2D(a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), normalize_angle(a.yaw + f * turn)))
                got.append(got[-1])
            out.append(b)
            got.append(t)
        return out, got


def _backing(points: Sequence[XY]) -> List[Pose2D]:
    """Backing up through points (in the order driven): each pose facing against the step backed up from it (the last
    as the one before)."""
    return [Pose2D(p.x, p.y, normalize_angle(p.yaw + math.pi)) for p in _poses(points)]


def assemble(rows: List[List[XY]], mow_reverse: bool, step: float,
             longer: Optional[Dict[int, int]] = None) -> Tuple[_Way, List[int]]:
    """The way over the tracks (rows, from the entrance at sample 0), see the top, poses step apart at most, the S onto
    track j longer[j] samples longer: (it, the tracks left out: too short for the S onto them or to back up along)."""
    longer = longer or {}
    way, skipped, n = _Way(step), [], len(rows)
    last_row: Optional[int] = None  # (the track the robot is on, at the entrance unless at_far)
    at_far = False
    for j in range(n):
        row = rows[j]
        if len(row) < LEAST_BACK:
            skipped.append(j)
            continue
        if last_row is None:
            way.add(_poses(row), [(j, k) for k in range(len(row))], LANE, False, '', j)
        elif at_far:  # (mow_reverse: backwards onto it at the far end, mowed backing up)
            a, far = rows[last_row], len(row) - 1
            m = min(_s_length(a, row, far) + longer.get(j, 0), far - 1)
            s = _blend(a, row, far, far - m)
            way.add(_backing(s), [(j, S_TAG)] * (m + 1), LANE, True, 's_offset', j)
            way.add(_backing(row[far - m::-1]), [(j, far - m - i) for i in range(far - m + 1)], LANE, True, '', j)
            last_row, at_far = j, False
            continue
        else:
            a = rows[last_row]
            m = _s_length(a, row, 0) + longer.get(j, 0)
            if m >= len(row) - 1:
                skipped.append(j)
                continue
            s = _blend(a, row, 0, m)
            fwd = _poses(s + list(row[m + 1:]))
            if m:  # (a flat S mowing on, a lane's: no turn)
                way.add(fwd[:m + 1], [(j, S_TAG)] * (m + 1), LANE, False, 's_offset', j)
            way.add(fwd[m:], [(j, k) for k in range(m, len(row))], LANE, False, '', j)
        last_row = j
        if mow_reverse and j + 1 < n and len(rows[j + 1]) >= LEAST_BACK:
            at_far = True
            continue
        way.add(_backing(row[::-1]), [(j, k) for k in range(len(row) - 1, -1, -1)], TRANSIT, True, MANEUVER, j)
    if at_far:  # (the last pair's second track missing: out again along the one mowed)
        row = rows[last_row]
        way.add(_backing(row[::-1]), [(last_row, k) for k in range(len(row) - 1, -1, -1)], TRANSIT, True, MANEUVER,
                last_row)
    return way, skipped


def _entrance(pts, heads, first: int, last: int, fp, transit_space, start, arrives) -> bool:
    """Whether the strip's entrance is at its last sample (else at its first): the end the robot turns round behind
    (_turn_room) and, where it says (arrives: MowBite OS), gets to facing in; of two, the one nearer start.
    PlanningError where it's neither."""
    ends = [(False, Pose2D(pts[first][0], pts[first][1], heads[first])),
            (True, Pose2D(pts[last][0], pts[last][1], heads[last] + math.pi))]
    ok = [(flip, p) for flip, p in ends if _turn_room(p, fp, transit_space)]
    if not ok:
        raise PlanningError('drive strip: neither end of the strip has room to turn the mower round within %.1f m '
                            'beyond it (the way in)' % TURN_ROOM)
    if start is not None:
        ok.sort(key=lambda e: math.hypot(e[1].x - start[0], e[1].y - start[1]))
    if arrives is None:
        return ok[0][0]
    came = getattr(arrives, 'start', None)
    came = Pose2D(float(came[0]), float(came[1]), float(came[2])) if came is not None else None
    for flip, p in ok:
        if arrives(p, came):
            return flip
    raise PlanningError('start unreachable: no way gets to an end of the strip facing into it, at ' + ', '.join(
        '(%.2f, %.2f)' % (p.x, p.y) for _, p in ok), word='START_UNREACHABLE')


def _turned(pts, heads, ext):
    """The samples the other way along (the entrance at the last one before)."""
    return pts[::-1], [h + math.pi for h in heads[::-1]], [None if e is None else [-e[1], -e[0]] for e in ext[::-1]]


def _trim(raw, ext, bad: List[Tuple[int, int]], n: int, first: int, last: int) -> Tuple[int, int]:
    """raw narrower (to TRIM inside ext, the sides the tracks went by) on the side of each (track, sample) the body or
    the blade doesn't fit at (samples first..last, n tracks right to left), TRIM_ALONG each way; where ext has no width
    left there (or one track only) the strip ends before it, the entrance after it in its first half: (first, last)
    from now on."""
    base = first
    for j, k in bad:
        k += base
        if not first <= k <= last:
            continue
        f = 0.5 if n == 1 else j / (n - 1)
        side = 0 if f < 0.5 else 1 if f > 0.5 else None
        if side is not None and abs(ext[k][side]) > 1e-9:
            for i in range(max(first, k - TRIM_ALONG), min(last, k + TRIM_ALONG) + 1):
                if side == 0:
                    raw[i][0] = min(0.0, max(raw[i][0], ext[i][0]) + TRIM)
                else:
                    raw[i][1] = max(0.0, min(raw[i][1], ext[i][1]) - TRIM)
        elif k - first < last - k:
            first = max(first, k + 1)
        else:
            last = min(last, k - 1)
    return first, last


def _plan(space, room, cfg: PlannerConfig, way: _Way, rows, stats=None, warnings=()) -> CoveragePlan:
    a, b = rows[0][0], rows[0][-1]
    angle = math.atan2(b[1] - a[1], b[0] - a[0]) % math.pi
    return CoveragePlan(
        poses=way.poses, segments=way.segments, angle=angle, lane_spacing=cfg.lane_spacing, perimeter_loops=[],
        lanes=[(r[0], r[-1]) for r in rows], stats=dict(_lengths(way.poses, way.segments), **(stats or {})),
        warnings=list(warnings), area=space.area, free_space=space.free, robot_space=room, lane_region=room,
        angles=[angle], transit_space=space.transit_space, body_space=space.body_space, config=cfg,
        section_starts=[0], unmowed=space.unmowed)


def _bad(plan: CoveragePlan, way: _Way) -> List[Tuple[int, int]]:
    """(track, sample) of each pose the body sticks out at (body_out) or the blade reaches over what it keeps off
    (blade_over)."""
    at: Dict[tuple, List[int]] = {}
    for i, p in enumerate(plan.poses):
        at.setdefault((round(p.x, 3), round(p.y, 3), round(p.yaw, 3)), []).append(i)
    fp = plan_footprint(plan, blade=False)
    out = body_out(plan.poses, plan.segments, plan.section_starts, fp) + blade_over(plan)
    return sorted({way.tags[i] for o in out for i in at.get((o['x'], o['y'], o['yaw']), ())})


def _space(boundary, obstacles, c: PlannerConfig, drivable, keep_out, margins, reach_over, unmowed, bodies):
    """(the plan's spaces, the body's Footprint, where the tracks' centres may go: one polygon). PlanningError where
    that falls apart or has a hole (an obstacle in the strip)."""
    reach = list(reach_over) + list(unmowed)
    space, fp = build_space(boundary, obstacles, drivable, keep_out, reach, margins_of(
        boundary, obstacles, drivable, keep_out, reach, margins, c), c, True, unmowed, bodies)
    parts = sorted(polygons(centre_room(space, c)), key=lambda p: -p.area)
    if not parts:
        raise PlanningError('drive strip: no room for the mower\'s centre in the area')
    if len(parts) > 1 or parts[0].interiors:
        raise PlanningError('drive strip: the strip falls apart where the mower fits (%s): mow it forwards or '
                            'split it' % ('an obstacle in it' if parts[0].interiors else '%d parts' % len(parts)))
    return space, fp, parts[0]


def _along(space, room, fp, start, arrives, reach_over=()):
    """(the samples along the middle line from the entrance, their headings, the sides the body fits within at each,
    the first and last sample of the strip). reach_over: the navigation areas, turned round in too (driven in)."""
    # (the middle line of the area there: through a neck the centre's room is too thin for its Voronoi edges)
    lawn = max(polygons(space.free), key=lambda p: p.intersection(room).area)
    pts, heads = samples(middle_line(lawn))
    ext = extents(pts, heads, room, fp)
    first, last = longest_run(ext)
    if last - first + 1 < LEAST_BACK:
        raise PlanningError('drive strip: the body fits along less than %.1f m of the strip' % (LEAST_BACK * STEP))
    turning = polygonal(union([space.transit_space] + [clean_polygon(r) for r in reach_over]))
    if _entrance(pts, heads, first, last, fp.plain, turning, start, arrives):
        pts, heads, ext = _turned(pts, heads, ext)
        first, last = len(pts) - 1 - last, len(pts) - 1 - first
    return pts, heads, ext, first, last


def _fitted(space, room, c: PlannerConfig, pts, heads, raw, first: int, last: int):
    """(the way over the tracks, the tracks, those left out), narrowed where the body or the blade doesn't fit
    (_trim, TRIMS rounds at most). PlanningError where it still doesn't."""
    longer: Dict[int, int] = {}
    for _ in range(TRIMS + 1):
        ext = smoothed(raw)  # (once from what the body fits at, narrowed: without the kinks narrowing makes)
        rows = tracks(pts, heads, ext, first, last, c.lane_spacing)
        way, skipped = assemble(rows, c.mow_reverse, c.waypoint_spacing, longer)
        if not way.poses:
            raise PlanningError('drive strip: no track long enough to back up along')
        bad = _bad(_plan(space, room, c, way, rows), way)
        if not bad:
            return way, rows, skipped
        for j in {j for j, k in bad if k == S_TAG}:  # (an S too steep there: flatter)
            longer[j] = longer.get(j, 0) + S_LONGER
        first, last = _trim(raw, ext, [(j, k) for j, k in bad if k != S_TAG], len(rows), first, last)
        if last - first + 1 < LEAST_BACK:
            break
    raise PlanningError('drive strip: the body or the blade sticks out at %d places along the tracks, however '
                        'narrow' % len(bad))


def planned(boundary, obstacles, cfg: PlannerConfig, start, drivable=(), keep_out=(), margins=(), reach_over=(),
            unmowed=(), bodies=(), arrives=None, mowed=None) -> CoveragePlan:
    """The plan for drive strip (see the top), plan_coverage's arguments (start: where the robot is, the nearer end
    with room to turn the entrance; arrives: see starts.py). Its config: cfg with the body check turned on (its
    warnings say where that was); stats['strip']: {tracks, left_out (the tracks too short, from 1), entrance [x, y],
    left_m2 (m2 the blade doesn't get to)}."""
    t0 = time.perf_counter()
    why = refused(cfg)
    if why:
        raise PlanningError('drive strip: ' + why)
    if mowed is not None:
        raise PlanningError('drive strip: no leftovers planned (the tracks go in and out only)')
    c = used(cfg)
    space, fp, room = _space(boundary, obstacles, c, drivable, keep_out, margins, reach_over, unmowed, bodies)
    pts, heads, ext, first, last = _along(space, room, fp, start, arrives, reach_over)
    way, rows, skipped = _fitted(space, room, c, pts, heads, ext, first, last)
    longest = max(path_length(way.poses[s.start:s.end + 1]) for s in way.segments if s.reverse)
    if longest > BACK_OUT_MAX:  # (as far as back_out backs up)
        raise PlanningError('drive strip: %.1f m to back up along, %.0f m at most: split the area' % (
            longest, BACK_OUT_MAX))
    outside = [i for s in way.segments if s.reverse for i in range(s.start, s.end + 1)
               if not space.area.covers(Point(way.poses[i].x, way.poses[i].y))]
    if outside:  # (never: the tracks lie in the area; MowBite OS refuses a plan backing up out of it)
        raise PlanningError('drive strip: backing up out of the area at %d poses' % len(outside))
    notes = forced(cfg)
    warnings = ['drive strip: %s, %s' % (' and '.join(notes), WHY)] if notes else []
    warnings += ['drive strip: track %d of %d left out (too short for the S onto it or to back up along)' % (
        j + 1, len(rows)) for j in skipped]
    own = dataclasses.replace(cfg, body_fit=True, spin_margin=c.spin_margin)
    plan = _plan(space, room, own, way, rows, warnings=warnings)
    left = space.free.difference(_mowed(plan))
    back = sum(path_length(way.poses[s.start:s.end + 1]) for s in way.segments if s.reverse)
    told = {'tracks': len(rows), 'left_out': [j + 1 for j in skipped],
            'entrance': [round(rows[0][0][0], 3), round(rows[0][0][1], 3)], 'left_m2': round(left.area, 3)}
    turns = {'turns_' + k: 0 for k in ('u_turn', 'bulb', 'detour', 'pivot', 'fallback')}  # (every plan's stats)
    return dataclasses.replace(plan, stats=dict(
        plan.stats, **turns, loops=0, cells=0, area=space.free.area, edge_slots=len(space.slots), timings={},
        planning_time=time.perf_counter() - t0,
        chosen={'lane_spacing': round(c.lane_spacing, 4), 'perimeter_passes': 0, 'mode': 'fixed'},
        drive='strip', lanes=len(rows) - len(skipped), backing_m=back, strip=told))


def _mowed(plan: CoveragePlan):
    """Where the blade mows along the plan (not backing up with the blade off)."""
    runs = [plan.poses[s.start:s.end + 1] for s in plan.segments if s.kind != TRANSIT or s.blade]
    return blade(plan.config, *runs, whole=True)
