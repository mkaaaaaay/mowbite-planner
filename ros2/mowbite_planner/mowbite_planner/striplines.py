"""drive strip's lines (strip.py): the middle line of a narrow area, how far beside it the body fits, the tracks spread
across that and the S from one onto the next."""

import heapq
import math
from typing import Dict, List, Optional, Sequence, Tuple

import shapely
from shapely.geometry import LineString, MultiPoint, Point

from .backing import S_STEEP, SHIFT
from .config import XY
from .mathutil import angle_diff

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
# a track turns this much at most from one step to the next (eased, EASES rounds at most: half of it between a
# pose's heading and the way it's driven, either way)
KINK = math.radians(10.0)
EASES = 12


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


def smoothed(ext: List[Optional[List[float]]], front: float = 0.0, rear: float = 0.0) -> List[Optional[List[float]]]:
    """ext's sides (within each run of samples it has) widening and narrowing along the strip by WIDEN at most (the
    widest that keeps inside ext), then as narrow as within NARROWEST each way, then a mean over that: never wider
    than ext anywhere (the mean of minima that each count the sample itself), the tracks without kinks. Then widening
    no faster than the nose (front m ahead of the centre, the body facing along the track) stays inside ext, narrowing
    than the tail (rear m behind) does: ever closer to it."""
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
            v[k] = None if v[k] is None else sum(near) / len(near)
        for order, reach in ((range(1, n), front), (range(n - 2, -1, -1), rear)):
            for k in order:
                j = k - 1 if order.step == 1 else k + 1
                if v[k] is not None and v[j] is not None:
                    v[k] = min(v[k], v[j] + max(0.0, sign * ext[k][side] - v[j]) * STEP / max(STEP, reach))
        for k in range(n):
            if out[k] is not None:
                out[k][side] = sign * v[k]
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


def _shares(m: int, flat: int = 0, front: float = 0.0) -> List[float]:
    """An S's m + 1 shares of the way across: a half cosine of the way along; with flat (samples, fewer than m) one
    that long only as far as the nose, front m ahead, gets no further across than the S does: ever closer to it."""
    if not flat:
        return [0.5 - 0.5 * math.cos(math.pi * j / m) if m else 1.0 for j in range(m + 1)]
    out = [0.0]
    for j in range(1, m + 1):
        out.append(min(0.5 - 0.5 * math.cos(math.pi * min(1.0, j / flat)),
                       out[-1] + (1.0 - out[-1]) * STEP / max(STEP, front)))
    return [s / out[-1] for s in out]


def _blend(a: Sequence[XY], b: Sequence[XY], k0: int, k1: int, flat: int = 0, front: float = 0.0) -> List[XY]:
    """The S from track a at sample k0 to track b at k1 (either way along, _shares; the other way along, backing up,
    the nose is off a's side as long as off b's forwards)."""
    step = 1 if k1 >= k0 else -1
    shares = _shares(abs(k1 - k0), flat, front)
    if step < 0:
        shares = [1.0 - s for s in shares[::-1]] if flat else shares
    return [(a[k][0] + s * (b[k][0] - a[k][0]), a[k][1] + s * (b[k][1] - a[k][1]))
            for k, s in zip(range(k0, k1 + step, step), shares)]


def _apart(a: Sequence[XY], b: Sequence[XY], k: int) -> float:
    return math.hypot(b[k][0] - a[k][0], b[k][1] - a[k][1])


def _s_length(a: Sequence[XY], b: Sequence[XY], k: int) -> int:
    """Samples an S from track a to b at sample k takes: about one SHIFT, longer where they're further apart than a
    flat S (S_STEEP) gets across in it."""
    return int(math.ceil(max(SHIFT, 0.5 * math.pi * _apart(a, b, k) / math.tan(S_STEEP)) / STEP))
