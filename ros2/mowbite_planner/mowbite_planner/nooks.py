"""Moves into the nooks a path leaves unmowed (the completion stage's second round, see complete.py): between an
obstacle and the edge, behind one, in a corner, where no straight stroke gets on and off again. A search over places
and headings (a lattice, forwards only, on arcs of turn_radius at least, the body checked at every pose): in from where
the mower turns any way to the nearest of what's left it also gets away from, on to the next nearest, and out again.
Limited by the states it looks at (STATES), not by time: the same garden always gets the same moves."""

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy
import shapely
from shapely.geometry import LineString, MultiPoint, Point, Polygon

from . import native
from .config import XY
from .drive import TURN_DEG, TURN_WIN
from .geometry import QUAD_SEGS, polygons
from .maneuvers import dubins, path_length
from .mathutil import Pose2D, normalize_angle
from .nooktree import BUCKET, HEADINGS, KEY, State, Steps, Tree, tree
from .strokes import MOVE_MIN, Kit, Move, Rest

CELL = 0.02  # m, the raster of where the body fits
STEP = 0.1  # m a state is from the next about
WIDE = 1.1  # m, the wider of the two arcs
TIGHT = TURN_WIN * 2.0 / TURN_DEG * 1.05  # m, an arc no tighter is no turn that keeps spin_margin (drive.turning)
TURN_COST = 0.15  # a step costs that much more for every heading it turns
GAIN = 0.2  # of the blade's disc still to mow for a pose to be a goal
AHEAD = 0.8  # m a goal may be further than the nearest where it mows more for its way
FAR = 8.0  # m in to the first goal, and out again, at most, NEXT m to the next one, looked at GROW m at a time
NEXT = 2.5
GROW = 0.5
TRIES = 5  # ways out looked for where the raster was wrong about one
TILE = 9.0  # m, the squares of what's left worked on one after the other, the most left first
LEAST = 0.02  # m2 left in one at least
RIM_TURN = 2  # headings apart it starts and ends facing there
DEEP = 0.4  # m into where the mower turns any way a move goes at most (further it's a drive's)
AROUND = 1.8  # m round what's left in it the search may go
STATES = 6000000  # states looked at for a plan at most
MOVES = 40  # moves from a square at most
# ways where drive.py has none: their raster, its cells at most, m either side of where a drive goes, m before the end
# a turn onto it is tried from, from JOINS places at most each time, the states looked at for a plan at most
WAY_CELL = 0.03
WAY_CELLS = 2000000
ASIDE = 1.6
JOIN = 1.2
JOINS = 12
WAY_STATES = 6000000
AWAY = 3.0  # m a section's end is from where the mower turns any way at most, for moves after it


def _even(n: int) -> int:
    """The next number the FFT is quick for."""
    while True:
        k = n
        for f in (2, 3, 5):
            while k % f == 0:
                k //= f
        if k == 1:
            return n
        n += 1


def _in_grid(geom, xs, ys, x, y) -> numpy.ndarray:
    """Whether geom contains each point of the grid of xs and ys (x, y: the points, one row of xs after the other)."""
    edges = native.edges(geom) if native.LIB is not None else None
    if edges is None:
        shapely.prepare(geom)  # (shapely 2.0 doesn't by itself, far slower then)
        return shapely.contains_xy(geom, x, y).reshape(len(xs), len(ys))
    out = numpy.empty((len(xs), len(ys)), numpy.uint8)
    native.LIB.mb_grid_in(edges.ctypes.data, len(edges), xs.ctypes.data, len(xs), ys.ctypes.data, len(ys),
                          out.ctypes.data)
    near = numpy.nonzero(out.ravel() == 2)[0]
    if len(near):
        shapely.prepare(geom)
        out.ravel()[near] = shapely.contains_xy(geom, x[near], y[near])
    return out.astype(bool)


class _Raster:
    """Where the body fits facing each heading (the first of them base), the centre in centre, between lo and hi."""

    def __init__(self, kit: Kit, centre, lo: numpy.ndarray, hi: numpy.ndarray, cell: float, base: float = 0.0,
                 drive: bool = False) -> None:
        self.kit, self.cell, self.base, self.drive, cfg = kit, cell, base, drive, kit.cfg
        self.off = cell * math.sqrt(0.5) + 1e-4  # m a place lies off the middle of its cell at most
        reach = int(max(math.hypot(x, y) for x, y in kit.fp.corners) / cell) + 3
        self.pad = reach + int((math.hypot(cfg.blade_ahead, cfg.blade_offset) + cfg.mower_width) / cell) + 8
        self.at = lo - self.pad * cell
        n, m = (_even(int(v) + 1) for v in numpy.ceil((hi - lo) / cell) + 2 * self.pad)
        self.shape = n, m
        self.axes = self.at[0] + cell * numpy.arange(n), self.at[1] + cell * numpy.arange(m)
        self.grid = [v.ravel() for v in numpy.meshgrid(*self.axes, indexing='ij')]
        a = base + numpy.arange(HEADINGS) * 2.0 * math.pi / HEADINGS
        self.blade = numpy.stack([cfg.blade_ahead * numpy.cos(a) - cfg.blade_offset * numpy.sin(a),
                                  cfg.blade_ahead * numpy.sin(a) + cfg.blade_offset * numpy.cos(a)], 1) / cell
        k = self.pad
        self.inner = numpy.zeros((n, m), bool)
        self.inner[k:-k, k:-k] = True
        ok = self._fits(self.raster(kit.fp.space), kit.fp.corners, reach, self.raster(centre) & self.inner)
        if kit.fp.blade is not None:
            over = self.raster(kit.fp.blade.zone.buffer(2.0 * self.off, 2))
            for h, (dx, dy) in enumerate(numpy.rint(self.blade).astype(int)):
                ok[h] &= ~numpy.roll(over, (-dx, -dy), (0, 1))
        # (headland_turns: no turning in the lanes' field)
        self.ok = ok.ravel()
        self.turns = self.ok if kit.field is None else (ok & ~self.raster(kit.field.buffer(self.off, 2))).ravel()
        self.size = (n // KEY + 1, m // KEY + 1)
        self.stuck = numpy.zeros(HEADINGS * self.size[0] * self.size[1], bool)  # states there's no way out from
        self.first = numpy.zeros(len(self.stuck), numpy.int32)
        self.queued, self.trees = numpy.zeros(len(self.stuck), numpy.uint32), 0  # (nooktree's, in C++)

    def raster(self, geom) -> numpy.ndarray:
        return _in_grid(geom, *self.axes, *self.grid)

    def _fits(self, space: numpy.ndarray, corners, reach: int, may: numpy.ndarray) -> numpy.ndarray:
        """For each heading and cell of may: whether the body, half a cell bigger, lies in space."""
        n, m = space.shape
        side = 2 * reach + 1
        masks = numpy.zeros((HEADINGS, side * side), numpy.uint8)
        k = numpy.arange(-reach, reach + 1) * self.cell
        kx, ky = (v.ravel() for v in numpy.meshgrid(k, k, indexing='ij'))
        for h in range(HEADINGS):
            c, s = (f(self.base + 2.0 * math.pi * h / HEADINGS) for f in (math.cos, math.sin))
            body = Polygon([(c * x - s * y, s * x + c * y) for x, y in corners]).buffer(self.off, 2)
            masks[h] = _in_grid(body, k, k, kx, ky).ravel()
        fits = numpy.zeros((HEADINGS, n, m), bool)
        if native.LIB is not None:
            native.LIB.mb_fits(space.ctypes.data, may.ctypes.data, n, m, masks.ctypes.data, HEADINGS, reach, fits.ctypes.data)
            return fits
        out = numpy.fft.rfft2(~space)
        for h in range(HEADINGS):
            i, j = numpy.divmod(numpy.nonzero(masks[h])[0], side)
            mask = numpy.zeros((n, m))
            mask[(reach - i) % n, (reach - j) % m] = 1.0
            fits[h] = numpy.fft.irfft2(out * numpy.fft.rfft2(mask), (n, m)) < 0.5
        return fits & may

    def key(self, x, y, h) -> numpy.ndarray:
        n, m = self.size
        return (h.astype(int) * n + (x + 0.5).astype(int) // KEY) * m + (y + 0.5).astype(int) // KEY

    def poses(self, way: Sequence[State]) -> List[Pose2D]:
        return [Pose2D(float(self.at[0] + self.cell * x), float(self.at[1] + self.cell * y),
                       normalize_angle(self.base + 2.0 * math.pi * h / HEADINGS)) for x, y, h in way]

    def bad(self, way: List[State]) -> Optional[int]:
        """The first of way where the body sticks out after all or the centre may not be (the raster is as good as its
        cells), None: none; not to be gone to again."""
        poses = self.poses(way)
        fits = self.kit.inside(poses, self.drive) & numpy.array(self.kit.fp.fit(poses), bool)
        if fits.all():
            return None
        for k in numpy.nonzero(~fits)[0]:
            x, y, h = way[k]
            at = (h * self.shape[0] + int(x + 0.5)) * self.shape[1] + int(y + 0.5)
            self.ok[at] = self.turns[at] = False
        return int(numpy.argmin(fits))


class _Window(_Raster):
    """A square of what's left and what's round it, and what's still to mow there."""

    def __init__(self, kit: Kit, exits, pts: numpy.ndarray, every: numpy.ndarray, cell: float) -> None:
        cfg, b = kit.cfg, shapely.bounds(kit.fp.space)
        super().__init__(kit, kit.mow.buffer(-CELL * math.sqrt(0.5), 2).difference(exits.buffer(-DEEP, 2)),
                         numpy.maximum(pts.min(0) - AROUND, b[:2]), numpy.minimum(pts.max(0) + AROUND, b[2:]), CELL)
        self.exit = out = self.raster(exits) & self.inner
        self.rim = out & ~(numpy.roll(out, KEY, 0) & numpy.roll(out, -KEY, 0) & numpy.roll(out, KEY, 1) &
                           numpy.roll(out, -KEY, 1))
        self.each = cell  # m2 a point still to mow is
        self.left = numpy.zeros(self.shape)  # those points in each cell, and whether it's this square's
        self.mine = numpy.zeros(self.shape, bool)
        for xy, whole in ((every, True), (pts, False)):
            ij = numpy.rint((xy - self.at) / CELL).astype(int)
            ij = ij[((ij >= 0) & (ij < self.shape)).all(1)]
            if whole:
                numpy.add.at(self.left, (ij[:, 0], ij[:, 1]), 1.0)
            else:
                self.mine[ij[:, 0], ij[:, 1]] = True
        r = 0.5 * cfg.mower_width / CELL
        k = numpy.arange(-int(r) - 1, int(r) + 2)
        self.disc = numpy.argwhere(k[:, None] ** 2 + k[None, :] ** 2 <= r * r) - int(r) - 1
        self.least = GAIN * math.pi * (0.5 * cfg.mower_width) ** 2
        self.gain = self._gains(self.left)

    def _gains(self, left: numpy.ndarray) -> numpy.ndarray:
        """m2 left under the blade with its middle on each cell (whole points: places worth the same are worth the same
        to the bit, on the mower's arm64 as on a PC, not what's left of the rounding picks one)."""
        n, m = left.shape
        mask = numpy.zeros((n, m))
        mask[self.disc[:, 0] % n, self.disc[:, 1] % m] = 1.0
        points = numpy.fft.irfft2(numpy.fft.rfft2(left) * numpy.conj(numpy.fft.rfft2(mask)), (n, m))
        return self.each * numpy.rint(points)

    def under(self, x, y, h) -> Tuple[numpy.ndarray, numpy.ndarray]:
        """The cell the blade's middle is in at each state."""
        return (x + self.blade[h, 0] + 0.5).astype(int), (y + self.blade[h, 1] + 0.5).astype(int)

    def goal(self, x, y, h) -> numpy.ndarray:
        """What being in each state is worth: m2 left under the blade, 0 where it's not enough."""
        i, j = self.under(x, y, h)
        return numpy.where((self.gain[i, j] >= self.least) & self.mine[i, j], self.gain[i, j], 0.0)

    def mow(self, way: List[State]) -> float:
        """Takes what the blade mows on way out: m2."""
        x, y, h = (numpy.array(v) for v in zip(*way))
        i, j = self.under(x, y, h)
        ii, jj = (i[:, None] + self.disc[:, 0]).ravel(), (j[:, None] + self.disc[:, 1]).ravel()
        before = self.left.sum()
        self.left[ii, jj] = 0.0
        r = 2 * (int(numpy.abs(self.disc).max()) + 1)
        a, b = max(ii.min() - 2 * r, 0), max(jj.min() - 2 * r, 0)
        c, d = ii.max() + 2 * r + 1, jj.max() + 2 * r + 1
        part = self._gains(self.left[a:c, b:d])
        self.gain[a + r:c - r, b + r:d - r] = part[r:-r, r:-r]
        return self.each * float(before - self.left.sum())


class Search:
    """The search: from states on to the cheapest one that's a goal, the states looked at counted."""

    def __init__(self, turn_radius: float, cell: float = CELL, states: Optional[int] = None,
                 base: float = 0.0) -> None:
        self.states = STATES if states is None else states
        self.cuts = 0
        tight = max(turn_radius + 0.02, TIGHT)
        a = 2.0 * math.pi / HEADINGS
        ways, back = [], []
        for turn, r in ((0, 0.0), (1, max(WIDE, tight)), (-1, max(WIDE, tight)), (3, tight), (-3, tight)):
            parts = abs(turn) or 2
            length = abs(turn) * a * r if turn else STEP
            way = numpy.sign(turn) * a
            h = base + numpy.arange(HEADINGS)[:, None] * a + (numpy.arange(parts)[None, :] + 0.5) * way
            to = numpy.arange(HEADINGS)[:, None] + (numpy.arange(parts)[None, :] + 1) * int(numpy.sign(turn))
            to %= HEADINGS
            cost = length * (1.0 + TURN_COST * abs(turn))
            dx, dy = (numpy.cumsum(f(h) * length / parts / cell, 1) for f in (numpy.cos, numpy.sin))
            ways.append((cost, dx, dy, to))
            before = numpy.argsort(to[:, -1])  # (the same back: the heading before by the one after)
            dx, dy, to, none = dx[before], dy[before], to[before], numpy.zeros((HEADINGS, 1))
            back.append((cost, numpy.hstack([dx[:, -2::-1], none]) - dx[:, -1:],
                         numpy.hstack([dy[:, -2::-1], none]) - dy[:, -1:],
                         numpy.hstack([to[:, -2::-1], before[:, None]])))
        self.steps, self.back = Steps(ways), Steps(back)

    def tree(self, w: _Raster, x, y, h) -> Tree:
        return tree(w, self.steps, x, y, h)

    def rim(self, w: _Window) -> Optional[Tree]:
        """The states got to from where the mower turns any way (those it doesn't get back there from into w.stuck);
        None where there's no goal among those it does."""
        i, j = numpy.nonzero(w.rim)
        some = (i % (2 * KEY) == 0) | (j % (2 * KEY) == 0)
        i, j, h = i[some], j[some], numpy.arange(0, HEADINGS, RIM_TURN)
        at = (numpy.tile(i, len(h)).astype(float), numpy.tile(j, len(h)).astype(float), numpy.repeat(h, len(i)))
        if not len(i):
            return None
        back = tree(w, self.back, *at)
        self.grow(back, FAR)
        w.stuck |= ~back.seen
        return self.tree(w, *at) if back.size and w.goal(*back.states()[:3]).any() else None

    def grow(self, tree: Tree, cost: float) -> None:
        self.states -= tree.grow(cost)

    def leaves(self, w: _Window, s: State) -> Optional[List[State]]:
        """The way out from s (None: none, kept in w.stuck with all it gets to)."""
        for _ in range(TRIES):
            tree = self.tree(w, *(numpy.array([v]) for v in s))
            out, done = None, 0
            while self.states > 0 and out is None and not (tree.whole or tree.next * BUCKET > FAR):
                self.grow(tree, min(FAR, tree.next * BUCKET + GROW))
                out, done = tree.first_in(w.exit, done) if tree.size else None, tree.size
            if out is None:
                if tree.whole:
                    w.stuck |= tree.seen
                break
            way = tree.way(out)
            if w.bad(way) is None:
                return way[1:]
        w.stuck[w.key(*(numpy.array([v]) for v in s))] = True
        return None

    def nearest(self, w: _Window, tree: Tree, far: float) -> Optional[Tuple[List[State], List[State]]]:
        """The way to a goal (w.goal) at most far m away there's a way out from, and that way: of the nearest and those
        up to AHEAD further the one worth the most for its way."""
        while self.states > 0:
            if not tree.size:
                self.grow(tree, 0.0)
            hit, worth = tree.goals(w)
            x, y, h, _, _, cost = tree.states()
            least = float(cost[hit].min()) if len(hit) else math.inf
            if tree.needs(min(least + AHEAD, far)):
                self.grow(tree, min(least + AHEAD, tree.next * BUCKET + GROW, far))
                continue
            near = cost[hit] <= min(least + AHEAD, far)
            hit, worth = hit[near], worth[near]
            if not len(hit):
                return None
            for i in hit[numpy.lexsort((hit, -worth / (cost[hit] + 0.5)))]:
                if w.stuck[w.key(x[i:i + 1], y[i:i + 1], h[i:i + 1])][0]:
                    continue
                way = tree.way(int(i))
                bad = w.bad(way)
                if bad is not None:
                    self.cuts += 1
                    tree.cut(int(i), bad)
                    break
                out = self.leaves(w, (float(x[i]), float(y[i]), int(h[i])))
                if out is not None:
                    return way, out
        return None


def part_of(kit: Kit, at: XY):
    """The part of where the mower may drive that at lies in, None without any."""
    return min(polygons(kit.roam), key=lambda p: p.distance(Point(at)), default=None)


def _exits(kit: Kit, start: Optional[XY]):
    """Where a move starts and ends: where the mower turns any way, by turn_radius' arcs where it doesn't turn on the
    spot (a circle of it round the place); of the part of where it may drive start lies in."""
    zone = shapely.intersection(kit.turn_zone, kit.free_zone)
    part = part_of(kit, start) if start is not None else None
    if part is not None:
        zone = shapely.intersection(zone, part)
    if kit.cfg.turn_on_spot:
        return zone
    return zone.buffer(-kit.cfg.turn_radius, QUAD_SEGS).buffer(kit.cfg.turn_radius, QUAD_SEGS)


def _tour(w: _Window, search: Search, tree: Tree) -> Tuple[List[State], float]:
    """In (tree: Search.rim's), from goal to goal and out again: (the states, m2 mowed), none where nothing's left to
    get to."""
    way: List[State] = []
    back: List[State] = []
    area = 0.0
    while True:
        got = search.nearest(w, tree, NEXT if way else FAR)
        if got is None:
            break
        leg, back = got
        area += w.mow(leg)
        way += leg[1:] if way else leg
        tree = search.tree(w, *(numpy.array([v]) for v in way[-1]))
    if back:
        area += w.mow(back)
    return way + back, area


def gets_away(kit: Kit, at: Pose2D) -> bool:
    """Whether the mower gets on from at, forwards, to where it turns any way (AWAY m at most)."""
    if kit.turns_at(numpy.array([[at.x, at.y]]))[0]:
        return True
    exits, here = _exits(kit, (at.x, at.y)), numpy.array([at.x, at.y])
    if exits.distance(Point(here)) > AWAY:
        return False
    w = _Raster(kit, kit.roam.buffer(-WAY_CELL * math.sqrt(0.5), 2), here - AWAY, here + AWAY, WAY_CELL, at.yaw, True)
    x, y = (here - w.at) / WAY_CELL
    tree = Search(kit.cfg.turn_radius, WAY_CELL, base=at.yaw).tree(w, numpy.array([x]), numpy.array([y]),
                                                                  numpy.array([0]))
    tree.grow(AWAY)
    x, y = (w.at[k] + WAY_CELL * v for k, v in enumerate(tree.states()[:2]))
    shapely.prepare(exits)
    return bool(shapely.contains_xy(exits, x, y).any())


class Ways:
    """Ways the search finds where drive.py has none the body fits: along where the drives go."""

    def __init__(self, kit: Kit) -> None:
        self.kit, self.states = kit, WAY_STATES

    def way(self, a: Pose2D, b: Pose2D) -> Optional[List[Pose2D]]:
        """From a to b, facing as they do, None where there's none."""
        kit, r = self.kit, self.kit.cfg.turn_radius
        path = kit.transit.path((a.x, a.y), (b.x, b.y))
        if not path or self.states <= 0:
            return None
        path = numpy.array([(a.x, a.y)] + [(p[0], p[1]) for p in path] + [(b.x, b.y)])
        aside = max(ASIDE, 2.2 * r)
        lo, hi = path.min(0) - aside, path.max(0) + aside
        if ((hi - lo) / WAY_CELL).prod() > WAY_CELLS:
            return None
        w = _Raster(kit, shapely.intersection(kit.roam, LineString(path).buffer(aside, QUAD_SEGS)).buffer(
            -WAY_CELL * math.sqrt(0.5), 2), lo, hi, WAY_CELL, a.yaw, True)
        search = Search(r, WAY_CELL, self.states, a.yaw)
        far = 1.5 * float(numpy.hypot(*numpy.diff(path, axis=0).T).sum()) + 4.0 * math.pi * r + 1.0
        start, to = ((numpy.array([p.x, p.y]) - w.at) / WAY_CELL for p in (a, b))
        tree, done, got = search.tree(w, start[:1], start[1:], numpy.array([0])), 0, None
        while got is None and search.states > 0 and not (tree.whole or tree.next * BUCKET > far):
            search.grow(tree, tree.next * BUCKET + GROW)
            x, y, h, _, _, cost = tree.states()
            off = numpy.hypot(x[done:] - to[0], y[done:] - to[1]) * WAY_CELL
            near = done + numpy.nonzero(off < JOIN)[0]
            got, done = self._joined(w, tree, near[numpy.lexsort((near, cost[near] + off[near - done]))], a, b), len(x)
        self.states = search.states
        return got

    def _joined(self, w: _Raster, tree: Tree, near: numpy.ndarray, a: Pose2D, b: Pose2D) -> Optional[List[Pose2D]]:
        """The way on to b from the first of the states near that one fits from."""
        kit, r = self.kit, max(self.kit.cfg.turn_radius, 1e-3)
        x, y, h = tree.states()[:3]
        for i in near[:JOINS]:
            at = w.poses([(float(x[i]), float(y[i]), int(h[i]))])[0]
            for turn in dubins(at, b, r, kit.step):
                last = turn.pieces[0].poses
                if path_length(last) > 3.0 * JOIN or not kit.inside(last, True).all() or not kit.fp.poses_fit(last):
                    continue
                way = _spaced(w.poses(tree.way(int(i))), kit.step)[:-1] + last
                way[0] = a
                if kit.inside(way, True).all() and kit.fp.poses_fit(way):
                    return way
        return None


def _spaced(poses: List[Pose2D], step: float) -> List[Pose2D]:
    """poses step apart at most."""
    out = poses[:1]
    for a, p in zip(poses, poses[1:]):
        n = int(math.ceil(math.hypot(p.x - a.x, p.y - a.y) / step - 1e-6))
        turn = normalize_angle(p.yaw - a.yaw)
        out += [Pose2D(a.x + (p.x - a.x) * k / n, a.y + (p.y - a.y) * k / n, normalize_angle(a.yaw + turn * k / n))
                for k in range(1, n)] + [p]
    return out


def nooks(kit: Kit, rest: Rest, start: Optional[XY] = None,
          states: Optional[int] = None) -> Tuple[List[Move], Dict[str, Any]]:
    """The moves into what's left of rest that a mower at start gets to, and how many states were looked at (states of
    them at most, None: STATES)."""
    search, moves = Search(kit.cfg.turn_radius, states=states), []
    states = search.states
    if not len(rest.pts):
        return [], {'states': 0}
    exits = _exits(kit, start)
    if exits.is_empty:
        return [], {'states': 0}
    shapely.prepare(exits)
    square = numpy.floor((rest.pts - rest.pts.min(0)) / TILE).astype(int)
    names, owner, count = numpy.unique(square, axis=0, return_inverse=True, return_counts=True)
    owner = owner.reshape(-1)
    gone = numpy.zeros(len(rest.pts), bool)
    out = 0
    for t in sorted(range(len(names)), key=lambda t: (-count[t], t)):
        mine = (owner == t) & ~gone
        if rest.cell * int(mine.sum()) < LEAST or search.states <= 0 or \
                MultiPoint(rest.pts[mine]).convex_hull.distance(exits) > AROUND:
            continue
        w = _Window(kit, exits, rest.pts[mine], rest.pts[~gone], rest.cell)
        rim = search.rim(w)
        if rim is None:
            continue
        for _ in range(MOVES):
            way, area = _tour(w, search, rim)
            if not way:
                break
            poses = _spaced(w.poses(way), kit.step)
            lines = kit.lines(poses)
            hit = rest.covered(lines) & ~gone
            if area < MOVE_MIN or not hit.any():
                continue
            if kit.turns_in_field(poses) or not (kit.inside(poses).all() and kit.fp.poses_fit(poses)):
                out += 1
                continue
            gone |= hit
            piece = int(numpy.bincount(rest.piece[hit]).argmax())
            moves.append(Move(poses, lines, piece, rest.cell * int(hit.sum())))
    return moves, {'states': states - search.states, 'nooks_out': out, 'cuts': search.cuts}
