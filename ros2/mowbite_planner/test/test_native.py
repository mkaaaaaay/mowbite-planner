"""The C++ (planner.cpp) says what the Python does, to the bit; skipped where it isn't built."""

import contextlib
import math
import random

import numpy
import pytest
from shapely.geometry import LineString, MultiLineString, Point, Polygon

from mowbite_planner import drive, loopfit, maneuvers, native, nooks, order, pursuit, strokes, trace, transit
from mowbite_planner.config import PlannerConfig
from mowbite_planner.footprint import Blade, Footprint
from mowbite_planner.mathutil import Pose2D

pytestmark = pytest.mark.skipif(native.LIB is None, reason='the C++ is not built')
LAWN = Polygon([(0, 0), (9, 0.3), (12, 4), (8, 5), (8.5, 9), (1, 8), (-0.5, 4)],
               [[(3, 3), (4, 3.2), (4.2, 4), (3.1, 4.1)], [(6, 6), (6.1, 6), (6.1, 6.1), (6, 6.1)]])
RECT = ((0.43, 0.2), (-0.14, 0.2), (-0.14, -0.2), (0.43, -0.2))
SHAPE = ((0.6, 0.15), (0.54, 0.235), (0.1, 0.235), (0.1, 0.18), (-0.12, 0.18), (-0.12, -0.235), (0.54, -0.235))


@contextlib.contextmanager
def python():
    """Worked out in Python in here."""
    lib, poses = native.LIB, native.POSES
    native.LIB = native.POSES = None
    try:
        yield
    finally:
        native.LIB, native.POSES = lib, poses


@pytest.mark.parametrize('corners', [RECT, SHAPE])
@pytest.mark.parametrize('spin', [0.0, 0.05])
def test_body(corners, spin):
    """The same at random poses (many right by the edges, a corner on one or the body along one) and turning there."""
    cfg = PlannerConfig(mower_width=0.18, blade_ahead=0.17)
    blade = Blade.of(Polygon([(9, 0.3), (12, 4), (14, 0)]), cfg)
    space = LAWN.buffer(-0.03)
    quick = Footprint(space, corners, spin, blade=blade)
    with python():
        plain = Footprint(space, corners, spin, blade=blade)
    assert quick._body is not None and plain._body is None
    rnd, poses = random.Random(5), []
    for ring in (space.exterior, *space.interiors):
        for _ in range(1500):
            at = rnd.random() * ring.length
            p, q = ring.interpolate(at), ring.interpolate(at + 1e-3)
            yaw = math.atan2(q.y - p.y, q.x - p.x) + rnd.choice((0.0, math.pi / 2, math.pi, rnd.uniform(-3, 3)))
            x, y = rnd.choice(corners) if rnd.random() < 0.5 else (0.0, rnd.uniform(-0.5, 0.5))
            c, s = math.cos(yaw), math.sin(yaw)
            poses.append(Pose2D(p.x - c * x + s * y, p.y - s * x - c * y, yaw))
    poses += [Pose2D(rnd.uniform(-1, 13), rnd.uniform(-1, 10), rnd.uniform(-4, 4)) for _ in range(1500)]
    want = plain.fit(poses)
    assert quick.fit(poses) == want and 0.1 < sum(want) / len(want) < 0.9
    assert [quick.fits_pose(*p) for p in poses[::5]] == want[::5]
    turns = [(p.x, p.y, p.yaw, p.yaw + rnd.uniform(-3.2, 3.2), rnd.random() < 0.3) for p in poses[::4]]
    want = [plain.fits_turn(*t) for t in turns]
    assert [quick.fits_turn(*t) for t in turns] == want and any(want)


def test_ring():
    """The same length along a ring, to the bit, over its start too."""
    rnd = random.Random(3)
    quick = pursuit._Ring(LAWN.exterior.coords[:-1])
    asked = [(rnd.uniform(-1, 13), rnd.uniform(-1, 10), rnd.uniform(0, quick.length), 0.85) for _ in range(3000)]
    got = [quick.project(*a) for a in asked]
    with python():
        assert got == [pursuit._Ring(LAWN.exterior.coords[:-1]).project(*a) for a in asked]


def test_raster():
    """The same cells in an area, those right on its edges too, and the same where the body fits."""
    class Kit:
        cfg, field = PlannerConfig(mower_width=0.18, blade_ahead=0.17), None
        fp = Footprint(LAWN, RECT)
    lo, hi = numpy.array([-0.5, 0.0]), numpy.array([12.0, 9.0])
    quick = nooks._Raster(Kit, LAWN, lo, hi, 0.05)
    square = Polygon([(quick.axes[0][30], quick.axes[1][30]), (quick.axes[0][90], quick.axes[1][30]),
                      (quick.axes[0][90], quick.axes[1][95]), (quick.axes[0][30], quick.axes[1][95])])
    got = [quick.raster(g) for g in (LAWN, square, LAWN.difference(square), Point(3, 3).buffer(1))]
    with python():
        plain = nooks._Raster(Kit, LAWN, lo, hi, 0.05)
        want = [plain.raster(g) for g in (LAWN, square, LAWN.difference(square), Point(3, 3).buffer(1))]
    assert numpy.array_equal(quick.ok, plain.ok) and quick.ok.any()
    for a, b in zip(got, want):
        assert numpy.array_equal(a, b)


def test_search():
    """The same states in the same order, the same goals and ways."""
    class Kit:
        cfg, field = PlannerConfig(mower_width=0.18, blade_ahead=0.17), None
        fp = Footprint(LAWN, RECT)
    lo, hi = numpy.array([-0.5, 0.0]), numpy.array([12.0, 9.0])

    def tree():
        w = nooks._Raster(Kit, LAWN, lo, hi, 0.05)
        t = nooks.Search(0.3, 0.05).tree(w, *(numpy.array([v]) for v in (w.shape[0] // 2 + 0.3, w.shape[1] // 2, 7)))
        for far in (0.0, 0.5, 3.0):
            t.grow(far)
        return w, t
    _, quick = tree()
    with python():
        _, plain = tree()
    assert type(quick) is not type(plain) and quick.size == plain.size > 5000
    for a, b in zip(quick.states(), plain.states()):
        assert numpy.array_equal(a, b)
    assert all(quick.way(i) == plain.way(i) for i in (0, 77, plain.size - 1))


def test_ways():
    """The same ways free or not: at random, along the edges, from corner to corner, through one point only."""
    quick = transit.TransitPlanner(LAWN)
    with python():
        plain = transit.TransitPlanner(LAWN)
    assert quick._area is not None and plain._area is None
    rnd = random.Random(7)
    corners = [c for ring in (LAWN.exterior, *LAWN.interiors) for c in ring.coords]
    wider = [c for p in quick._polys for ring in (p.exterior, *p.interiors) for c in ring.coords]

    def point():
        return rnd.choice((rnd.choice(corners), rnd.choice(wider), (rnd.uniform(-1, 13), rnd.uniform(-1, 10)),
                           (rnd.uniform(1, 8), rnd.uniform(1, 7))))
    ways = [[point() for _ in range(rnd.choice((1, 2, 2, 2, 3, 5)))] for _ in range(6000)]
    ways += [[a, b] for a, b in zip(wider, wider[1:])] + [[a, a] for a in corners]
    want = [plain.is_free(w) for w in ways]
    assert [quick.is_free(w) for w in ways] == want and 0.1 < sum(want) / len(want) < 0.9
    for _ in range(100):
        p, others = point(), [point() for _ in range(30)]
        assert quick.free_from(p, others + [p]) == plain.free_from(p, others + [p])


def test_driver():
    """The same drives along the lawn's edge."""
    def driver():
        fp, ring = Footprint(LAWN, RECT), LAWN.buffer(-0.24).exterior.coords[:-1]
        return pursuit._Driver(pursuit._Ring(ring), fp.fitting, pursuit._Inside(LAWN.buffer(-0.21)))
    quick = driver()
    with python():
        plain = driver()
    assert quick.body is not None and quick.area is not None and plain.body is None
    rnd, got = random.Random(9), []
    for _ in range(3000):
        x, y = quick.ring.at(rnd.uniform(0, quick.ring.length))
        ask = Pose2D(x + rnd.gauss(0, 0.05), y + rnd.gauss(0, 0.05), rnd.uniform(-math.pi, math.pi)), rnd.gauss(0, 0.1)
        got.append(quick._step(*ask))
        with python():
            assert plain._step(*ask) == got[-1]
    assert 0.1 < sum(p is not None for p in got) / len(got) < 0.9


def test_blade():
    """The same points mowed, by each line and by any."""
    rnd = numpy.random.RandomState(2)
    rest = strokes.Rest.__new__(strokes.Rest)
    rest.half, rest.pts = 0.09, rnd.uniform(0, 5, (4000, 2))
    ends = rnd.uniform(0, 5, (300, 2))
    lines = numpy.hstack([ends, ends + rnd.uniform(-1, 1, (300, 2))])
    lines[::50, 2:] = lines[::50, :2]
    got = rest.covered(lines), rest.counts(lines, rest.pts)
    with python():
        want = rest.covered(lines), rest.counts(lines, rest.pts)
    assert all(numpy.array_equal(a, b) for a, b in zip(got, want)) and 0 < want[0].sum() < 4000


def test_poses():
    """The same poses on arcs and straights, one after the other, and which of them turn."""
    rnd = random.Random(4)

    def made(k):
        rnd.seed(k)
        x, y, yaw = rnd.uniform(-9, 9), rnd.uniform(-9, 9), rnd.uniform(-7, 7)
        ways = [maneuvers.sample_arc(x, y, yaw, rnd.uniform(0.0, 2), rnd.uniform(-4, 4), 0.1),
                maneuvers.sample_straight(x, y, x + rnd.uniform(-2, 2), y, yaw, 0.1), [], [Pose2D(x, y, 1.0)],
                [Pose2D(x + 1e-7, y, 2.0)], maneuvers.sample_straight(x, y, x, y, yaw, 0.1)]
        rnd.shuffle(ways)
        out = maneuvers.join(*ways)
        return out, drive.turning(out).tolist()
    got = [made(k) for k in range(3000)]
    with python():
        want = [made(k) for k in range(3000)]
    assert got == want and any(any(t) for _, t in want) and not all(all(t) for _, t in want)
    assert all(type(p) is Pose2D and all(type(v) is float for v in p) for out, _ in got for p in out)


def test_build(tmp_path, monkeypatch):
    """Built into a folder; where there's no compiler or it fails it says why, and nothing is left there."""
    monkeypatch.setenv('CXX', 'false')
    assert native.build(str(tmp_path)) != '' and not list(tmp_path.iterdir())
    monkeypatch.delenv('CXX')
    monkeypatch.setenv('PATH', str(tmp_path))
    assert native.build(str(tmp_path)) == 'no C++ compiler'


def test_rounded():
    """The same ways round (LoopFits._first_rounded): the first of the tries that fits, from and to poses at random and
    along the edges."""
    class Loops(loopfit.LoopFits):
        def __init__(self):
            self.footprint, self.area, self.step = Footprint(LAWN, RECT), transit.TransitPlanner(LAWN), 0.1
    quick = Loops()
    with python():
        plain = Loops()
    assert quick.footprint._body is not None and plain.footprint._body is None
    rnd, line, poses = random.Random(6), LAWN.buffer(-0.3).exterior, []
    for k in range(int(line.length / 0.1)):
        p, q = line.interpolate(0.1 * k), line.interpolate(0.1 * k + 0.05)
        poses.append(Pose2D(p.x, p.y, math.atan2(q.y - p.y, q.x - p.x)))
    found = 0
    for k in range(400):
        tries = []
        for _ in range(rnd.choice((1, 5, 30))):
            j = rnd.randrange(len(poses) - 31)
            tries.append((j, j + rnd.randrange(2, 30), rnd.choice((1.0, 0.75, 0.5, 0.35, 0.25)), rnd.uniform(0, 5)))
        if k % 2:  # (anywhere)
            poses[tries[0][0]] = Pose2D(rnd.uniform(1, 8), rnd.uniform(1, 7), rnd.uniform(-4, 4))
        want = plain._first_rounded(poses, iter(tries))
        assert quick._first_rounded(poses, iter(tries)) == want
        found += want is not None
        for t in tries:  # (nor does the C++ alone say no where one fits)
            one = [(*poses[t[0]], *poses[t[1]], *t[2:])]
            at, sure = quick.footprint._body.rounded(quick.area._area, one, 0.1)
            assert not sure or (at == 0) == (plain._rounded(poses, [t]) is not None)
    assert 50 < found < 390


def test_meets_near():
    """Ways that get into an area (along its edge too: GEOS says then), points within r of lines."""
    area, rnd, said = native.Area.of(LAWN), random.Random(3), []
    ring = LAWN.exterior
    for k in range(3000):
        a, b = ((rnd.uniform(-2, 14), rnd.uniform(-2, 11)) for _ in range(2))
        if k % 3 == 0:  # (from its edge out, or along it)
            p, q = ring.interpolate(k * 0.01), ring.interpolate(k * 0.01 + 0.3)
            a, b = (p.x, p.y), (q.x, q.y) if k % 2 else b
        way = [a, b, (b[0] + 0.5, b[1])][:2 + k % 2]
        got = area.meets(way)
        said.append(got)
        assert got == 2 or got == LAWN.intersects(LineString(way))
    assert said.count(0) > 200 and said.count(1) > 300 and 0 < said.count(2) < 1100
    lines = [list(ring.coords), [(1, 1), (1, 1), (2, 1.5)], [(20, 20), (20, 21)]]
    whole, near = MultiLineString([lines[0], [(1, 1), (2, 1.5)], lines[2]]), native.Area.along(lines)
    pts = [(rnd.uniform(-2, 22), rnd.uniform(-2, 22)) for _ in range(3000)] + [(20.3, 20.5), (1, 1), (20, 21.3)]
    got = near.near(pts, 0.3)
    assert got[-3] == 2 and got[-2] == 1 and got.count(2) < 4
    assert all(v == 2 or v == (whole.distance(Point(p)) <= 0.3) for p, v in zip(pts, got)) and got.count(1) > 50
    assert near.near([(math.nan, 0.0), (1e7, 0.0)], 0.3) == bytearray([2, 2]) and near.near([], 0.3) == bytearray()
    assert native.Area.along([]) is None and native.Area.along([[(1, 1)]]) is None


def test_chamfer():
    """trace._chamfer: the same cut or none, at corners by the edge and by an island, on loops the body partly fits."""
    cfg = PlannerConfig(mower_width=0.18, blade_ahead=0.17)
    space, rnd, cuts = LAWN.buffer(-0.02), random.Random(8), 0
    for corners in RECT, SHAPE:
        fp = Footprint(space, corners, 0.03)
        for k in range(150):
            ring = LAWN.buffer(-rnd.uniform(0.2, 0.5), 1, join_style=2).exterior
            loop = maneuvers.drive_polyline(list(ring.coords), 0.03) if k % 2 else \
                maneuvers.drive_polyline([(0, 1), (6 - k * 0.01, 1.2), (6.2, rnd.uniform(2, 4.5))], 0.03)
            at = numpy.concatenate([[0.0], numpy.cumsum([math.hypot(q.x - p.x, q.y - p.y)
                                                         for p, q in zip(loop, loop[1:])])]).tolist()
            bad = [i for i, f in enumerate(fp.fit(loop)) if not f] or [len(loop) // 2]
            first = rnd.choice(bad)
            args = (loop, at, first, min(len(loop) - 1, first + rnd.randint(0, 6)), 0, fp)
            got = trace._chamfer(*args, pursuit._Inside(LAWN))
            with python():
                assert got == trace._chamfer(*args[:-1], Footprint(space, corners, 0.03), pursuit._Inside(LAWN))
            cuts += got is not None
    assert 20 < cuts < 280


@pytest.mark.parametrize('seed', range(6))
def test_order(seed):
    """The same order and ways, with ties, no way (inf) and few tries too."""
    rnd = random.Random(seed)
    for n in (2, 3, 9, 14):
        ks = [rnd.randint(1, 4) for _ in range(n)]
        cost = (lambda: rnd.choice((1.0, 2.0, 3.0, math.inf))) if seed % 2 else lambda: rnd.uniform(0, 9)
        links = {(i, a, j, b): cost() for i in range(n) for a in range(ks[i]) for j in range(n) for b in range(ks[j])}
        start, end = ([[rnd.uniform(0, 3) if seed % 3 else 0.0 for _ in range(k)] for k in ks] for _ in range(2))
        for budget, last in ((1, None), (7, n - 1), (4000, None)):
            got = order.best_order(start, lambda *at: links[at], end, budget=budget, last=last)
            with python():
                assert got == order.best_order(start, lambda *at: links[at], end, budget=budget, last=last)


def test_odd():
    """Areas far apart, out of all bounds or with numbers that aren't any, poses and ways like that: the same answers
    as in Python, or left to it."""
    far = LAWN.union(Polygon([(5000, 5000), (5009, 5000), (5009, 5009), (5000, 5009)]))
    thin = Polygon([(0, 0), (9000, 0.001), (9000, 0.5), (0, 0.5)])
    nan, inf = math.nan, math.inf
    ends = [(5, 5), (5004, 5004), (2500, 2500), (1e5, 3), (-1e9, 1e9), (1e300, 0)]
    for area in (far, thin):
        quick, ways = transit.TransitPlanner(area), [[a, b] for a in ends for b in ends]
        with python():
            plain = transit.TransitPlanner(area)
        assert quick._area is not None and [quick.is_free(w) for w in ways] == [plain.is_free(w) for w in ways]
        body = native.Body.of(area, RECT, None)
        assert list(body.fit([(5, 5, 0.0), (nan, 5, 0), (5, inf, 0), (5, 5, nan), (1e300, 1, 1)]))[1:] == [2] * 4
        assert native.Area.of(area).way([(nan, 1), (2, 2)]) == 2
    assert native.Area.of(Polygon([(0, 0), (1e7, 0), (0, 1e7)])) is None
    with pytest.raises(ValueError):
        native.Body.of(LAWN, RECT, None).fit([(1, 2)])
