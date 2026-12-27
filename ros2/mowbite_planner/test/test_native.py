"""The C++ (native/planner.cpp) says what the Python does, to the bit; skipped where it isn't built."""

import contextlib
import math
import random

import numpy
import pytest
from shapely.geometry import Point, Polygon

from mowbite_planner import native, nooks, pursuit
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
    lib, native.LIB = native.LIB, None
    try:
        yield
    finally:
        native.LIB = lib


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
