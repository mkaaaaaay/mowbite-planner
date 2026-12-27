"""Into the nooks a plan leaves (nooks.py): the search over places and headings, what the plan gains by it and that
nothing before it changes."""

import dataclasses
import math
import os
import sys

import numpy
import pytest
import shapely
from shapely.geometry import LineString, box

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..'), HERE]

from mowbite_planner import complete, nooks, planner  # noqa: E402
from mowbite_planner.config import PlannerConfig  # noqa: E402
from mowbite_planner.footprint import Footprint  # noqa: E402
from mowbite_planner.mathutil import Pose2D, angle_diff  # noqa: E402
from mowbite_planner.planner import plan_coverage  # noqa: E402
from mowbite_planner.report import check_plan, rules  # noqa: E402
from mowbite_planner.strokes import Kit, Rest  # noqa: E402
from mowbite_planner.transit import TransitPlanner  # noqa: E402

LAWN = [(0, 0), (7, 0), (7, 5), (0, 5)]
# a bed by the edge, the way behind it just wide enough for the body, on arcs
BED = [(2.6, 0.75), (4.4, 0.75), (4.4, 2.2), (2.6, 2.2)]
CFG = PlannerConfig(robot_width=0.40, robot_front=0.43, robot_rear=0.14, mower_width=0.18, overlap=0.2,
                    blade_ahead=0.17, perimeter_passes=2, angle=0.3, turn_on_spot=False,
                    turn_types=('u_turn', 'bulb', 'detour'), turn_radius=0.4)


def key(poses):
    return [(p.x, p.y, p.yaw) for p in poses]


@pytest.fixture(scope='module')
def plans():
    """The plan with the nooks and without, both without the way on from where they end (ends.away_ends)."""
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(planner, 'away_ends', lambda plan: plan)
        nooked = plan_coverage(LAWN, [BED], CFG)
        patch.setattr(planner, '_in_nooks', lambda area, plan: plan)
        return plan_coverage(LAWN, [BED], CFG), nooked


def test_nooks_mowed(plans):
    """Less is left than without, by a way that breaks none of the rules, with no jump and on arcs of turn_radius at
    least; all that was before it is as it was, and the plan's the same each time."""
    without, plan = plans
    n, k = len(without.poses), len(without.segments)
    # (the last pose may face the way on)
    assert key(plan.poses[:n - 1]) == key(without.poses[:-1]) and plan.segments[:k] == without.segments
    assert plan.stats['nooks']['passes'] > 0 and len(plan.segments) > k
    assert plan.section_starts == without.section_starts
    assert all(s.maneuver == 'mop_up' for s in plan.segments[k:])
    assert [s.start for s in plan.segments[k:]] == [s.end for s in plan.segments[k - 1:-1]]
    assert plan.segments[-1].end == len(plan.poses) - 1
    assert check_plan(plan)['left_m2'] < check_plan(without)['left_m2'] - 0.05
    assert not any(rules(plan).values())
    for a, b in zip(plan.poses[n - 1:], plan.poses[n:]):
        assert math.hypot(b.x - a.x, b.y - a.y) <= CFG.waypoint_spacing + 1e-6
    for s in plan.segments[k:]:
        if s.kind != 'transit':
            way = plan.poses[s.start:s.end + 1]
            # (a drive's first pose, the move's last, may face along the chord of its arc)
            assert all(angle_diff(a.yaw, b.yaw) <= math.hypot(b.x - a.x, b.y - a.y) / 0.38 + math.radians(5.0)
                       for a, b in zip(way, way[1:]))
    # (the way on to where the body turns comes after all of it)
    whole = plan_coverage(LAWN, [BED], CFG)
    m = len(whole.poses) if whole.segments[-1].maneuver != 'away' else whole.segments[-1].start + 1
    assert key(whole.poses[:m]) == key(plan.poses) and not any(rules(whole).values())


def test_points_looked_up_in_prepared_areas(monkeypatch):
    """shapely 2.0 (the mower's) takes many times as long for many points in one that isn't."""
    real, asked = shapely.contains_xy, []
    monkeypatch.setattr(shapely, 'contains_xy', lambda geom, x, y: asked.append(
        (numpy.size(x), bool(shapely.is_prepared(geom)))) or real(geom, x, y))
    assert plan_coverage(LAWN, [BED], CFG).stats['nooks']['passes'] > 0
    assert max(n for n, _ in asked) > 10000 and all(ready for n, ready in asked if n > 1)


def test_nooks_only_as_far_as_the_search_goes(plans, monkeypatch):
    """No states left to look at: the plan as without, never none; mop_up off: not asked for."""
    monkeypatch.setattr(planner, 'away_ends', lambda plan: plan)
    monkeypatch.setattr(nooks, 'STATES', 0)
    plan = plan_coverage(LAWN, [BED], CFG)
    assert key(plan.poses) == key(plans[0].poses) and plan.stats['nooks']['passes'] == 0
    assert 'nooks' not in plan_coverage(LAWN, [BED], dataclasses.replace(CFG, mop_up=False)).stats


def kit_of(space, cfg=CFG, field=None):
    fp = Footprint(space, cfg.body_outline, cfg.spin_margin)
    centre = space.buffer(-0.5 * cfg.robot_width)
    return Kit.of(cfg, fp, TransitPlanner(centre, 0.0), centre, centre, 100, field)


def test_raster_is_the_body():
    """Where the raster says the body fits it does (but for a corner between two of its cells now and then), and not
    much more than half a cell less of it; facing the first heading asked for."""
    space = box(0, 0, 3, 2).difference(box(1.2, 0.8, 1.6, 1.3))
    kit = kit_of(space)
    w = nooks._Raster(kit, kit.mow, numpy.array([0.0, 0.0]), numpy.array([3.0, 2.0]), 0.02, 0.3)
    rng = numpy.random.RandomState(1)
    ok = w.ok.reshape((nooks.HEADINGS,) + w.shape)
    h, i, j = (rng.randint(0, n, 20000) for n in ok.shape)
    poses = w.poses(list(zip(i.astype(float), j.astype(float), h.tolist())))
    assert poses[0].yaw == pytest.approx(math.remainder(0.3 + 2 * math.pi * h[0] / nooks.HEADINGS, 2 * math.pi))
    fits = numpy.array(kit.fp.fit(poses)) & kit.inside(poses)
    said = ok[h, i, j]
    assert said.sum() > 500 and (said & ~fits).sum() <= 2
    small = Footprint(space, [(x * 1.12, y * 1.16) for x, y in CFG.body_outline])  # (2.5 cm and more all round)
    assert not (numpy.array(small.fit(poses)) & kit.inside(poses) & ~said).sum() > 20


def test_worth_the_same_to_the_bit(monkeypatch):
    """What's left under the blade is whole points: the FFT's rounding, another one on arm64, picks no other goal."""
    w = nooks._Window.__new__(nooks._Window)
    k = numpy.arange(-4, 5)
    w.each, w.disc = 0.0004, numpy.argwhere(k[:, None] ** 2 + k[None, :] ** 2 <= 16) - 4
    rng = numpy.random.RandomState(2)
    left = rng.randint(0, 3, (90, 75)).astype(float)
    got = w._gains(left)
    assert got[40, 30] == w.each * left[36:45, 26:35][w.disc[:, 0] + 4, w.disc[:, 1] + 4].sum()
    back = numpy.fft.irfft2
    monkeypatch.setattr(numpy.fft, 'irfft2', lambda *a: back(*a) + rng.uniform(-1e-9, 1e-9, left.shape))
    assert (w._gains(left) == got).all()


def test_bad_state_not_gone_to_again():
    """A state the body doesn't fit at after all: said, and closed from then on; what it leads on to is cut off."""
    kit = kit_of(box(0, 0, 3, 2))
    w = nooks._Raster(kit, kit.mow, numpy.array([0.0, 0.0]), numpy.array([3.0, 2.0]), 0.02)
    search = nooks.Search(0.4)
    at = ((numpy.array([1.0, 1.0]) - w.at) / w.cell).tolist()
    tree = search.tree(w, numpy.array(at[:1]), numpy.array(at[1:]), numpy.array([0]))
    search.grow(tree, 0.5)
    x, y, h, par, by, cost = tree.states()
    i = int(numpy.argmax(cost))
    way = tree.way(i)
    assert w.bad(way) is None and way[-1] == (x[i], y[i], h[i]) and tree.off is None
    out = [way[0], (at[0] + 100.0, at[1], 0), way[-1]]  # (by the wall)
    assert w.bad(out) == 1 and not w.ok.reshape((nooks.HEADINGS,) + w.shape)[0, int(at[0] + 100.5), int(at[1] + 0.5)]
    tree.cut(i, 1)
    first = i
    while par[par[first]] >= 0:
        first = par[first]
    assert tree.off[i] and tree.off[first] and not tree.off[0]
    assert all(tree.off[par[k]] or k == first for k in numpy.nonzero(tree.off)[0])


def test_way_where_no_drive_fits():
    """Ways.way: from one end of a bent passage as wide as the body needs to the other, facing as asked, the body in it
    all along; none where it's narrower."""
    def passage(width):
        line = LineString([(0, 0), (2.5, 0), (3.6, 0.9), (6.0, 0.9)]).buffer(0.5 * width, cap_style=2)
        return shapely.union_all([line, box(-2.5, -1.2, 0.0, 1.2), box(6.0, -0.4, 8.5, 2.2)])
    a, b = Pose2D(-1.0, 0.2, 2.0), Pose2D(7.2, 0.9, -1.0)
    kit = kit_of(passage(0.75))
    way = nooks.Ways(kit).way(a, b)
    assert way is not None and way[0] == a and way[-1] == b and kit.fp.poses_fit(way) and kit.inside(way, True).all()
    assert all(angle_diff(p.yaw, q.yaw) <= math.hypot(q.x - p.x, q.y - p.y) / 0.38 + 1e-6 for p, q in zip(way, way[1:]))
    assert nooks.Ways(kit_of(passage(0.42))).way(a, b) is None


def test_no_turning_in_the_lanes_field():
    """headland_turns: a move into a nook turns nowhere in the lanes' field."""
    space = box(0, 0, 5, 4).difference(box(2.0, 0.6, 3.0, 1.6))
    left = box(1.8, 0.0, 3.2, 0.5)
    field = box(0.0, 1.9, 5.0, 4.0)
    for f in (None, field):
        kit = kit_of(space, field=f)
        rest = Rest.of(complete._reachable(CFG, left, kit.fp.space.buffer(-0.2)), 0.01, kit.half)
        moves, looked = nooks.nooks(kit, rest)
        assert moves and looked['states'] > 0 and looked['nooks_out'] == 0
        assert all(kit.fp.poses_fit(m.poses) and not kit.turns_in_field(m.poses) for m in moves)


def test_only_where_the_mower_gets_to():
    """Of two parts of a lawn no way leads between: moves only into the nooks of the one the path ends in."""
    space = box(0, 0, 5, 4).difference(box(2.0, 0.6, 3.0, 1.6)).union(
        box(6, 0, 11, 4).difference(box(8.0, 0.6, 9.0, 1.6)))
    kit = kit_of(space)
    left = box(1.8, 0.0, 3.2, 0.5).union(box(7.8, 0.0, 9.2, 0.5))
    for start, lo, hi in (((1.0, 3.0), 0.0, 5.0), ((10.0, 3.0), 6.0, 11.0)):
        rest = Rest.of(left, 0.01, kit.half)
        moves, _ = nooks.nooks(kit, rest, start)
        assert moves and all(lo < p.x < hi for m in moves for p in m.poses)
    assert {m.first.x > 5.5 for m in nooks.nooks(kit, Rest.of(left, 0.01, kit.half))[0]} == {True, False}


def test_at_the_end_of_each_part():
    """A lawn in two parts, an obstacle all across between them: the moves into each one's nooks at the end of the last
    section in it, the sections and their starts as without."""
    lawn = [(0, 0), (14, 0), (14, 5), (0, 5)]
    beds = [[(x + 2.6, 0.75), (x + 4.4, 0.75), (x + 4.4, 2.2), (x + 2.6, 2.2)] for x in (0.0, 7.0)]
    wall = [(6.8, -0.5), (7.2, -0.5), (7.2, 5.5), (6.8, 5.5)]
    without = plan_coverage(lawn, beds + [wall], dataclasses.replace(CFG, mop_up=False))
    plan = plan_coverage(lawn, beds + [wall], CFG)
    assert len(plan.section_starts) == len(without.section_starts) >= 2 and not any(rules(plan).values())
    assert [key(plan.poses[a:a + 1]) for a in plan.section_starts] == \
        [key(without.poses[a:a + 1]) for a in without.section_starts]
    assert plan.section_starts == [s.start for k, s in enumerate(plan.segments)
                                   if k == 0 or s.section != plan.segments[k - 1].section]
    assert plan.stats['nooks']['passes'] > 1
    ends = [plan.poses[b - 1] for b in plan.section_starts[1:] + [len(plan.poses)]]
    kinds = {(p.x > 7.0, s.maneuver) for p in ends for s in plan.segments if plan.poses[s.end] == p}
    assert {(False, 'mop_up'), (True, 'mop_up')} <= kinds


def test_after_a_section_it_gets_away_from():
    """The moves go on from the last section's end the mower gets away from forwards: not one with its nose in a
    corner, one that faces out of it."""
    kit = kit_of(box(0, 0, 5, 4))
    into, out, middle = Pose2D(4.5, 0.25, 0.0), Pose2D(4.5, 0.25, math.pi), Pose2D(2.5, 2.0, 1.0)
    assert [nooks.gets_away(kit, p) for p in (into, out, middle)] == [False, True, True]
    stage = complete.InNooks.__new__(complete.InNooks)
    stage.kit = kit
    assert stage.after([middle, out, into]) == [1] and stage.after([into]) == []
