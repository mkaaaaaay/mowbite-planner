"""drive strip (strip.py): a narrow area with no room to turn, tracks along it driven in forwards and backed out with
the blade off (mow_reverse: every second one mowed backing up), never backing up out of the area, the body checked."""

import dataclasses
import math
import os
import sys

import pytest
from shapely.geometry import Point, Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..'), HERE]

from mowbite_planner import PlannerConfig, PlanningError, plan_coverage, strip, striplines  # noqa: E402
from mowbite_planner.backing import WHY  # noqa: E402
from mowbite_planner.config import LANE, TRANSIT  # noqa: E402
from mowbite_planner.export import plan_pieces  # noqa: E402
from mowbite_planner.report import check_plan  # noqa: E402
from mowbite_planner.sweep import plan_footprint  # noqa: E402
from planrules import check_invariants  # noqa: E402

BODY = dict(robot_width=0.40, robot_front=0.43, robot_rear=0.14, mower_width=0.18, blade_ahead=0.185)
CFG = PlannerConfig(**BODY, drive='strip', body_fit=False, spin_margin=0.0)  # (asked loose: checked all the same)
# a path 8 m long, 0.8 m wide, off a lawn at its left end (the entrance: no room to turn at the other)
STRIP = [(0.0, 0.0), (8.0, 0.0), (8.0, 0.8), (0.0, 0.8)]
LAWN = [(-4.0, -2.0), (0.0, -2.0), (0.0, 3.0), (-4.0, 3.0)]
# a bent one: a quarter ring 0.9 m wide, off the lawn at its bottom end
BENT = [(4.0 + r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
        for r, angles in ((4.9, range(-90, 1, 5)), (4.0, range(0, -91, -5))) for a in angles]
BENT_LAWN = [(-1.0, -7.0), (5.0, -7.0), (5.0, -4.0), (-1.0, -4.0)]
_plans = {}


def plan_of(area=STRIP, lawn=LAWN, **more):
    key = (tuple(area), tuple(sorted(more.items())))
    if key not in _plans:
        _plans[key] = plan_coverage(area, [], dataclasses.replace(CFG, **more), drivable=[lawn],
                                    start=(lawn[0][0] + 1.0, lawn[0][1] + 1.0, 0.0))
    return _plans[key]


def steps_against(plan, seg):
    return [(b.x - a.x) * math.cos(a.yaw) + (b.y - a.y) * math.sin(a.yaw) < 0
            for a, b in zip(plan.poses[seg.start:seg.end], plan.poses[seg.start + 1:seg.end + 1])]


def blade_over_line(plan, i):
    """m the blade's circle at pose i reaches past the area's line (0 inside)."""
    p, cfg = plan.poses[i], plan.config
    c = Point(p.x + cfg.blade_ahead * math.cos(p.yaw) - cfg.blade_offset * math.sin(p.yaw),
              p.y + cfg.blade_ahead * math.sin(p.yaw) + cfg.blade_offset * math.cos(p.yaw))
    inside = plan.area.covers(c)
    d = plan.area.exterior.distance(c)
    return max(0.0, 0.5 * cfg.mower_width - d) if inside else 0.5 * cfg.mower_width + d


@pytest.mark.parametrize('area,lawn', [(STRIP, LAWN), (BENT, BENT_LAWN)], ids=['straight', 'bent'])
def test_in_forwards_out_backwards(area, lawn):
    """Each track mowed forwards (a lane), the same way backed out with the blade off (a transit backing up,
    maneuver strip_back, at least 3 poses), on to the next by an S forwards at the entrance; no lane backing up; every
    pose backing up inside the area; the body and the blade where check_plan wants them; the body check forced, said
    in the warnings; one path; most of it mowed."""
    plan = plan_of(area, lawn)
    lanes = [s for s in plan.segments if s.kind == LANE]
    backs = [s for s in plan.segments if s.reverse]
    assert plan.stats['drive'] == 'strip' and plan.stats['strip']['tracks'] >= 4 and not plan.stats['strip']['left_out']
    assert not [s for s in lanes if s.reverse]
    assert backs and all(s.kind == TRANSIT and s.maneuver == strip.MANEUVER and not s.blade for s in backs)
    assert all(s.end - s.start + 1 >= strip.LEAST_BACK for s in backs)
    assert len(backs) == plan.stats['strip']['tracks'] and plan.segments[-1] in backs
    for seg in plan.segments:
        assert all(back == seg.reverse for back in steps_against(plan, seg)), seg
    outline = Polygon(area).buffer(0.05)
    assert all(outline.covers(Point(plan.poses[i].x, plan.poses[i].y))
               for s in backs for i in range(s.start, s.end + 1))
    check_invariants(plan, plan.config)
    report = check_plan(plan)
    assert not report['body_out'] and not report['blade_over'], (report['body_out'], report['blade_over'])
    assert len(plan_pieces(plan)) == 1
    assert plan.config.body_fit and plan.config.spin_margin == 0.05 and plan.config.drive == 'strip'
    assert plan.warnings[0] == 'drive strip: body_fit on and spin_margin 0.05, ' + WHY
    assert plan.stats['strip']['left_m2'] < 0.25 * Polygon(area).area


def test_s_blade_no_further_over_than_the_tracks():
    """The blade's circle in an S onto the next track never reaches further past the line than along the tracks."""
    plan = plan_of()
    ss = [i for s in plan.segments if s.maneuver == 's_offset' for i in range(s.start, s.end + 1)]
    tracks = [i for s in plan.segments if s.kind == LANE and s.maneuver != 's_offset'
              for i in range(s.start, s.end + 1)]
    assert ss and tracks
    assert max(blade_over_line(plan, i) for i in ss) <= max(blade_over_line(plan, i) for i in tracks) + 1e-9


def test_mow_reverse():
    """mow_reverse: every second track mowed backing up (a lane backing up, a flat S backwards onto it at the far end),
    ending at the entrance; the last one mowed forwards backed out; nothing backing up out of the area."""
    plan = plan_of(mow_reverse=True)
    lanes = [s for s in plan.segments if s.kind == LANE and s.maneuver != 's_offset']
    assert [s.reverse for s in lanes] == [i % 2 == 1 for i in range(len(lanes))]
    assert any(s.reverse and s.maneuver == 's_offset' for s in plan.segments)
    for seg in plan.segments:
        assert all(back == seg.reverse for back in steps_against(plan, seg)), seg
    outline = Polygon(STRIP).buffer(0.05)
    assert all(outline.covers(Point(plan.poses[i].x, plan.poses[i].y)) for s in plan.segments if s.reverse
               for i in range(s.start, s.end + 1))
    report = check_plan(plan)
    assert not report['body_out'] and not report['blade_over']
    assert plan.config.mow_reverse
    assert plan.stats['path_length'] < 0.7 * plan_of().stats['path_length']


def test_refused():
    """No plan (never forwards instead): without the body, with blade_over_navigation, for leftovers, with an obstacle
    in the strip; mow_reverse no setting."""
    for cfg, why in ((PlannerConfig(mower_width=0.18, drive='strip'), 'no body set'),
                     (CFG.with_overrides({'blade_over_navigation': True}), 'blade_over_navigation off')):
        with pytest.raises(PlanningError, match='drive strip: .*' + why):
            plan_coverage(STRIP, [], cfg, drivable=[LAWN])
    with pytest.raises(PlanningError, match='drive strip: no leftovers'):
        plan_coverage(STRIP, [], CFG, drivable=[LAWN], mowed=Polygon(STRIP).buffer(-0.2))
    with pytest.raises(PlanningError, match='drive strip: the strip falls apart'):
        plan_coverage(STRIP, [[(4.0, 0.35), (4.1, 0.35), (4.1, 0.45), (4.0, 0.45)]], CFG, drivable=[LAWN])
    with pytest.raises(PlanningError, match='drive strip: 3.\\.. m to back up along, 30 m at most'):
        plan_coverage([(0.0, 0.0), (32.0, 0.0), (32.0, 0.8), (0.0, 0.8)], [], CFG, drivable=[LAWN])
    assert 'mow_reverse' not in PlannerConfig.names()
    with pytest.raises(PlanningError, match='a request\'s own only'):
        CFG.with_overrides({'mow_reverse': True})


# the Tron, a strip with hard edges off a yard
TRON = PlannerConfig(robot_width=0.47, robot_front=0.60, robot_rear=0.12, mower_width=0.22, blade_ahead=0.23,
                     turn_radius=0.44, edges='hard', drive='strip')
YARD = [(-4.0, -3.0), (0.0, -3.0), (0.0, 4.0), (-4.0, 4.0)]


def walled(wide, arrives=lambda p, came_from: True, **more):
    area = [(0.0, 0.0), (12.0, 0.0), (12.0, wide), (0.0, wide)]
    return plan_coverage(area, [], dataclasses.replace(TRON, **more), (-2.0, 0.5, 0.0), drivable=[YARD],
                         arrives=arrives)


@pytest.mark.parametrize('wide, left', [(0.9, 0.5), (1.2, 0.43), (1.6, 0.35)])
def test_hard_edges_wide_as_they_go(wide, left):
    """Hard edges: a place the body doesn't fit at narrows the tracks there only, not all along (0.76, 0.64 and 0.51 of
    the lawn left then, 0.45, 0.37 and 0.29 is as good as it gets); what's left is said."""
    plan = walled(wide)
    report = check_plan(plan)
    assert not report['body_out'] and not report['blade_over']
    assert plan.stats['strip']['left_m2'] < left * 12.0 * wide
    assert any('m2 left' in w for w in plan.warnings)
    middle = [p.y for s in plan.segments if s.kind == LANE for p in plan.poses[s.start:s.end + 1] if 5.5 < p.x < 6.5]
    assert max(middle) - min(middle) > 0.8 * (wide - 0.47 - 0.1)


def test_shares():
    """An S's nose, front m ahead along it, gets no further across than the S does."""
    for m, flat in ((26, 12), (40, 20)):
        shares = striplines._shares(m, flat, 0.6)
        assert shares[0] == 0.0 and shares[-1] == 1.0 and shares == sorted(shares)
        assert all(a + 0.6 * (b - a) / striplines.STEP < 1.03 for a, b in zip(shares, shares[1:]))


def test_why():
    """A word for an app beside the message: too long, an obstacle in it or all across it, too narrow, all along or at
    one place, by itself with an obstacle too; none for the rest."""
    def box(x0, y0, x1, y1):
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    def waist(y):
        return [(0.0, 0.0), (8.0, 0.0), (8.0, 1.0), (5.0, 1.0), (5.0, y), (4.0, y), (4.0, 1.0), (0.0, 1.0)]
    walls = CFG.with_overrides({'edges': 'hard'})
    for area, obstacles, cfg, why in (
            (box(0.0, 0.0, 32.0, 0.8), [], CFG, 'STRIP_TOO_LONG'),
            (STRIP, [box(4.0, 0.35, 4.1, 0.45)], CFG, 'STRIP_OBSTACLE'),
            (STRIP, [box(4.0, 0.0, 4.2, 0.8)], CFG, 'STRIP_OBSTACLE'),
            (waist(0.6), [box(2.0, 0.0, 2.2, 1.0)], walls, 'STRIP_OBSTACLE'),
            (waist(0.3), [], walls, 'STRIP_TOO_NARROW'),
            (waist(0.3), [box(7.0, 0.0, 7.2, 0.1)], walls, 'STRIP_TOO_NARROW'),
            (box(0.0, 0.0, 8.0, 0.4), [], walls, 'STRIP_TOO_NARROW')):
        with pytest.raises(PlanningError) as got:
            plan_coverage(area, obstacles, cfg, drivable=[LAWN])
        assert (got.value.why, got.value.word) == (why, ''), got.value
    with pytest.raises(PlanningError, match='no way out again') as got:
        walled(0.8, None)
    assert got.value.why == ''


def test_perimeter_offset():
    """perimeter_offset keeps the tracks that far off the strip's edges, not off where it opens onto the lawn; none
    set: as before; too much for it: no plan, said."""
    area = [(0.0, 0.0), (8.0, 0.0), (8.0, 1.6), (0.0, 1.6)]
    off, plain = plan_of(area, perimeter_offset=0.3), plan_of(area)
    ys = [[q.y for q in p.poses] for p in (off, plain)]
    assert min(ys[0]) >= 0.299 and max(ys[0]) <= 1.301 and min(ys[1]) < 0.1 and max(ys[1]) > 1.5
    assert max(q.x for q in off.poses) <= 7.701 and off.stats['strip']['entrance'][0] < 0.3
    with pytest.raises(PlanningError, match='too narrow for a first loop 0.45 m inside') as got:
        plan_of(perimeter_offset=0.45)
    assert got.value.why == ''


def test_a_way_out():
    """At its last pose, backed out to the entrance, the body turns on the spot (off its last track, where it doesn't
    there), or the robot gets away as it drives home (arrives.leaves); else no plan."""
    plan = plan_of()
    end, fp = plan.poses[-1], plan_footprint(plan, blade=False)
    assert fp.fits_turn(end.x, end.y, end.yaw, end.yaw + math.pi, True)
    with pytest.raises(PlanningError, match='drive strip: no way out again'):
        walled(0.8, None)
    asked = []

    def arrives(p, came_from):
        return True
    arrives.leaves = lambda to, p: asked.append((to, p)) or False
    with pytest.raises(PlanningError, match='no way out again.* at \\(0'):
        walled(0.8, arrives)
    assert asked and all(to.yaw is None and to.x < -0.5 and 0.0 < p.x < 0.5 for to, p in asked)
    arrives.leaves = lambda to, p: True
    assert walled(0.8, arrives).stats['strip']['tracks'] == 3


def test_turned_round_in_a_navigation_area():
    """The entrance's room to turn round may lie in a navigation area (reach_over: the robot drives there) as in a
    drivable one: the Tron's body (its outline) off a yard, turning round in the strip itself not; without the yard no
    plan. Its stats those of every plan (the nodes' summary, remote planning)."""
    tron = PlannerConfig(robot_width=0.47, robot_front=0.60, robot_rear=0.12, mower_width=0.281, blade_ahead=0.23,
                         robot_outline=[(0.605, 0.15), (0.54, 0.235), (-0.12, 0.235), (-0.12, -0.235),
                                        (0.54, -0.235), (0.605, -0.15)], drive='strip')
    area = [(1.0, -0.45), (4.0, -0.45), (4.0, 0.45), (1.0, 0.45)]
    yard = [(-1.5, -1.5), (1.2, -1.5), (1.2, 1.5), (-1.5, 1.5)]
    plan = plan_coverage(area, [], tron, (0.0, 0.0, 0.0), reach_over=[yard], arrives=lambda p, came_from: True)
    assert plan.stats['strip']['tracks'] >= 3 and plan.stats['strip']['entrance'][0] < 1.2
    for key in ('planning_time', 'turns_u_turn', 'turns_bulb', 'turns_detour', 'turns_pivot', 'turns_fallback',
                'path_length', 'lane_length', 'perimeter_length', 'turn_length', 'transit_length', 'lanes', 'chosen'):
        assert key in plan.stats, key
    with pytest.raises(PlanningError, match='drive strip: neither end of the strip has room to turn') as got:
        plan_coverage(area, [], tron, (0.0, 0.0, 0.0))
    assert got.value.why == 'STRIP_NO_TURN_ROOM'
