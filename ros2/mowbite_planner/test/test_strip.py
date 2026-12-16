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

from mowbite_planner import PlannerConfig, PlanningError, plan_coverage, strip  # noqa: E402
from mowbite_planner.backing import WHY  # noqa: E402
from mowbite_planner.config import LANE, TRANSIT  # noqa: E402
from mowbite_planner.export import plan_pieces  # noqa: E402
from mowbite_planner.report import check_plan  # noqa: E402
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


def test_turned_round_in_a_navigation_area():
    """The entrance's room to turn round may lie in a navigation area (reach_over: the robot drives there) as in a
    drivable one: the Tron's body (its outline) off a yard, turning round in the strip itself not; without the yard no
    plan. Its stats those of every plan (the nodes' summary, remote planning)."""
    tron = PlannerConfig(robot_width=0.47, robot_front=0.60, robot_rear=0.12, mower_width=0.281, blade_ahead=0.23,
                         robot_outline=[(0.605, 0.15), (0.54, 0.235), (-0.12, 0.235), (-0.12, -0.235),
                                        (0.54, -0.235), (0.605, -0.15)], drive='strip')
    area = [(1.0, -0.45), (4.0, -0.45), (4.0, 0.45), (1.0, 0.45)]
    yard = [(-1.5, -1.5), (1.2, -1.5), (1.2, 1.5), (-1.5, 1.5)]
    plan = plan_coverage(area, [], tron, (0.0, 0.0, 0.0), reach_over=[yard])
    assert plan.stats['strip']['tracks'] >= 3 and plan.stats['strip']['entrance'][0] < 1.2
    for key in ('planning_time', 'turns_u_turn', 'turns_bulb', 'turns_detour', 'turns_pivot', 'turns_fallback',
                'path_length', 'lane_length', 'perimeter_length', 'turn_length', 'transit_length', 'lanes', 'chosen'):
        assert key in plan.stats, key
    with pytest.raises(PlanningError, match='drive strip: neither end of the strip has room to turn'):
        plan_coverage(area, [], tron, (0.0, 0.0, 0.0))
