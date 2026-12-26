"""Tests of plan_transit (the node's ~/plan_transit) without ROS."""

import dataclasses
import math
import os
import sys

import pytest
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..'), os.path.join(HERE, '..', '..', '..', 'ros2', 'mowbite_planner')]

from mowbite_planner import PlannerConfig, PlanningError, progress  # noqa: E402
from mowbite_planner.footprint import SPIN, Footprint  # noqa: E402
from mowbite_planner.mathutil import Pose2D, angle_diff, normalize_angle  # noqa: E402
from mowbite_planner.planner import plan_coverage  # noqa: E402
from mowbite_planner.space import _body_space  # noqa: E402
from mowbite_planner_os import easing, transit_route  # noqa: E402
from mowbite_planner_os.transit_route import plan_transit  # noqa: E402

# Airseekers Tron (mowerBody.ts, not measured yet): its nose swings ~56 cm out turning on the spot
TRON = dict(mower_width=0.22, turn_radius=0.27, robot_width=0.47, robot_front=0.54, robot_rear=0.178)
# two lawns joined by a navigation area, a tree in the first
LAWN = [(0.0, 0.0), (10.0, 0.0), (10.0, 6.0), (0.0, 6.0)]
NAV = [(10.0, 2.0), (14.0, 2.0), (14.0, 3.2), (10.0, 3.2)]
BACK = [(14.0, -2.0), (20.0, -2.0), (20.0, 8.0), (14.0, 8.0)]
AREAS = [LAWN, NAV, BACK]
TREE = [(5 + 0.6 * math.cos(a * math.pi / 8), 3 + 0.6 * math.sin(a * math.pi / 8)) for a in range(16)]


def transit(start, goal, cfg=None, areas=AREAS, obstacles=(TREE,), **kw):
    return plan_transit(start, goal, areas, list(obstacles), PlannerConfig(**dict(TRON, **(cfg or {}))), **kw)


def check(t, start, goal, cfg=None, areas=AREAS, obstacles=(TREE,)):
    """The way's rules: at least 3 poses, none twice, each facing the next, from start to goal, the body in where it's
    checked, the spins where the heading jumps."""
    poses = t.poses
    assert len(poses) >= 3
    assert (poses[0].x, poses[0].y) == pytest.approx(start[:2])
    assert (poses[-1].x, poses[-1].y) == pytest.approx(goal[:2])
    if len(goal) > 2:
        assert angle_diff(poses[-1].yaw, goal[2]) < 1e-9
    for a, b in zip(poses, poses[1:]):
        assert math.hypot(b.x - a.x, b.y - a.y) > 1e-6
        assert angle_diff(a.yaw, math.atan2(b.y - a.y, b.x - a.x)) < math.radians(6)
    assert t.length == pytest.approx(sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(poses, poses[1:])))
    spins = [i for i in range(1, len(poses)) if angle_diff(poses[i].yaw, poses[i - 1].yaw) > SPIN]
    assert t.spins == ([0] if angle_diff(poses[0].yaw, start[2]) > SPIN else []) + spins
    cfg = PlannerConfig(**dict(TRON, **(cfg or {})))
    space, _ = _body_space(list(areas), list(obstacles), [cfg.obstacle_margin] * len(obstacles), cfg)
    fp = Footprint(space, cfg.body_outline, cfg.spin_margin)
    # (the stretches outside, start_outside and goal_outside long, unchecked)
    first = next(i for i, p in enumerate(poses) if math.hypot(p.x - start[0], p.y - start[1]) >= t.start_outside - 1e-9)
    last = max(i for i, p in enumerate(poses) if math.hypot(p.x - goal[0], p.y - goal[1]) >= t.goal_outside - 1e-9)
    before = [poses[first - 1]] if first else []
    assert [i for i in fp.bad_poses(before + poses[first:last + 1]) if i >= len(before)] == []
    if not first and 0 in t.spins:
        assert fp.fits_turn(start[0], start[1], start[2], poses[0].yaw)
    lawn = unary_union([Polygon(a) for a in areas])
    assert all(lawn.covers(Point(p.x, p.y)) for p in poses[first:last + 1])


@pytest.mark.parametrize('start, goal', [
    ((1.0, 1.0, 0.0), (8.0, 5.0)),
    ((2.0, 3.0, 0.0), (8.0, 3.0, 0.0)),  # round the tree
    ((2.0, 3.0, math.pi), (17.0, 5.0, math.pi / 2)),  # facing away, through the navigation area
    ((1.0, 3.0, 0.0), (0.8, 3.0)),  # just behind
    ((17.0, 0.0, -math.pi / 2), (3.0, 5.0, math.pi)),
])
def test_transit(start, goal):
    t = transit(start, goal)
    check(t, start, goal)
    assert t.start_outside == 0 and t.goal_outside == 0
    # arcs, no turning on the spot where there's room
    assert t.spins == []
    assert t.length < 3 * math.hypot(goal[0] - start[0], goal[1] - start[1]) + 4.0
    assert t.warnings == []


@pytest.mark.parametrize('start, goal, cfg, kw', [
    # the goal by the edge without a heading: arriving facing a way the body fits there
    ((9.0, 1.13, -2.75), (18.27, 7.7), {}, {}),
    ((2.09, 4.53, -0.32), (19.76, 5.19), {}, {}),
    # into the navigation area round its corner: the nose would swing over the edge turning on the spot right there
    ((15.44, -1.44, -0.41), (7.53, 0.94), {}, {}),
    # straight before the goal by the tree
    ((1.08, 3.09, -2.04), (4.3, 2.35, -1.57), {}, {'goal_straight': 0.5}),
    # turning on the spot into the goal's heading by the edge doesn't fit: on arcs
    ((12.85, 2.87, -1.0), (14.21, 7.75, 2.5), {'turn_on_spot': True}, {}),
])
def test_tight_places(start, goal, cfg, kw):
    t = transit(start, goal, cfg, **kw)
    check(t, start, goal, cfg)


def test_same_request_same_poses():
    a = transit((2.0, 3.0, math.pi), (17.0, 5.0, math.pi / 2))
    b = transit((2.0, 3.0, math.pi), (17.0, 5.0, math.pi / 2))
    assert a.poses == b.poses


def test_turn_on_spot():
    start, goal = (2.0, 3.0, 0.0), (8.0, 3.0, math.pi)
    arcs = transit(start, goal)
    check(arcs, start, goal)
    assert arcs.spins == []
    spot = transit(start, goal, {'turn_on_spot': True})
    check(spot, start, goal, {'turn_on_spot': True})
    assert spot.spins and spot.length < arcs.length


def test_spin_where_no_arc_fits():
    # a dead end the body only just fits in: no arc turns it round, on the spot it does (a warning)
    areas = [[(0.0, 0.0), (6.0, 0.0), (6.0, 1.3), (0.0, 1.3)]]
    start, goal = (5.0, 0.65, 0.0), (1.0, 0.65)
    t = transit(start, goal, areas=areas, obstacles=())
    check(t, start, goal, areas=areas, obstacles=())
    assert t.spins and any('turns on the spot' in w for w in t.warnings)


def test_dock_straight_before():
    # the dock by the edge of the back lawn: arriving facing +x, 0.5 m straight before it, the nose over the edge
    start, goal = (17.0, 5.0, math.pi), (19.8, 4.0, 0.0)
    t = transit(start, goal, goal_straight=0.5)
    check(t, start, goal)
    assert 0 < t.goal_outside <= 0.5
    straight = [p for p in t.poses if math.hypot(p.x - goal[0], p.y - goal[1]) <= 0.5 + 1e-9]
    assert len(straight) >= 5
    assert all(angle_diff(p.yaw, 0.0) < 1e-9 and abs(p.y - 4.0) < 1e-9 for p in straight)
    assert any('goal lies outside' in w for w in t.warnings)


def test_from_the_dock():
    # backed off the dock facing into the lawn, the rear still over the edge
    start, goal = (19.95, 4.0, math.pi), (2.0, 2.0)
    t = transit(start, goal)
    check(t, start, goal)
    # straight ahead first, no turning till the body is in
    assert t.poses[0].yaw == pytest.approx(math.pi) and 0 not in t.spins


def test_start_a_little_outside():
    # the centre 0.3 m outside the lawn, facing in
    start, goal = (-0.3, 3.0, 0.0), (5.0, 1.0)
    t = transit(start, goal)
    check(t, start, goal)
    assert 0.3 <= t.start_outside <= 0.5 + 1e-9


@pytest.mark.parametrize('start, goal, why, word', [
    ((25.0, 4.0, 0.0), (2.0, 2.0), 'the start (25.00, 4.00) lies 5.05 m outside', 'START_OUTSIDE'),
    # facing out of the lawn
    ((19.9, 4.0, 0.0), (2.0, 2.0), 'the start (19.90, 4.00): the body is 0.2', 'START_OUTSIDE'),
    ((2.0, 2.0, 0.0), (5.0, 3.0), 'the goal (5.00, 3.00) lies', 'GOAL_OUTSIDE'),  # in the tree
    ((2.0, 2.0, 0.0), (19.0, 4.0, 0.0), 'goal_straight needs a goal yaw', 'BAD_REQUEST'),
    ((2.0, 2.0), (19.0, 4.0, 0.0), 'the start needs x, y and yaw', 'BAD_REQUEST'),
    ((2.0, 2.0, math.inf), (19.0, 4.0, 0.0), 'the start yaw must be a number', 'BAD_REQUEST'),
    ((2.0, 2.0, 0.0), (1e9, 4.0, 0.0), 'the start or goal has a point that is no number or more than', 'BAD_REQUEST'),
])
def test_refused(start, goal, why, word):
    # (word: what ~/plan_transit's code says of it)
    kw = {'goal_straight': 0.5} if 'goal_straight' in why else {}
    with pytest.raises(PlanningError, match=why.replace('(', r'\(').replace(')', r'\)')) as e:
        transit(start, goal[:2] if kw else goal, **kw)
    assert e.value.word == word and word in transit_route.CODES


# a bed recorded the way its points go (the bed on the left), on the first lawn
BED = [(3.0, 2.0), (7.0, 2.0), (7.0, 4.0), (3.0, 4.0)]


def by_the_bed(t, start, goal):
    """A way from or to a pose on BED's line: every body inside where it was while recording, as deep out of it as at
    the start or goal at most; from where it fits with the margins on, as any way's (the body in, keeping them)."""
    cfg = PlannerConfig(**TRON)
    room = transit_route.recording_room(AREAS, [BED], cfg)
    fp = Footprint(room, cfg.body_outline)
    deep = max(transit_route._depth(room, fp.body(*start)), transit_route._depth(room, fp.body(*goal)))
    loose = Footprint(room.buffer(deep + 1e-3), cfg.body_outline)
    assert t.poses[0].x == pytest.approx(start[0]) and (t.poses[-1].x, t.poses[-1].y) == pytest.approx(goal[:2])
    assert loose.all_fit(t.poses) and t.start_outside == t.goal_outside == 0.0
    space, _ = _body_space(AREAS, [BED], [cfg.obstacle_margin], cfg)
    margins = Footprint(space, cfg.body_outline, cfg.spin_margin)
    fits = [margins.fits_pose(p.x, p.y, p.yaw) for p in t.poses]
    first, last = fits.index(True), len(fits) - 1 - fits[::-1].index(True)
    assert 0 < first or last < len(fits) - 1
    assert margins.bad_poses(t.poses[first:last + 1]) == []
    assert [w for w in t.warnings if 'closer to an edge than its margin' in w]


@pytest.mark.parametrize('start', [(5.0, 2.0, 0.0), (5.0, 1.97, 0.0), (5.0, 2.0, math.pi), (7.0, 3.0, 0.5 * math.pi),
                                   (5.0, 4.0, math.pi)],
                         ids=['on_the_line', 'beside_it', 'the_other_way', 'round_the_corner', 'far_side'])
def test_start_on_a_recorded_line(start):
    # the mower right by an obstacle it recorded, closer than obstacle_margin (15.11.): a way out, turning or along the
    # line first where the body stays where it was while recording
    goal = (1.0, 1.0, math.pi)
    with pytest.raises(PlanningError, match=r'^the start \('):  # (with a far wider margin none)
        transit(start, goal, obstacles=[BED], max_outside=0.3, cfg={'obstacle_margin': 0.6})
    t = transit(start, goal, obstacles=[BED], max_outside=0.3)
    by_the_bed(t, start, goal)


def test_goal_on_a_recorded_line():
    # the way to such a pose the other way round: driven backwards out of it (the body turned round), the way turned
    # back; the Tron's nose reaching far ahead finds none by the bed within max_outside (it says so), one as long behind
    # as ahead does
    goal = (5.0, 2.0, 0.0)
    with pytest.raises(PlanningError, match=r'the goal \(5.00, 2.00\): the body is closer to an obstacle or an edge '
                       'than its margin and no way out fits') as e:
        transit((1.0, 1.0, 0.0), goal, obstacles=[BED], max_outside=0.3)
    assert e.value.word == 'GOAL_OUTSIDE'
    even = {'robot_front': 0.3, 'robot_rear': 0.3}
    t = transit((1.0, 1.0, 0.0), goal, even, obstacles=[BED], max_outside=0.3)
    assert (t.poses[-1].x, t.poses[-1].y) == pytest.approx(goal[:2]) and angle_diff(t.poses[-1].yaw, 0.0) < 1e-9
    assert [w for w in t.warnings if w.startswith('the goal lies closer to an edge than its margin')]
    cfg = PlannerConfig(**dict(TRON, **even))
    room = Footprint(transit_route.recording_room(AREAS, [BED], cfg).buffer(1e-3), cfg.body_outline)
    assert room.all_fit(t.poses) and t.goal_outside == 0.0


@pytest.mark.parametrize('end', ['start', 'goal'])
@pytest.mark.parametrize('kind', ['temporary', 'drawn', 'recorded'])
def test_by_an_edge_never_into_an_obstacle(monkeypatch, kind, end):
    """At a start or goal a little past an edge, how deep the body is past it isn't let into an obstacle too: the room
    of the way out there (leave_edge's) has nothing of a temporary obstacle or one drawn (hard) in it, of one recorded
    nothing past its real edge but RECORDED_SLACK."""
    lawn, box = [(0, 0), (12, 0), (12, 8), (0, 8)], [(6.3, 0.6), (7.9, 0.6), (7.9, 2.2), (6.3, 2.2)]
    cfg = PlannerConfig(robot_width=0.47, robot_front=0.6, robot_rear=0.12, turn_radius=0.44, turn_on_spot=False)
    given, real, slack = {'obstacles': [box]}, Polygon(box), 1e-6
    if kind == 'temporary':
        given = {'temporary': [box]}
    elif kind == 'drawn':
        given['bodies'] = ((box, 'hard'),)
    else:
        real, slack = Polygon(lawn).difference(_body_space([lawn], [box], [0.0], dataclasses.replace(
            cfg, edge_margin=0.0))[0]).intersection(Polygon(box)), transit_route.RECORDED_SLACK + 1e-3
    assert real.area > 0.1
    rooms, calls, leave = [], [], transit_route.leave_edge

    class Seen(Footprint):
        def __init__(self, space, *args, **kw):
            rooms.append(space)
            Footprint.__init__(self, space, *args, **kw)

    def spy(*args, **kw):
        rooms.clear()
        got = leave(*args, **kw)
        calls.append(list(rooms))
        return got
    monkeypatch.setattr(transit_route, 'Footprint', Seen)
    monkeypatch.setattr(transit_route, 'leave_edge', spy)
    at, other = (5.5, -0.04, 0.0), (3.0, 4.0, 0.0)
    try:
        plan_transit(*((at, other) if end == 'start' else (other, at)), [lawn], config=cfg, max_outside=0.3, **given)
    except PlanningError:
        pass
    assert calls and calls[-1]
    for room in calls[-1]:
        assert room.intersection(real.buffer(-slack)).area < 1e-9
        assert not room.covers(Point(5.5, -0.3)) and room.covers(Point(5.5, -0.27))  # (past the edge as before)


def test_in_an_obstacle_by_an_edge_no_way_out():
    """The body a little in a temporary obstacle or over the line of one drawn (hard): no way out of there, said."""
    lawn, box = [(0, 0), (12, 0), (12, 8), (0, 8)], [(6.08, 3.8), (6.4, 3.8), (6.4, 4.2), (6.08, 4.2)]
    cfg = PlannerConfig(robot_width=0.47, robot_front=0.6, robot_rear=0.12, turn_radius=0.44, turn_on_spot=False)
    for given in ({'temporary': [box]}, {'obstacles': [box], 'bodies': ((box, 'hard'),)}):
        with pytest.raises(PlanningError, match='the body is inside an obstacle or past an edge of the map') as e:
            plan_transit((5.5, 4.0, 0.0), (3.0, 4.0), [lawn], config=cfg, max_outside=0.3, **given)
        assert e.value.word == 'START_OUTSIDE'


def test_leave_edge_at_a_slant():
    # standing at a slant by the line: along it as far beside it as the mower is (not as far as the corner is ahead
    # of it), where a way straight out fits only by the next stretch
    square = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    room = Polygon([(-5.0, -5.0), (7.0, -5.0), (7.0, 7.0), (-5.0, 7.0)])
    fits = Footprint(room, ((0.1, 0.1), (-0.1, 0.1), (-0.1, -0.1), (0.1, -0.1)))
    got, why = transit_route.leave_edge(Pose2D(1.0, 0.1, math.radians(45)), room, fits, lambda p, yaw: p[1] > 1.0,
                                        [square], 0.3, 0.1)
    assert why == '' and got[-1].y > 1.0
    line = LineString(square + square[:1])
    assert max(line.distance(Point(p.x, p.y)) for p in got) == pytest.approx(0.1)


def test_backwards():
    # a way out turned round to be a way in: each pose facing the next, on the spot its own turned round, the last
    # one as given (where the way out began facing another way)
    out = [Pose2D(0.0, 0.0, 0.5 * math.pi), Pose2D(0.1, 0.0, 0.0), Pose2D(0.2, 0.0, 0.5 * math.pi),
           Pose2D(0.2, 0.1, 0.5 * math.pi), Pose2D(0.2, 0.1, math.pi)]
    back = transit_route._backwards(out, 1.0)
    assert [(p.x, p.y) for p in back] == [(p.x, p.y) for p in reversed(out)]
    assert [round(p.yaw, 9) for p in back] == [round(y, 9) for y in (0.0, -0.5 * math.pi, math.pi, math.pi, 1.0)]
    assert transit_route._backwards([], 1.0) == []


def circle(x, y, r, n=12):
    return [(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def test_temporary_obstacles():
    # one the robot saw (not in the map): a hard line whatever edges says, no margin of its own (the robot's clearance
    # in it); the same as an obstacle of the map is read as the line its centre drove (half the body further in)
    seen = circle(5.0, 1.5, 0.6)
    start, goal = (1.0, 1.5, 0.0), (9.0, 1.5, 0.0)
    t = transit(start, goal, obstacles=[], temporary=[seen])
    check(t, start, goal, obstacles=[])
    out = Footprint(Polygon([(-5, -5), (25, -5), (25, 15), (-5, 15)]).difference(Polygon(seen)),
                    PlannerConfig(**TRON).body_outline)
    assert out.all_fit(t.poses)
    near = transit(start, goal, obstacles=[seen])
    assert not out.all_fit(near.poses)
    # kept as the room of the map less them: the map's room made once
    plain = transit_route._ROOM.last[1]
    transit(start, goal, obstacles=[], temporary=[circle(5.0, 4.0, 0.5)])
    assert transit_route._ROOM.last[1].area < transit_route.centre_space(AREAS, [], PlannerConfig(**TRON))[0].area
    assert plain is not None
    for bad, why in (([circle(5.0, 1.5, 0.3)] * 17, '17 temporary obstacles, 16 at most'),
                     ([[(1.0, 1.0), (2.0, 1.0)]], 'a temporary obstacle needs 3 to 64 points, got 2'),
                     ([circle(5.0, 1.5, 3.5)], 'a temporary obstacle reaches more than 3.0 m from its centre')):
        with pytest.raises(PlanningError, match=why) as e:
            transit(start, goal, obstacles=[], temporary=bad)
        assert e.value.word == 'BAD_REQUEST'


def test_start_by_a_temporary_obstacle():
    # stopped facing one, closer to it than the margins of the map's: turned away on the spot (the body checked against
    # it, the line itself), then on
    seen = circle(5.0, 3.0, 0.5)
    start = (3.6, 3.0, 0.0)  # (the nose 0.4 m before it)
    t = transit(start, (1.0, 1.0, math.pi), obstacles=[], temporary=[seen])
    out = Footprint(Polygon([(-5, -5), (25, -5), (25, 15), (-5, 15)]).difference(Polygon(seen)),
                    PlannerConfig(**TRON).body_outline)
    assert out.all_fit(t.poses) and t.start_outside == 0.0


def test_through_slivers_between_drawn_areas():
    """Drawn areas meant to meet (hard edges, the zone's edge straight lines along the lawn's): through a sliver
    between them no wider than JOIN_GAP as if there were none, not through a wider one (Tron 28.11.)."""
    lawn = [(0, 0), (6, 0), (6, 4), (0, 4)]
    cfg = PlannerConfig(robot_width=0.47, robot_front=0.6, robot_rear=0.12, turn_radius=0.44)
    for out, through in ((0.02, True), (0.07, False)):
        zone = [(5.99, 1.0), (6 + out, 1.25), (6 + out, 1.75), (5.99, 2.0), (8, 2.0), (8, 1.0)]
        try:
            plan_transit((3, 2, 0.0), (7.3, 1.5, 0.0), [lawn, zone], [], cfg, 0.0, 0.3,
                         bodies=((lawn, 'hard'), (zone, 'hard')))
            got = True
        except PlanningError as e:
            assert str(e).startswith('no way from')
            got = False
        assert got == through, out


@pytest.mark.parametrize('lawn', [[(0, 0), (10, 0), (10, 7), (7, 7)],
                                  [(0, 0), (9, 0), (9, 4), (4.5, 4), (4.5, 8), (0, 8)]], ids=['sharp', 'inner corner'])
def test_from_and_to_the_recorded_loop_of_a_drawn_area(lawn):
    """The line of a drawn area is the mower's centre line (mkay 01.12.): home from along its recorded loop wherever
    there's a way on one recorded with this mower (close to a corner there may be none), and to the plan's first pose.
    A turn on the spot on those ways takes the body at most 0.05 m further out of the area than it's at its start
    (MowBite OS' follower refuses others, but at corners of the path)."""
    cfg = PlannerConfig(robot_width=0.47, robot_front=0.6, robot_rear=0.12, turn_radius=0.44, turn_on_spot=False,
                        turn_types=['u_turn', 'bulb', 'detour'], mower_width=0.281, recorded_loop=True)
    area, drawn, corners = Polygon(lawn), ((lawn, 'loop'),), cfg.body_outline

    def out(p, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return max(area.distance(Point(p.x + c * x - s * y, p.y + s * x + c * y)) for x, y in corners)

    def way(start, goal, bodies):
        try:
            return plan_transit(start, goal, [lawn], [], cfg, 0.0, 0.3, bodies=bodies).poses
        except PlanningError:
            return None

    plan = plan_coverage(lawn, [], cfg, bodies=drawn)
    on = [q for s in plan.segments if s.source in plan.recorded_loops for q in plan.poses[s.start:s.end + 1]]
    assert max(out(q, q.yaw) for q in on) > 0.2  # (the body past the line there)
    mid, first, ways = area.representative_point(), plan.poses[0], []
    for q in on[::len(on) // 8]:
        got = way((q.x, q.y, q.yaw), (mid.x, mid.y), drawn)
        assert got is not None or way((q.x, q.y, q.yaw), (mid.x, mid.y), ()) is None, q
        ways += [got] if got else []
    got = way((mid.x, mid.y, 0.0), (first.x, first.y, first.yaw), drawn)
    assert got and len(ways) >= 6
    for poses in ways + [got]:
        at = out(poses[0], poses[0].yaw)
        for p, q in zip(poses, poses[1:]):
            if math.hypot(q.x - p.x, q.y - p.y) > 1e-6:
                at = out(q, q.yaw)
                continue
            turned = normalize_angle(q.yaw - p.yaw)
            assert max(out(p, p.yaw + f * turned / 8) for f in range(9)) - at <= 0.05, (p, q)


def test_turned_away_from_a_temporary_obstacle():
    # stopped right ahead of one, the body can't turn round clear of it: turned away on the spot with the body out of
    # the smaller one to pass, then on from where it's clear of it; without that, or too close for that: no way
    seen, small = circle(5.0, 3.0, 0.45), circle(5.0, 3.0, 0.2)
    start, goal = (4.1, 3.0, 0.0), (1.0, 1.0, math.pi)
    with pytest.raises(PlanningError):
        transit(start, goal, obstacles=[], temporary=[seen])
    t = transit(start, goal, obstacles=[], temporary=[seen], passing=[small])
    assert t.warnings[0].startswith('the start lies closer to a temporary obstacle than its clearance')
    room = Polygon([(-5, -5), (25, -5), (25, 15), (-5, 15)])
    near = Footprint(room.difference(Polygon(small)), PlannerConfig(**TRON).body_outline, PlannerConfig(**TRON).spin_margin)
    out = Footprint(room.difference(Polygon(seen)), PlannerConfig(**TRON).body_outline)
    k = next(i for i, p in enumerate(t.poses) if out.fits_pose(p.x, p.y, p.yaw))
    assert near.fits_turn(start[0], start[1], start[2], t.poses[1].yaw) and near.all_fit(t.poses[:k + 1])
    assert out.all_fit(t.poses[k:])
    with pytest.raises(PlanningError):
        transit((4.25, 3.0, 0.0), goal, obstacles=[], temporary=[seen], passing=[small])
    with pytest.raises(PlanningError, match='2 temporary obstacles to pass, 1 temporary obstacles') as e:
        transit(start, goal, obstacles=[], temporary=[seen], passing=[small, small])
    assert e.value.word == 'BAD_REQUEST'
    # (one to pass not in its temporary obstacle, or not a number: the body could go through what the robot saw)
    away, nan = [(x + 5.0, y) for x, y in small], [(math.nan, y) for _, y in small]
    for wrong in (away, nan):
        with pytest.raises(PlanningError) as e:
            transit(start, goal, obstacles=[], temporary=[seen], passing=[wrong])
        assert e.value.word == 'BAD_REQUEST'
    assert 'temporary obstacle to pass 0 is not in temporary obstacle 0' in str(
        pytest.raises(PlanningError, transit, start, goal, obstacles=[], temporary=[seen], passing=[away]).value)


def test_cut_plan():
    # a plan's lanes cut where the body would get into one seen on them: pieces of at least 3 poses, none across a
    # section, a way checked to the piece after it; none getting there: the rest left out from there
    lane = [Pose2D(1.0 + 0.1 * i, 1.5, 0.0) for i in range(81)]  # (x 1 .. 9)
    back = [Pose2D(9.0 - 0.1 * i, 4.5, math.pi) for i in range(81)]
    poses, starts = lane + back, [0, len(lane)]
    seen = circle(5.0, 1.5, 0.4)
    asked = []

    def way(a, b, passing=()):
        asked.append((a, b))
        return transit(a, b, obstacles=[], temporary=[seen], passing=passing)
    cut = transit_route.cut_plan((1.0, 1.5, 0.0), poses, starts, 0, [seen], PlannerConfig(**TRON), way)
    assert len(cut.pieces) == 3 and cut.left_out_from == len(poses)
    (a0, a1), (b0, b1), (c0, c1) = cut.pieces
    assert a0 == 0 and 15 <= a1 <= 31 and 44 <= b0 <= 75 and b1 == len(lane) - 1
    assert (c0, c1) == (len(lane), len(poses) - 1)
    out = Footprint(Polygon([(-5, -5), (25, -5), (25, 15), (-5, 15)]).difference(Polygon(seen)),
                    PlannerConfig(**TRON).body_outline, PlannerConfig(**TRON).spin_margin)
    for f, t in cut.pieces:
        assert out.bad_poses(poses[f:t + 1]) == []
    # (from start, then past it: the first pose along the piece a way gets to)
    assert asked[0][0] == (1.0, 1.5, 0.0) and asked[-1][1] == (poses[b0].x, poses[b0].y, poses[b0].yaw)
    # from a pose on: the ones before left out of it
    later = transit_route.cut_plan((9.0, 4.5, math.pi), poses, starts, len(lane) + 5, [seen], PlannerConfig(**TRON),
                                   way)
    assert later.pieces == [(len(lane) + 5, len(poses) - 1)]
    # no way past it: the rest left out

    def nowhere(a, b):
        raise PlanningError('no way', word='NO_WAY')
    gone = transit_route.cut_plan((1.0, 1.5, 0.0), poses, starts, 0, [seen], PlannerConfig(**TRON),
                                  lambda a, b: None if b[0] < 2.0 else nowhere(a, b))
    first = min(i for i in range(a1 + 1, len(lane)) if out.bad_poses(poses[i:len(lane)]) == [])
    assert len(gone.pieces) == 1 and gone.pieces[0][0] == a0 and gone.pieces[0][1] >= a1  # (up to the last free one)
    assert gone.left_out_from == first
    assert [w for w in gone.warnings if w.startswith(f'from pose {first} on no way gets to the plan')]
    # passing: a lane the body keeps out of the smaller ones of goes on past (not of the temporary obstacles themselves)
    by = [Pose2D(1.0 + 0.1 * i, 2.05, 0.0) for i in range(81)]
    past = transit_route.cut_plan((1.0, 2.05, 0.0), by, [0], 0, [seen], PlannerConfig(**TRON), way,
                                  [circle(5.0, 1.5, 0.25)])
    assert past.pieces == [(0, 80)]
    assert len(transit_route.cut_plan((1.0, 2.05, 0.0), by, [0], 0, [seen], PlannerConfig(**TRON), way).pieces) == 2
    # stopped on a lane ahead of one: the first piece ends where the body is clear of it, not driven on into the one
    # to pass; where no way goes on from its end, it's not driven, the way from the start (turned away with the body
    # out of the ones to pass where it can't turn round; none: nothing driven)
    small = circle(5.0, 1.5, 0.2)
    for i, want, left in ((27, [(27, 29), (52, 80), (81, 161)], len(poses)), (28, [(48, 80), (81, 161)], len(poses)),
                          (30, [(48, 80), (81, 161)], len(poses)), (33, [], 44)):
        p = poses[i]
        stopped = transit_route.cut_plan((p.x, p.y, p.yaw), poses, starts, i, [seen], PlannerConfig(**TRON), way,
                                         [small])
        assert (stopped.pieces, stopped.left_out_from) == (want, left)
        for f, t in stopped.pieces:
            assert out.bad_poses([poses[f], poses[t]]) == []
    with pytest.raises(PlanningError, match='2 temporary obstacles to pass, 1 temporary obstacles') as e:
        transit_route.cut_plan((1.0, 2.05, 0.0), by, [0], 0, [seen], PlannerConfig(**TRON), way, [seen, seen])
    assert e.value.word == 'BAD_REQUEST'
    with pytest.raises(PlanningError, match='temporary obstacle to pass 0 is not in temporary obstacle 0') as e:
        transit_route.cut_plan((1.0, 2.05, 0.0), by, [0], 0, [seen], PlannerConfig(**TRON), way,
                               [[(x + 5.0, y) for x, y in small]])
    assert e.value.word == 'BAD_REQUEST'
    with pytest.raises(PlanningError, match='from_pose 999 is not a pose of the plan') as e:
        transit_route.cut_plan((1.0, 1.5, 0.0), poses, starts, 999, [seen], PlannerConfig(**TRON), way)
    assert e.value.word == 'BAD_REQUEST'


def test_start_too_deep():
    # the body further into the bed than where it was while recording (START_INTO): no way, the start out of the map
    with pytest.raises(PlanningError, match=r'the start \(5.00, 2.25\): the body is 0.2\d m inside an obstacle, '
                       'straight on it doesn.t get out, no way out is planned from there') as e:
        transit((5.0, 2.25, 0.0), (1.0, 1.0), obstacles=[BED], max_outside=0.5)
    assert e.value.word == 'START_OUTSIDE'
    # (a goal as ever: START_DEPTH, nothing of the way out of an obstacle)
    with pytest.raises(PlanningError, match=r'the goal \(5.00, 2.15\): the body is') as e:
        transit((1.0, 1.0, 0.0), (5.0, 2.15, 0.0), obstacles=[BED], max_outside=0.3)
    assert e.value.word == 'GOAL_OUTSIDE'


def test_start_in_an_obstacle_gets_out():
    """The body further into an obstacle than where it was while recording (slid into it), START_INTO at most: the way
    out of there every pose of it and all it turns over on the spot no deeper in than at the start (turning only
    START_INTO deep at most), straight on where that gets out; where nothing does no way (mkay 05.12.)."""
    cfg = PlannerConfig(**TRON)
    room = transit_route.recording_room(AREAS, [BED], cfg)
    fits = Footprint(room, cfg.body_outline)
    # (turned away first; straight on from deeper in: no stretch unchecked before)
    for start in ((5.0, 2.08, math.radians(195.0)), (5.0, 2.08, math.radians(345.0)), (5.0, 2.0, math.radians(15.0)),
                  (5.0, 2.16, -math.pi / 2)):
        deep = transit_route._depth(room, fits.body(*start))
        assert deep > 0.03
        t = transit(start, (1.0, 1.0), obstacles=[BED], max_outside=0.3)
        poses = [Pose2D(*start)] + t.poses
        for a, b in zip(poses, poses[1:]):
            assert transit_route._depth(room, fits.body(b.x, b.y, b.yaw)) <= deep + 1e-3, (start, b)
            if math.hypot(b.x - a.x, b.y - a.y) < 1e-6:
                turn = normalize_angle(b.yaw - a.yaw)
                assert max(transit_route._depth(room, fits.body(b.x, b.y, a.yaw + turn * k / 60))
                           for k in range(61)) <= deep + transit_route.SWEEP_OUT, (start, b)
        if start[2] == -math.pi / 2:  # (facing out of it: straight on)
            assert t.spins == []
    # (along the bed's line: whatever way it turns its rear or front swings further in)
    with pytest.raises(PlanningError, match=r'the start \(5.00, 2.12\): the body is closer') as e:
        transit((5.0, 2.12, 0.0), (1.0, 1.0), obstacles=[BED], max_outside=0.3)
    assert e.value.word == 'START_OUTSIDE'


def test_each_obstacles_own_margin():
    # margins: an obstacle's own instead of obstacle_margin (None: that one), the room the centre has goes by them
    cfg = PlannerConfig(**TRON)
    plain = transit_route.centre_space(AREAS, [TREE, BED], cfg)[0]
    assert transit_route.centre_space(AREAS, [TREE, BED], cfg, margins=[None, None])[0].equals(plain)
    wide = transit_route.centre_space(AREAS, [TREE, BED], cfg, margins=[None, 0.4])[0]
    assert wide.area < plain.area and wide.covers(plain.difference(Polygon(BED).buffer(1.2)))
    with pytest.raises(PlanningError, match='a margin must be a number') as e:
        transit((1.0, 1.0, 0.0), (8.0, 5.0), obstacles=[TREE], margins=[-1.0])
    assert e.value.word == 'BAD_REQUEST'


def test_bad_requests():
    for kw, why in (({'cfg': {'waypoint_spacing': 0.0}}, 'waypoint_spacing'), ({'cfg': {'overlap': 2.0}}, 'overlap'),
                    ({'areas': []}, 'no drivable areas'), ({'max_outside': -0.1}, 'must be >= 0'),
                    ({'areas': [[(0.0, 0.0), (math.nan, 0.0), (1.0, 1.0)]]}, 'a drivable area has a point'),
                    ({'obstacles': [[(0.0, 0.0), (1e9, 0.0), (1.0, 1.0)]]}, 'an obstacle has a point')):
        with pytest.raises(PlanningError, match=why) as e:
            transit((2.0, 3.0, 0.0), (8.0, 3.0, 0.0), **kw)
        assert e.value.word == 'BAD_REQUEST', why


def test_no_way():
    # the lawns without the navigation area between them (no word of its own: ~/plan_transit's NO_WAY)
    with pytest.raises(PlanningError, match='no way from') as e:
        transit((2.0, 3.0, 0.0), (17.0, 5.0), areas=[LAWN, BACK])
    assert e.value.word == ''
    tiny = [(0.0, 0.0), (0.3, 0.0), (0.3, 0.3), (0.0, 0.3)]
    with pytest.raises(PlanningError, match='the body fits nowhere in the drivable areas') as e:
        transit((0.1, 0.1, 0.0), (0.2, 0.2), {'edges': 'hard'}, areas=[tiny], obstacles=())
    assert e.value.word == ''


# two lawns joined by a passage (its middle line: out of the one, round, into the other)
FRONT = [(0.0, 2.0), (5.0, 2.0), (5.0, 7.0), (0.0, 7.0)]
REAR = [(0.0, -7.0), (5.0, -7.0), (5.0, -2.0), (0.0, -2.0)]
ROUND = [(4.5, 4.0), (7.0, 4.0)] + [(7.0 + 4.0 * math.sin(math.pi * i / 32), 4.0 * math.cos(math.pi * i / 32))
                                    for i in range(1, 32)] + [(7.0, -4.0), (4.5, -4.0)]
SQUARE = [(4.5, 4.0), (11.0, 4.0), (11.0, -4.0), (4.5, -4.0)]


def passage(width, line, join=1):
    return list(LineString(line).buffer(0.5 * width, cap_style=2, join_style=join).exterior.coords)[:-1]


@pytest.fixture
def ways(monkeypatch):
    """How many ways plan_transit asked for so far (Drive.way)."""
    count = [0]

    class Counted(transit_route.Drive):
        def way(self, *args):
            count[0] += 1
            return super().way(*args)

    monkeypatch.setattr(transit_route, 'Drive', Counted)
    return lambda: count[0]


def test_through_a_winding_passage(ways):
    # the shortest way through bends round every corner of the passage's inner edge, the body touching the edge
    # there: the way that keeps off it, the first one tried
    for width, line, join in ((0.45, ROUND, 1), (0.3, ROUND, 1), (0.5, SQUARE, 2)):
        areas = [FRONT, passage(width, line, join), REAR]
        for start, goal in (((2.0, 4.0, 0.0), (2.0, -4.0)), ((2.0, -4.0, 0.0), (2.0, 4.5, math.pi))):
            before = ways()
            t = transit(start, goal, areas=areas, obstacles=())
            check(t, start, goal, areas=areas, obstacles=())
            assert t.spins == [] and t.warnings == [] and ways() == before + 1
            assert t.length < LineString(line).length + 6.0


def test_lined_up_before_a_gap(ways):
    # a gap between two beds the body just fits through: come at from the side the nose swings out over the far bed
    # turning into it. Lined up with the gap before it, by the start or the goal too
    lawn = [(0.0, 0.0), (12.0, 0.0), (12.0, 6.0), (0.0, 6.0)]
    beds = [[(5.0, 3.15), (8.0, 3.15), (8.0, 6.5), (5.0, 6.5)], [(5.0, -0.5), (8.0, -0.5), (8.0, 2.85), (5.0, 2.85)]]
    for start, goal, few in (((1.0, 0.8, 0.0), (11.0, 3.0), True), ((11.0, 5.2, math.pi), (1.0, 3.0), True),
                             ((1.0, 3.0, 0.0), (11.0, 3.0), True), ((3.0, 1.9, 0.0), (11.0, 3.0), False),
                             ((1.0, 0.8, 0.0), (8.6, 3.0, 0.0), False)):
        before = ways()
        t = transit(start, goal, areas=[lawn], obstacles=beds)
        check(t, start, goal, areas=[lawn], obstacles=beds)
        assert t.spins == []
        through = [p for p in t.poses if 5.0 <= p.x <= 8.0]
        assert through and all(abs(p.y - 3.0) < 0.05 for p in through)
        # (far from both ends: lined up at once, the ends' ways not tried)
        assert not few or ways() <= before + 4
    # a gap the body doesn't fit through: no way
    beds = [[(5.0, 3.05), (8.0, 3.05), (8.0, 6.5), (5.0, 6.5)], [(5.0, -0.5), (8.0, -0.5), (8.0, 2.95), (5.0, 2.95)]]
    with pytest.raises(PlanningError, match='^no way from'):
        transit((1.0, 0.8, 0.0), (11.0, 3.0), areas=[lawn], obstacles=beds)


def test_refused_after_a_few_ways(ways):
    # a passage with square corners the body just fits along: it doesn't get round them, and can't line up before them
    # (the passage's wall). Nothing at the ends changes that: refused without their ways, after the same few ways on
    # any computer
    areas = [FRONT, passage(0.25, SQUARE, 2), REAR]
    with pytest.raises(PlanningError, match=r'^the body sticks out on the way at \d+ poses: \(10\.'):
        transit((2.0, 4.0, 0.0), (2.0, -4.0), areas=areas, obstacles=())
    assert ways() == 2
    # a goal by the edge the body doesn't get to facing along it: the ends' ways tried, a number of them too
    lawn = [(0.0, 0.0), (10.0, 0.0), (10.0, 6.0), (0.0, 6.0)]
    with pytest.raises(PlanningError, match=r'^the body sticks out on the way at \d+ poses: \(9\.'):
        transit((3.0, 3.0, 0.0), (9.95, 3.0, math.pi / 2), areas=[lawn], obstacles=(), max_outside=0.0)
    assert 10 < ways() - 2 < 100


def test_the_same_answers_from_a_kept_room():
    # the space and the planners kept from one request to the next (the same areas, obstacles and settings): the same
    # answers as made anew for each
    areas = [FRONT, passage(0.45, ROUND), REAR]
    asks = [((2.0, 4.0, 0.0), (2.0, -4.0)), ((2.0, -4.0, 0.0), (2.0, 4.5, math.pi)), ((1.0, 6.0, 1.0), (4.0, 2.2, 0.0)),
            ((2.0, 4.0, 0.0), (4.9, 6.9, 0.0)), ((2.0, 4.0, 0.0), (2.0, -4.0))]

    def answer(start, goal):
        try:
            return transit(start, goal, areas=areas, obstacles=()).poses
        except PlanningError as e:
            return str(e)

    kept = [answer(*ask) for ask in asks]
    assert kept[0] == kept[-1] and transit_route._ROOM.last[1] is transit_route._room(
        areas, [], transit_route._turning(PlannerConfig(**TRON)))[0]
    anew = []
    for ask in reversed(asks):
        transit_route._ROOM.__dict__.clear()
        anew.append(answer(*ask))
    assert kept == anew[::-1]
    # other settings, another room
    transit(asks[0][0], asks[0][1], {'edge_margin': 0.03}, areas=areas, obstacles=())
    assert transit_route._ROOM.last[0][2].edge_margin == 0.03


def test_stopped_anywhere_the_room_stays_good():
    # a search stopped from outside (the node's transit_search_limit) at any of its checks: what's kept of
    # the map is as good as new, the same request and another answered as made anew
    lawn = [(0.0, 0.0), (12.0, 0.0), (12.0, 6.0), (0.0, 6.0)]
    beds = [[(5.0, 3.15), (8.0, 3.15), (8.0, 6.5), (5.0, 6.5)], [(5.0, -0.5), (8.0, -0.5), (8.0, 2.85), (5.0, 2.85)]]
    through = ((2.0, 4.0, 0.0), (2.0, -4.0))
    for areas, obstacles, asks in (
            ([lawn], beds, [((3.0, 1.9, 0.0), (11.0, 3.0)), ((1.0, 0.8, 0.0), (8.6, 3.0, 0.0))]),
            ([FRONT, passage(0.45, ROUND), REAR], [], [through, ((1.0, 6.0, 1.0), (4.0, 2.2, 0.0))]),
            ([FRONT, passage(0.25, SQUARE, 2), REAR], [], [through, ((2.0, 4.0, 0.0), (4.0, 6.0))])):

        def answer(start, goal, stop=None):
            try:
                with progress.stoppable(stop or (lambda: False)):
                    return transit(start, goal, areas=areas, obstacles=obstacles).poses
            except PlanningError as e:
                return str(e)

        want = []
        for ask in asks:
            transit_route._ROOM.__dict__.clear()
            want.append(answer(*ask))
        checks = [0]

        def counted():
            checks[0] += 1
            return False
        transit_route._ROOM.__dict__.clear()
        assert answer(*asks[0], stop=counted) == want[0] and checks[0] > 3
        n = checks[0]
        for at in sorted({1, 2, 3, n // 4, n // 2, n - 1, n}):
            seen = [0]

            def stop():
                seen[0] += 1
                return seen[0] >= at
            transit_route._ROOM.__dict__.clear()
            with pytest.raises(progress.Stopped):
                answer(*asks[0], stop=stop)
            assert [answer(*ask) for ask in asks] == want, at


def test_stopped_on_the_way_in():
    # a start far outside with a long max_outside (the node takes 1 m at most): stopped while looking for where the body
    # fits on the way in, not only once the search has begun
    def stop():
        stop.seen += 1
        return stop.seen > 5
    stop.seen = 0
    transit_route._ROOM.__dict__.clear()
    with pytest.raises(progress.Stopped) as got:
        with progress.stoppable(stop):
            transit((-30.0, 3.0, 0.0), (5.0, 1.0), max_outside=40.0)
    assert 'first_clear' in [f.name for f in got.traceback] and stop.seen == 6


def test_at_the_goal():
    t = transit((2.0, 3.0, 0.0), (2.05, 3.0, 0.1))
    assert t.poses == [] and t.length == 0 and t.warnings == ['at the goal already']
    # there but facing the other way: round on arcs (Dubins' way, where drive_to would turn on the spot)
    for start, goal in (((2.0, 3.0, 0.0), (2.05, 3.0, math.pi)), ((2.0, 3.0, 0.0), (2.0, 3.0, 0.5))):
        t = transit(start, goal)
        check(t, start, goal)
        assert t.spins == [] and t.length < 2.5
    # with turn_on_spot turning there is up to the driver where the body turns there (Review 19), by the tree it doesn't
    # where the mower is: a way like any other (on to the goal turning there, or round)
    t = transit((2.0, 3.0, 0.0), (2.05, 3.0, math.pi), {'turn_on_spot': True})
    assert t.poses == [] and '180 deg off its heading' in t.warnings[0] and 'checked' in t.warnings[0]
    t = transit((4.0, 3.0, math.pi), (3.95, 3.0, 0.5 * math.pi), {'turn_on_spot': True})
    assert t.poses == [] and '90 deg off its heading' in t.warnings[0]
    for x in (4.1, 4.15):
        start, goal = (x, 3.0, math.pi), (x - 0.05, 3.0, 0.5 * math.pi)
        t = transit(start, goal, {'turn_on_spot': True})
        assert t.poses and not any('at the goal already' in w for w in t.warnings)
        check(t, start, goal, {'turn_on_spot': True})


def test_without_body():
    cfg = {'robot_width': None, 'robot_front': None, 'robot_rear': None}
    t = plan_transit((2.0, 3.0, 0.0), (8.0, 3.0, 0.0), AREAS, [TREE], PlannerConfig(**dict(TRON, **cfg)))
    assert len(t.poses) >= 3 and t.warnings and 'no body check' in t.warnings[0]
    tree = Polygon(TREE)
    assert min(tree.distance(Point(p.x, p.y)) for p in t.poses) >= 0.11 - 1e-6


def test_by_the_edge_no_way_past_the_margins(no_easing):
    # a pose by the edge where the body doesn't keep edge_margin (the Tron's): no way, no second try with less (mkay
    # 10.11.)
    cfg = dict(perimeter_passes=3, turn_radius=0.44, robot_front=0.60, robot_rear=0.12, blade_ahead=0.23)
    with pytest.raises(PlanningError, match='^no way arrives at the goal|^the goal |^the body sticks out'):
        transit((3.0, 1.5, 0.0), (2.458, 0.11, 0.0), cfg, areas=[LAWN], max_outside=0.3)


def test_by_the_edge_eased():
    # (the same: eased along the line, the body where it was while recording it, mkay 22.12.; max_outside 0: not)
    cfg = dict(perimeter_passes=3, turn_radius=0.44, robot_front=0.60, robot_rear=0.12, blade_ahead=0.23)
    start, goal = (6.0, 3.0, 0.0), (4.5, 0.04, 0.0)
    t = transit(start, goal, cfg, areas=[LAWN], obstacles=(), max_outside=0.3)
    assert any('eased onto' in w for w in t.warnings)
    with pytest.raises(PlanningError):
        transit(start, goal, cfg, areas=[LAWN], obstacles=(), max_outside=0.0)


def test_from_and_to_the_poses_of_a_plan():
    # the Tron's sim (MowBite OS): one small lawn; every pose of the plan a start, a goal where a way gets there facing
    # its heading (the rules checked); one by the edge no arc gets to facing along it says so
    ring = [(-1.0, -0.8), (2.0, -0.8), (2.0, 0.8), (-1.0, 0.8)]
    cfg = dict(overlap=0.15, lane_order='skip', turn_on_spot=False, turn_types=['u_turn', 'bulb', 'detour'],
               perimeter_passes=1)
    plan = plan_coverage(ring, [], PlannerConfig(**dict(TRON, **cfg)))
    unreachable = []
    for i, p in enumerate(plan.poses[::4]):
        pose = (p.x, p.y, p.yaw)
        t = transit(pose, (0.5, 0.0, 0.0), cfg, areas=[ring], obstacles=())
        if t.poses:  # (else at the goal already)
            check(t, pose, (0.5, 0.0, 0.0), cfg, areas=[ring], obstacles=())
        try:
            t = transit((0.0, 0.0, 0.0), pose, cfg, areas=[ring], obstacles=(), max_outside=0.3)
        except PlanningError as e:
            assert str(e).startswith(('no way arrives at the goal', 'the body sticks out on the way')), e
            unreachable.append(4 * i)
            continue
        if t.poses:
            check(t, (0.0, 0.0, 0.0), pose, cfg, areas=[ring], obstacles=())
    print(len(plan.poses), unreachable)
    assert len(unreachable) < len(plan.poses[::4]) / 2


AWAY_CFG = dict(robot_width=0.47, robot_front=0.6, robot_rear=0.12, turn_radius=0.44, turn_on_spot=False,
                turn_types=['u_turn', 'bulb', 'detour'], mower_width=0.281, recorded_loop=True)
AWAY_LAWN = [(0, 0), (9, 0), (9, 6), (0, 6)]
# on the line by a corner (and a little past it), no way leaving there without turn_off
AWAY_AT = {'on the line': (0.03, 0.58, -math.pi / 2), 'past it': (0.7, 6.01, math.pi - math.radians(3.0))}


def sticks_out(area, corners, p, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return max(area.distance(Point(p.x + c * x - s * y, p.y + s * x + c * y)) for x, y in corners)


@pytest.fixture
def no_easing(monkeypatch):
    """Only the ways off a start tested here, none eased off its loop (_eased, the last one tried)."""
    monkeypatch.setattr(transit_route, 'eased', lambda *args: iter(()))


def first_stretch(body, at, poses, far):
    """The body turning at the start into the first pose's heading, then along poses, far m."""
    turned = normalize_angle(poses[0].yaw - at[2])
    out, way = [body(at[0], at[1], at[2] + turned * k / 60) for k in range(61)], 0.0
    for a, b in zip(poses, poses[1:]):
        way += math.hypot(b.x - a.x, b.y - a.y)
        if way > far:
            break
        out.append(body(b.x, b.y, b.yaw))
    return out


@pytest.mark.parametrize('lawn', [[(0, 0), (10, 0), (10, 7), (7, 7)],
                                  [(0, 0), (9, 0), (9, 4), (4.5, 4), (4.5, 8), (0, 8)]], ids=['sharp', 'inner corner'])
def test_turned_away_all_along_the_recorded_loop(lawn, no_easing):
    """With turn_off a way home from all of the recorded loop, and from nearly anywhere a little beside it, checked from
    the start on. Where none leaves without it, turned away the body is at most AWAY_DEPTH (or as far as at the start)
    out of where it was while the edges were recorded, AWAY_OUT more out of the area than at the start."""
    cfg = PlannerConfig(**AWAY_CFG)
    area, corners = Polygon(lawn), cfg.body_outline
    body, room = Footprint(area, corners).body, transit_route.recording_room([lawn], [], cfg)
    plan = plan_coverage(lawn, [], cfg)
    on = [q for s in plan.segments if s.source in plan.recorded_loops for q in plan.poses[s.start:s.end + 1]]
    mid, turned, none = area.representative_point(), 0, 0
    for k, q in enumerate(on[::6]):
        side, turn = ((0.0, 0.0), (0.015, 0.04), (-0.015, -0.04))[k % 3]
        at = (q.x - side * math.sin(q.yaw), q.y + side * math.cos(q.yaw), q.yaw + turn)
        try:
            got = plan_transit(at, (mid.x, mid.y), [lawn], [], cfg, 0.0, 0.3, turn_off=True)
        except PlanningError:
            assert side, at
            none += 1
            continue
        if not any('turned away' in w for w in got.warnings):
            continue
        turned += 1
        with pytest.raises(PlanningError):
            plan_transit(at, (mid.x, mid.y), [lawn], [], cfg, 0.0, 0.3)
        assert got.start_outside == 0 and (got.poses[0].x, got.poses[0].y) == pytest.approx(at[:2])
        assert angle_diff(got.poses[0].yaw, at[2]) >= transit_route.LEAST_TURN - 1e-6 and got.spins[0] == 0
        deep = max(transit_route.AWAY_DEPTH, transit_route._depth(room, body(*at)))
        start = Pose2D(*at)
        most = sticks_out(area, corners, start, start.yaw) + transit_route.AWAY_OUT
        for b in first_stretch(body, at, got.poses, 0.3):
            assert transit_route._depth(room, b) <= deep + 2e-3, at
            assert max(area.distance(Point(c)) for c in b.exterior.coords) <= most, at
    assert turned >= 3 and none <= 2


@pytest.mark.parametrize('kind', ['temporary', 'drawn'])
@pytest.mark.parametrize('at', AWAY_AT.values(), ids=AWAY_AT.keys())
def test_turning_away_keeps_off_obstacles(kind, at):
    """Turning away (and straight on after) the body keeps out of temporary obstacles and obstacle_margin off the map's,
    wherever it would get into one, within the area and past its edge: another way away, or none at all."""
    cfg, goal = PlannerConfig(**AWAY_CFG), (4.0, 3.0)
    body = Footprint(Polygon(AWAY_LAWN), cfg.body_outline).body
    keep = 0.0 if kind == 'temporary' else cfg.obstacle_margin

    def away(**given):
        return plan_transit(at, goal, [AWAY_LAWN], config=cfg, max_outside=0.3, turn_off=True, **given)
    free = away()
    assert any('turned away' in w for w in free.warnings)
    swept = unary_union(first_stretch(body, at, free.poses, 0.3))
    new = swept.difference(body(*at).buffer(keep + 0.02))  # (what it gets to, clear of the body at the start)
    ring, tried, outside = swept.exterior, 0, 0
    for k in range(24):
        p = ring.interpolate(k / 24, normalized=True)
        if new.distance(p) > 1e-6:
            continue
        box = [(p.x + a, p.y + b) for a, b in ((-0.02, -0.02), (0.02, -0.02), (0.02, 0.02), (-0.02, 0.02))]
        if Polygon(box).distance(body(*at)) < keep + 1e-3:
            continue
        tried += 1
        outside += not Polygon(AWAY_LAWN).intersects(Polygon(box))
        given = {'temporary': [box]} if kind == 'temporary' else {'obstacles': [box], 'bodies': ((box, 'hard'),)}
        try:
            got = away(**given)
        except PlanningError:
            continue
        if any('turned away' in w for w in got.warnings):
            for b in first_stretch(body, at, got.poses, 0.3):
                assert b.intersection(Polygon(box).buffer(max(0.0, keep - 5e-3))).area < 1e-6, (p.x, p.y)
    assert tried >= 3, (tried, outside)


def test_room_to_turn_away():
    """Past the areas' edges AWAY_DEPTH out of where the body was while they were recorded, none of it in an obstacle's
    margin or a temporary one lying there; not past the line of an area drawn, nor with edges hard; none where the body
    is over START_DEPTH out at the start or where it isn't clear of an obstacle there."""
    cfg = PlannerConfig(**AWAY_CFG)
    fits = Footprint(Polygon(AWAY_LAWN), cfg.body_outline)
    at, edge = (4.0, 0.0, 0.0), 0.235

    def room(at=at, cfg=cfg, obstacles=(), bodies=(), temporary=()):
        got = transit_route._away_room(at, [AWAY_LAWN], list(obstacles), cfg, fits, bodies, [None] * len(obstacles),
                                       list(temporary), {})
        return got and got.space
    depth = transit_route.AWAY_DEPTH
    free = room()
    assert free.covers(Point(4.2, -edge - depth + 2e-3)) and not free.covers(Point(4.2, -edge - depth - 0.01))
    box = [(5.0, -0.6), (5.2, -0.6), (5.2, -edge), (5.0, -edge)]
    inside = Polygon(box).buffer(-1e-3)
    assert free.intersects(inside)
    for given in ({'temporary': [box]}, {'obstacles': [box], 'bodies': ((box, 'hard'),)}):
        assert not room(**given).intersects(inside), given
    assert room(at=(4.0, -0.1, 0.0)) is None
    near = [(4.0, 0.2), (4.1, 0.2), (4.1, 0.5), (4.0, 0.5)]
    assert room(temporary=[near]) is None and room(obstacles=[near], bodies=((near, 'hard'),)) is None
    for given in ({'bodies': ((AWAY_LAWN, 'hard'),)}, {'bodies': ((AWAY_LAWN, 'centre'),)},
                  {'cfg': dataclasses.replace(cfg, edges='hard')}):
        assert room(**given) is None
        assert room(at=(4.0, 0.3, 0.0), **given).within(Polygon(AWAY_LAWN).buffer(1e-9)), given


def test_turning_away_out_of_time(monkeypatch):
    """No time left turning away: the first answer (no way leaves the start), not SEARCH_LIMIT; with the first search
    out of time that as ever."""
    cfg = PlannerConfig(**AWAY_CFG)

    def away():
        return plan_transit(AWAY_AT['on the line'], (4.0, 3.0), [AWAY_LAWN], config=cfg, max_outside=0.3, turn_off=True)
    assert any('turned away' in w for w in away().warnings)

    def stopped(*args, **kw):
        raise progress.Stopped()
        yield
    monkeypatch.setattr(transit_route, '_turns_off', stopped)
    with pytest.raises(PlanningError, match='no way leaves the start'):
        away()
    monkeypatch.setattr(transit_route, '_plan_transit', lambda *args, **kw: next(stopped()))
    with pytest.raises(progress.Stopped):
        away()


def test_out_of_the_edge_turns_clear_of_thin_obstacles():
    """leave_edge turning on the spot keeps all of what the body turns over out of an obstacle, one so thin that it
    lies between two headings looked at too."""
    cfg = PlannerConfig(**AWAY_CFG)
    at = Pose2D(0.0, 0.0, 0.0)
    wide = Polygon([(-3, -3), (3, -3), (3, 3), (-3, 3)])
    fits = Footprint(wide, cfg.body_outline)
    corner, hit = math.atan2(0.235, 0.6), []
    for k in range(1, 30):
        # (a post just within the front corner's arc, turning left by 30 deg at least)
        way = corner + math.radians(k)
        post = Point(0.635 * math.cos(way), 0.635 * math.sin(way)).buffer(0.004)
        got, _ = transit_route.leave_edge(at, wide.difference(post), fits, lambda q, yaw: 0.4 < yaw < 0.7, [], 0.3, 0.1,
                                          wide, post)
        if got is None:
            continue
        if any(fits.body(0.0, 0.0, got[-1].yaw * i / 400).intersection(post).area > 1e-7 for i in range(401)):
            hit.append(k)
    assert hit == []
    assert transit_route.leave_edge(at, wide, fits, lambda q, yaw: 0.4 < yaw < 0.7, [], 0.3, 0.1)[0] is not None


@pytest.mark.parametrize('at', [(4.0, 0.03, 0.0), (8.97, 3.0, math.pi / 2), (8.4, 0.03, 0.0)],
                         ids=['along an edge', 'along another', 'before a corner'])
def test_turned_away_by_the_edge_from_a_circle_ahead(at):
    """By an edge, right ahead of a temporary obstacle to pass (a bumper hit: the body in the temporary one, clear of
    the turn round by the one to pass): turned away, the body spin_margin off the one to pass all along and out of the
    temporary one from where the way goes on; none without turn_off, nor where the body is closer to the one to pass."""
    cfg, inner = PlannerConfig(**AWAY_CFG), 0.2
    fits = Footprint(Polygon(AWAY_LAWN), cfg.body_outline)
    room = transit_route.recording_room([AWAY_LAWN], [], cfg)

    def circles(gap):
        far = fits.reach + gap + inner
        c = Point(at[0] + far * math.cos(at[2]), at[1] + far * math.sin(at[2]))
        return [list(c.buffer(r, 8).exterior.coords)[:-1] for r in (inner + 0.3, inner)]

    def away(gap, **kw):
        outer, small = circles(gap)
        return plan_transit(at, (4.0, 3.0), [AWAY_LAWN], config=cfg, max_outside=0.3, temporary=[outer],
                            passing=[small], **kw)
    with pytest.raises(PlanningError):
        away(0.08)
    for gap in (0.0, cfg.spin_margin - 0.01, -0.1):
        with pytest.raises(PlanningError):
            away(gap, turn_off=True)
    got = away(0.08, turn_off=True)
    assert any('turned away' in w for w in got.warnings) and got.start_outside == 0
    outer, small = (Polygon(c) for c in circles(0.08))
    assert fits.body(*at).intersects(outer)
    bodies = first_stretch(fits.body, at, got.poses, 100.0)
    assert min(b.distance(small) for b in bodies) >= cfg.spin_margin - 2e-3
    last = max(i for i, b in enumerate(bodies) if b.intersection(outer).area > 1e-6)
    assert last <= 60 + int(0.3 / cfg.waypoint_spacing) + 1
    assert all(transit_route._depth(room, b) <= transit_route.AWAY_DEPTH + 2e-3 for b in bodies)


# by an obstacle at an edge, along the recorded loop: no way leaves there, turned away neither
ON_BOX = [(4.0, 0.4), (4.5, 0.4), (4.5, 0.9), (4.0, 0.9)]
ON_AT = (3.75, 0.03, 0.0)


def line_on(at=ON_AT, first=0.05, n=35, step=0.1):
    """The poses to mow next on a straight line, the first one `first` m ahead of at."""
    c, s = math.cos(at[2]), math.sin(at[2])
    return [(at[0] + (first + k * step) * c, at[1] + (first + k * step) * s, at[2]) for k in range(n)]


def drive_on(on, at=ON_AT, box=ON_BOX, cfg=None, **kw):
    kw.setdefault('bodies', ((box, 'hard'),))
    return plan_transit(at, (4.0, 4.0), [AWAY_LAWN], [box], PlannerConfig(**dict(AWAY_CFG, **(cfg or {}))), 0.0, 0.3,
                        turn_off=True, drive_on=on, **kw)


def test_driven_on_along_the_poses_to_mow_next(no_easing):
    """Where no way leaves the start, turned away neither, the way goes on along drive_on first, to where one does;
    without any as before. From a start beside the line too: the offset gone after ON_BLEND m, the body all along it
    in the recording room, clear of the obstacle, ON_OUT out of the area at most, the centre no further than at start.
    Where a way leaves the start anyway they change nothing."""
    cfg = PlannerConfig(**AWAY_CFG)
    area, box = Polygon(AWAY_LAWN), Polygon(ON_BOX)
    body, corners = Footprint(area, cfg.body_outline).body, cfg.body_outline
    with pytest.raises(PlanningError) as e:
        drive_on([])
    assert 'no way' in str(e.value)
    room = transit_route.recording_room([AWAY_LAWN], [], cfg)
    for at in (ON_AT, (3.75, 0.045, 0.02), (3.75, 0.015, -0.02)):
        line = line_on()
        got = drive_on(line, at=at)
        assert 0.1 - 1e-6 <= got.drive_on <= transit_route.ON_MAX and got.start_outside == 0
        assert any('driven on' in w for w in got.warnings)
        assert (got.poses[0].x, got.poses[0].y) == at[:2] and angle_diff(got.poses[0].yaw, at[2]) < SPIN
        start, way, last = Pose2D(*at), 0.0, Pose2D(*at)
        for q in got.poses:
            way += math.hypot(q.x - last.x, q.y - last.y)
            last = q
            if way > got.drive_on + 1e-6:
                break
            assert sticks_out(area, corners, q, q.yaw) <= max(transit_route.ON_OUT,
                                                               sticks_out(area, corners, start, start.yaw)) + 3e-3
            assert area.distance(Point(q.x, q.y)) <= area.distance(Point(*at[:2])) + 1e-5
            assert body(q.x, q.y, q.yaw).distance(box) >= cfg.obstacle_margin - 5e-3
            assert transit_route._depth(room, body(q.x, q.y, q.yaw)) <= transit_route.AWAY_DEPTH + 2e-3
            if way >= transit_route.ON_BLEND:
                assert q.y == pytest.approx(0.03, abs=1e-6)
    far = (4.0, 3.0, 0.0)
    ways = [plan_transit(far, (1.0, 1.0), [AWAY_LAWN], config=cfg, drive_on=on, turn_off=True) for on in
            ([], line_on(far))]
    assert ways[0].poses == ways[1].poses and ways[1].drive_on == 0


def test_not_driven_on_along_unusable_poses(no_easing):
    """The poses aren't relied on: the first one behind, too far away, beside or facing another way: not driven on.
    Before one too far on, behind the one before or turning on the spot the way ends. Too many or no numbers:
    BAD_REQUEST, whether they're needed or not. Never more than ON_MAX."""
    along = transit_route._along
    at = Pose2D(*ON_AT)

    def on(poses):
        return along(at, transit_route.checked_on(poses))
    gap = transit_route.ON_GAP
    for bad in (line_on(first=-0.05), line_on(first=gap + 0.01), [(x, y + gap + 0.01, h) for x, y, h in line_on()],
                [(x, y, h + math.pi) for x, y, h in line_on()], [(x, y, h + SPIN + 0.02) for x, y, h in line_on()], []):
        assert on(bad) == []
        if bad:
            with pytest.raises(PlanningError):
                drive_on(bad)
    line = line_on()
    whole = on(line)
    assert transit_route.ON_MAX - 0.11 <= sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(whole, whole[1:])) \
        <= transit_route.ON_MAX
    x, y, h = line[5]
    end = whole[:6]  # (the start and the five before it)
    jump = line[:5] + [(px + gap, py, ph) for px, py, ph in line[5:]]
    back = line[:5] + [(line[4][0] - 0.1, y, h)] + line[6:]
    turn = line[:5] + [(px, py, ph + SPIN + 0.02) for px, py, ph in line[5:]]
    for cut in (jump, back, turn):
        assert [(p.x, p.y) for p in on(cut)] == [(p.x, p.y) for p in end]
    for broken in ([(math.nan, 0.0, 0.0)], [(0.0, math.inf, 0.0)], [(0.0, 0.0, math.nan)],
                   line_on(n=transit_route.ON_POSES + 1, step=1e-3)):
        for start in (ON_AT, (4.0, 3.0, 0.0)):
            with pytest.raises(PlanningError) as e:
                drive_on(broken, at=start)
            assert e.value.word == 'BAD_REQUEST'


def test_room_to_drive_on():
    """Driving on the body is ON_OUT out of the areas at most (or as far as at the start, not AWAY_OUT further), not
    past a drawn line nor with edges hard; from a start more than START_DEPTH out of where it was not at all."""
    cfg = PlannerConfig(**AWAY_CFG)
    fits = Footprint(Polygon(AWAY_LAWN), cfg.body_outline)
    wide = dataclasses.replace(cfg, robot_width=0.6)  # (recorded with a wider body: the recording room no limit)

    def room(at=(4.0, 0.0, 0.0), cfg=cfg, bodies=()):
        got = transit_route._away_room(at, [AWAY_LAWN], [], cfg, fits, bodies, (), (), {}, on=True)
        return got and got.space
    bodies = ((AWAY_LAWN, tuple(wide.body_outline)),)
    most = transit_route.ON_OUT
    free = room(bodies=bodies)
    assert free.covers(Point(4.2, -most + 5e-3)) and not free.covers(Point(4.2, -most - 5e-3))
    out = room(at=(4.0, -0.055, 0.0), bodies=bodies)  # (0.29 m out at the start)
    assert out.covers(Point(4.2, -0.285)) and not out.covers(Point(4.2, -0.3))
    assert room(at=(4.0, -0.1, 0.0)) is None
    for given in ({'bodies': ((AWAY_LAWN, 'hard'),)}, {'bodies': ((AWAY_LAWN, 'centre'),)},
                  {'cfg': dataclasses.replace(cfg, edges='hard')}):
        assert room(**given) is None
        assert room(at=(4.0, 0.3, 0.0), **given).within(Polygon(AWAY_LAWN).buffer(1e-9)), given


def test_driven_on_the_centre_no_further_out():
    """The poses leading the centre further out of the areas than at the start: not driven on past there."""
    cfg = PlannerConfig(**AWAY_CFG)
    space, fits, _ = transit_route._room([AWAY_LAWN], [], cfg)
    wide = Footprint(Polygon(AWAY_LAWN).buffer(5.0), cfg.body_outline)
    at = Pose2D(4.0, 0.0, -0.1)
    poses = transit_route.checked_on([(4.0 + 0.1 * k, -0.01 * k, -0.1) for k in range(1, 20)])
    assert len(transit_route._along(at, poses)) > 10
    assert list(transit_route._ways_on(at, poses, wide, wide, space.buffer(5.0), Polygon(AWAY_LAWN), 0.44, 0.3,
                                       0.1)) == []
    assert list(transit_route._ways_on(at, poses, wide, wide, space.buffer(5.0), Polygon(AWAY_LAWN).buffer(1.0), 0.44,
                                       0.3, 0.1))


def test_turned_after_driving_on_no_further_out(monkeypatch):
    """Turning away where the way along the poses ends (a corner of the path, no check of its own when driven) the body
    stays in the room to drive on in and AWAY_OUT further out of the areas at most than arriving there."""
    cfg, area = PlannerConfig(**AWAY_CFG), Polygon(AWAY_LAWN)
    fits = Footprint(Polygon([(0, 5), (0.1, 5), (0.1, 5.1)]), cfg.body_outline)  # (fits nowhere: always turned)
    room, seen = Footprint(area.buffer(5.0), cfg.body_outline), []
    monkeypatch.setattr(transit_route, '_turns_off', lambda at, by, *args: seen.append((at, by)) or iter(()))
    at = Pose2D(4.0, 0.15, 0.0)
    assert list(transit_route._ways_on(at, transit_route.checked_on(line_on((4.0, 0.15, 0.0))), room, fits, area, area,
                                       0.44, 0.3, 0.1)) == []
    assert len(seen) > 20
    for (x, y, yaw), by in seen:
        most = sticks_out(area, cfg.body_outline, Pose2D(x, y, yaw), yaw) + transit_route.AWAY_OUT
        assert by.fits_pose(x, y, yaw)
        assert by.space.covers(Point(x, -most + 0.01)) and not by.space.covers(Point(x, -most - 1e-3))


@pytest.mark.parametrize('kind', ['temporary', 'to pass', 'drawn'])
def test_driven_on_not_into_obstacles(kind, no_easing):
    """Driven on, the body keeps out of temporary obstacles (the whole of one to pass) and obstacle_margin off the
    map's, one so thin that it lies between two poses too: none lets it past one on its way there."""
    cfg = PlannerConfig(**AWAY_CFG)
    free = drive_on(line_on())
    nose = ON_AT[0] + cfg.robot_front
    body = Footprint(Polygon(AWAY_LAWN), cfg.body_outline).body
    for ahead in (0.15, 0.04 + 0.5 * free.drive_on):
        for y in (-0.15, 0.0, 0.2):
            thin = [(nose + ahead, y), (nose + ahead + 0.004, y), (nose + ahead + 0.004, y + 0.004),
                    (nose + ahead, y + 0.004)]
            if kind == 'drawn':
                with pytest.raises(PlanningError):
                    plan_transit(ON_AT, (4.0, 4.0), [AWAY_LAWN], [ON_BOX, thin], cfg, 0.0, 0.3, turn_off=True,
                                 bodies=((ON_BOX, 'hard'), (thin, 'hard')), drive_on=line_on())
                continue
            given = {'temporary': [thin]}
            if kind == 'to pass':
                given = {'temporary': [list(Point(thin[0]).buffer(0.05, 4).exterior.coords)[:-1]], 'passing': [thin]}
            try:
                got = drive_on(line_on(), **given)
            except PlanningError:
                continue
            way, last, seen = 0.0, Pose2D(*ON_AT), Polygon(given['temporary'][0])
            for a, b in zip([Pose2D(*ON_AT)] + got.poses, got.poses):
                way += math.hypot(b.x - a.x, b.y - a.y)
                if way > got.drive_on + 1e-6:
                    break
                assert unary_union([body(a.x, a.y, a.yaw), body(b.x, b.y, b.yaw)]).convex_hull.intersection(
                    seen).area < 1e-9, (ahead, y)


def test_driving_on_checks_tight_arcs_turning():
    """An arc tighter than ON_ARC is checked turning on the spot at each pose as well, one wider isn't; either way all
    the body passes over from one pose to the next."""
    wide = Polygon([(-2, -2), (3, -2), (3, 3), (-2, 3)])
    corners = PlannerConfig(**AWAY_CFG).body_outline
    a, b = Pose2D(0.0, 0.0, 0.0), Pose2D(0.05, 0.0, 0.25)
    assert transit_route._fits_along(Footprint(wide, corners), a, b)
    reach = math.hypot(0.6, 0.235) - 1e-3
    way = math.atan2(0.235, 0.6) + 0.22
    spot = Point(0.05 + reach * math.cos(way), reach * math.sin(way)).buffer(5e-4)
    room = Footprint(wide.difference(spot), corners)
    assert not transit_route._fits_along(room, a, b)
    # (a post passed over between two poses on a wider arc, the body at neither)
    free = Footprint(wide, corners)
    c, d = Pose2D(0.0, 0.0, 0.0), Pose2D(0.1, 0.01, 0.2)
    at = [free.body(q.x, q.y, q.yaw) for q in (c, d)]
    between = unary_union(at).convex_hull.difference(unary_union(at).buffer(1e-3))
    post = between.representative_point().buffer(2e-4)
    thin = Footprint(wide.difference(post), corners)
    assert thin.fits_pose(c.x, c.y, c.yaw) and thin.fits_pose(d.x, d.y, d.yaw)
    assert transit_route._fits_along(free, c, d) and not transit_route._fits_along(thin, c, d)


def test_driving_on_out_of_time(monkeypatch, no_easing):
    """No time left driving on: the first answer (no way leaves the start), not SEARCH_LIMIT; at most ON_TRIES ways on
    are looked for."""
    first = []
    with pytest.raises(PlanningError) as e:
        drive_on([])
    assert drive_on(line_on()).drive_on > 0
    real = transit_route._plan_transit

    def none_on(start, *args, **kw):
        first.append(start)
        if len(first) == 1:
            return real(start, *args, **kw)
        raise PlanningError('none')
    with monkeypatch.context() as m:
        m.setattr(transit_route, '_plan_transit', none_on)
        m.setattr(transit_route, '_off_start', lambda *args, **kw: None)
        with pytest.raises(PlanningError) as got:
            drive_on(line_on())
    assert str(got.value) == str(e.value) and 1 < len(first) <= 1 + transit_route.ON_TRIES

    def stopped(*args, **kw):
        raise progress.Stopped()
        yield
    monkeypatch.setattr(transit_route, '_ways_on', stopped)
    with pytest.raises(PlanningError) as got:
        drive_on(line_on())
    assert str(got.value) == str(e.value)


def test_no_turn_too_small_to_be_one():
    """The turns tried on the spot are LEAST_TURN at least (MowBite OS' follower steers off driving from less than 15
    deg off its way, SPIN, unchecked), up to a half turn, that one checked both ways round."""
    for yaw in (0.0, 2.0, -3.0):
        turns = [angle_diff(h, yaw) for h in transit_route._headings(yaw)]
        assert turns[0] == pytest.approx(0.0, abs=1e-9) and all(
            b > a - 1e-9 for a, b in zip(turns, turns[1:]))
        assert min(turns[1:]) == pytest.approx(transit_route.LEAST_TURN) and max(turns) == pytest.approx(math.pi)
        assert len(turns) == len({round(h, 6) for h in transit_route._headings(yaw)})
    assert transit_route.LEAST_TURN > SPIN + math.radians(3.0)
    corners = PlannerConfig(**AWAY_CFG).body_outline
    wide = Polygon([(-2, -2), (2, -2), (2, 2), (-2, 2)])
    for side in (1.0, -1.0):  # (a post in the way of one of the two ways round)
        room = Footprint(wide.difference(Point(0.0, side * 0.55).buffer(0.01)), corners)
        for turn in (math.pi, -math.pi, math.pi - 0.05, 0.05 - math.pi):
            assert not transit_route._sweeps(room, 0.0, 0.0, 0.0, turn)
        assert transit_route._sweeps(room, 0.0, 0.0, 0.0, -side * math.radians(120.0))


def seen_depth(cfg, pose, ring):
    """m the body at pose reaches into ring at most (its edge's points 5 mm apart)."""
    poly, body = Polygon(ring), Footprint(Polygon(), cfg.body_outline).body(pose.x, pose.y, pose.yaw)
    e = body.exterior
    points = [e.interpolate(k * 0.005) for k in range(int(e.length / 0.005) + 1)]
    return max([poly.exterior.distance(q) for q in points if poly.covers(q)] + [0.0])


def test_unchecked_stretches_keep_out_of_temporary_obstacles():
    """The stretch from a start or to a goal outside of where the body fits, unchecked against the areas' edges, not
    into a temporary obstacle: to the goal the body SEEN_GOAL into one at most (as MowBite OS lets a way into the ring
    round its station), from the start no deeper in than there (Vollanalyse 2, planer04-ros1-os-b F1)."""
    cfg = PlannerConfig(**TRON)
    seen = circle(6.0, 3.0, 0.5, 24)
    for into in (0.1, 0.2, 0.29):
        goal = (5.5 - 0.54 + into, 3.0, 0.0)
        with pytest.raises(PlanningError, match='temporary obstacle') as e:
            transit((1.0, 1.0, 0.0), goal, obstacles=[], max_outside=0.3, temporary=[seen])
        assert e.value.word == 'GOAL_OUTSIDE'
    goal = (5.5 - 0.54 + 0.02, 3.0, 0.0)
    t = transit((1.0, 1.0, 0.0), goal, obstacles=[], max_outside=0.3, temporary=[seen])
    assert max(seen_depth(cfg, p, seen) for p in t.poses) <= transit_route.SEEN_GOAL + 0.005
    # from the start: a strip of one ahead, the nose 5 cm in it; straight on over it is no way out
    strip = [(5.0, 2.5), (5.15, 2.5), (5.15, 3.5), (5.0, 3.5)]
    start = (5.0 - 0.54 + 0.05, 3.0, 0.0)
    deep = seen_depth(cfg, Pose2D(*start), strip)
    for most in (0.3, 1.0):
        try:
            t = transit(start, (9.0, 1.0, 0.0), obstacles=[], max_outside=most, temporary=[strip])
        except PlanningError as e:
            assert e.word == 'START_OUTSIDE'
            continue
        assert max(seen_depth(cfg, p, strip) for p in t.poses) <= deep + 0.005


def test_start_deep_in_an_obstacle():
    """A start with the body further into an obstacle than where it was while recording it: straight out of there
    only START_DEEP at most past that, further the mower and the map don't go together; the way out says the body is
    in an obstacle (Vollanalyse 2, planer04-ros1-os-b F4)."""
    bed = [(3.0, 2.0), (5.0, 2.0), (5.0, 4.0), (3.0, 4.0)]
    t = transit((3.12, 3.0, 2.62), (1.0, 5.0, math.pi), obstacles=[bed], max_outside=0.3)
    assert any('in an obstacle' in w for w in t.warnings) and not any('closer to an edge' in w for w in t.warnings)
    with pytest.raises(PlanningError, match=r'the start \(3.44, 3.00\): the body is 0.\d\d m inside an obstacle, '
                                            r'further than 0.3 m') as e:
        transit((3.44, 3.0, 2.22), (1.0, 5.0, math.pi), obstacles=[bed], max_outside=1.0)
    assert e.value.word == 'START_OUTSIDE'


def test_turned_away_sweeps_clear_of_the_ones_to_pass():
    """Turning away from a start boxed in by temporary obstacles: all the body sweeps over turning on the spot clear
    of the ones to pass, also with spin_margin 0 (fits_turn then checks poses 10 deg apart only; Vollanalyse 2,
    planer04-ros1-os-b F2)."""
    cfg = PlannerConfig(**dict(TRON, spin_margin=0.0))
    start = (4.1, 3.0, 0.0)
    seen, small = circle(5.0, 3.0, 0.45, 12), circle(5.0, 3.0, 0.2, 12)
    fp = Footprint(Polygon(), cfg.body_outline)
    for deg in range(122, 142, 4):
        px, py = start[0] + 0.28 * math.cos(math.radians(deg)), start[1] + 0.28 * math.sin(math.radians(deg))
        tiny = [(px, py), (px - 0.006, py + 0.004), (px - 0.002, py + 0.008)]
        if fp.body(*start).intersects(Polygon(tiny)):
            continue
        try:
            t = transit(start, (1.0, 1.0, math.pi), cfg={'spin_margin': 0.0}, obstacles=[], temporary=[seen, tiny],
                        passing=[small, tiny])
        except PlanningError:
            continue
        yaws = [start[2]] + [p.yaw for p in t.poses if math.hypot(p.x - start[0], p.y - start[1]) < 1e-6]
        for a, b in zip(yaws, yaws[1:]):
            turn = normalize_angle(b - a)
            assert not any(fp.body(start[0], start[1], a + turn * k / 120).intersects(Polygon(tiny))
                           for k in range(121)), deg


def _hedge(long):  # two beds, a hedge 0.2 m wide between them
    a, b = 6 - long / 2, 6 + long / 2
    return [[(a - 2, 3), (a, 3), (a, 3.9), (b, 3.9), (b, 3), (b + 2, 3),
             (b + 2, 5), (b, 5), (b, 4.1), (a, 4.1), (a, 5), (a - 2, 5)]]


def _walled(wide):  # a house with a wall
    return [[(3, 3), (5, 3), (5, 4 - wide / 2), (8, 4 - wide / 2), (8, 4 + wide / 2), (5, 4 + wide / 2), (5, 5), (3, 5)]]


def _lapped(over):  # a house and a terrace over each other
    a, b = 6 - over / 2, 6 + over / 2
    return [[(3, 2), (b, 2), (b, 6), (3, 6)], [(a, 2), (9, 2), (9, 6), (a, 6)]]


@pytest.mark.parametrize('obstacles', [_walled(0.05), _walled(0.2), _walled(0.46), _lapped(0.0), _lapped(0.2),
                                       _lapped(0.4), _hedge(0.2), _hedge(0.6), _hedge(2.0)])
def test_drawn_obstacles_round_narrow_parts(obstacles):
    """Obstacles drawn as the centre track: no way through a part narrower than the body nor where two lie over each
    other, about as far round as with hard lines; the centre in none of them, also where the body's nose may reach
    into one (a corner inwards)."""
    lawn = [(0.0, 0.0), (12.0, 0.0), (12.0, 8.0), (0.0, 8.0)]
    cfg = PlannerConfig(**TRON)
    start, goal = (6.0, 1.0, math.pi / 2), (6.0, 7.0, math.pi / 2)
    inside = unary_union([Polygon(o) for o in obstacles])

    def way(edge, margin=None):
        t = plan_transit(start, goal, [lawn], obstacles, cfg, bodies=tuple((o, edge) for o in obstacles),
                         margins=[margin] * len(obstacles))
        line = LineString([(p.x, p.y) for p in t.poses])
        assert line.intersection(inside.buffer(-1e-6)).length == 0.0
        return t.length
    hard = way('hard')
    assert hard > 6.5 and hard - 1.3 < way('centre') < hard + 0.1
    assert way('centre', 0.0) > 6.5
    for margin in (0.0, 0.1):
        space, _ = transit_route.centre_space([lawn], obstacles, cfg, tuple((o, 'centre') for o in obstacles),
                                              [margin] * len(obstacles))
        assert space.intersection(inside).area < 1e-9


@pytest.mark.parametrize('obstacles, start, goal, margin, max_outside', [
    # a corner inwards of two lying 5 cm over each other, the nose along the seam
    ([[(3, 4.1), (6.025, 4.1), (6.025, 6), (3, 6)], [(5.975, 2.1), (9, 2.1), (9, 5), (5.975, 5)]],
     (6.055, 5.06, -math.pi / 2), (1.5, 1.0), None, 0.3),
    # two touching corner on corner, and one outline crossing itself
    ([[(3.5, 1.5), (6, 1.5), (6, 4), (3.5, 4)], [(6, 4), (8.5, 4), (8.5, 6.5), (6, 6.5)]],
     (7.5, 2.5, 2.3), (4.5, 5.5, 2.3), 0.05, 0.3),
    ([[(3.84, 1.92), (8.16, 6.08), (8.16, 1.92), (3.84, 6.08)]],
     (6, 1.5, math.pi / 2), (6, 6.5, math.pi / 2), None, 0.3),
    # the arm of an L, straight on over it from right by its corner
    ([[(4, 3), (7, 3), (7, 3.8), (4.8, 3.8), (4.8, 5.5), (4, 5.5)]], (4.972, 3.919, 2.887), (1.2, 6.8), None, 1.0)])
def test_drawn_obstacles_not_through(obstacles, start, goal, margin, max_outside):
    """The centre stays out of obstacles drawn as the centre track on the ways off an edge too (by where the body was
    while recording it could go along a seam), and doesn't go through where two only touch: round, or refused."""
    lawn = [(0.0, 0.0), (12.0, 0.0), (12.0, 8.0), (0.0, 8.0)]
    cfg = PlannerConfig(robot_width=0.47, robot_front=0.6, robot_rear=0.12, mower_width=0.22, turn_radius=0.44)
    inside = unary_union([Polygon(o).buffer(0) for o in obstacles])
    try:
        t = plan_transit(start, goal, [lawn], obstacles, cfg, bodies=tuple((o, 'centre') for o in obstacles),
                         margins=[margin] * len(obstacles), max_outside=max_outside, turn_off=True)
    except PlanningError as e:
        assert e.word == 'START_OUTSIDE'
        return
    line = LineString([(p.x, p.y) for p in t.poses])
    assert line.intersection(inside.buffer(-1e-3)).length == 0.0 and t.length > 8.0


def test_off_drawn():
    """No deeper into one drawn than at the start; not through where two touch nor a narrow part however deep it is
    there; away from a corner inwards; into one driven round 5 cm, or as deep as at the start; without any everywhere."""
    cfg = PlannerConfig(**TRON)

    def off(at, obstacles, bodies):
        return transit_route.off_drawn(at, transit_route._drawn(obstacles, bodies, cfg, {}))
    a, b = [(0, 0), (1, 0), (1, 1), (0, 1)], [(1, 1), (2, 1), (2, 2), (1, 2)]
    both = [a, b, TREE], ((a, 'centre'), (b, 'hard'))
    at = off((1.5, 0.5), *both)
    assert at((1.5, 0.5), (1.5, 0.95)) and at((1.0, 0.5), (1.0, 0.0)) and at((1.5, 0.5), (1.5, 0.5))
    assert not at((1.5, 0.5), (0.5, 1.5)) and not at((1.5, 0.5), (0.9, 0.5)) and not at((4, 3), (6, 3))
    deep = off((0.95, 0.5), *both)
    assert deep((0.95, 0.5), (1.5, 0.5)) and deep((0.95, 0.5), (0.95, 0.2)) and not deep((0.95, 0.5), (0.9, 0.5))
    assert not off((0.75, 0.9988), *both)((0.75, 0.9988), (1.25, 0.9988))  # (by the corner they touch at)
    hedge = _hedge(0.4)[0]
    assert not off((5.76, 3.5), [hedge], ((hedge, 'centre'),))((5.76, 3.5), (5.9, 4.5))  # (0.04 in the bed, 0.2 thick)
    corner = [(0, 0), (3, 0), (3, 1), (1, 1), (1, 3), (0, 3)]
    for d in (0.0, 0.03, -0.003):
        assert off((1 - d, 1 - d), [corner], ((corner, 'centre'),))((1 - d, 1 - d), (1.3, 1.3))
    tree = off((4.3, 3), [TREE], ())
    assert tree((4.3, 3), (4.44, 3)) and not tree((4.3, 3), (4.47, 3))
    in_it = off((4.6, 3), [TREE], ())
    assert in_it((4.6, 3), (4.3, 3)) and not in_it((4.6, 3), (4.61, 3))
    assert off((5, 3), [], ())((5, 3), (6, 3))


@pytest.mark.parametrize('ring', [1, -1], ids=['left', 'right'])
@pytest.mark.parametrize('wide', [0.5, 0.7])
def test_recorded_obstacle_not_through(wide, ring):
    """An L driven round, its arms so thin the body reached through them at the corner inwards: no way through an arm
    (MowBite OS' safety filter stops the mower more than 0.10 m in), round it instead, also from its line."""
    bed = [(4, 2), (8, 2), (8, 2 + wide), (4 + wide, 2 + wide), (4 + wide, 6), (4, 6)][::ring]
    lawn = [(0.0, 0.0), (12.0, 0.0), (12.0, 8.0), (0.0, 8.0)]
    inside = Polygon(bed)

    def deep(start, goal, margin):
        cfg = PlannerConfig(robot_width=0.47, robot_front=0.6, robot_rear=0.12, mower_width=0.22, turn_radius=0.44,
                            obstacle_margin=margin)
        t = plan_transit(start, goal, [lawn], [bed], cfg, max_outside=0.3, turn_off=True)
        line = LineString([(p.x, p.y) for p in t.poses])
        assert t.length > 5.0
        at = [line.interpolate(k * 0.01) for k in range(int(line.length / 0.01) + 1)]
        return max(inside.exterior.distance(p) if inside.contains(p) else 0.0 for p in at)
    for margin in (0.0, 0.05):
        assert deep((5.6, 4.0, math.pi), (3.0, 4.0, math.pi), margin) < 0.052
        assert deep((5.5, 3.6, -2.3), (3.0, 1.0, -2.3), margin) < 0.052
        assert deep((4 + wide, 4.5, math.pi / 2), (3.0, 1.0, -2.3), margin) < 0.052


def test_drawn_obstacle_wide_as_recorded():
    """One wide enough everywhere, drawn as the centre track: the ways as round one recorded."""
    start, goal = (3.0, 1.0, 0.0), (7.0, 5.0, math.pi / 2)
    drawn = transit(start, goal, bodies=((TREE, 'centre'),))
    assert drawn.length == pytest.approx(transit(start, goal).length, abs=0.1)


# a robot in the middle of the outermost loop, 3 cm in from the line (MowBite OS' recorded_loop_margin)
LOOP = dict(TRON, robot_front=0.6, robot_rear=0.12, turn_radius=0.44)
ON_LOOP = [((6.0, 0.03, 0.0), 'bottom'), ((8.97, 3.0, math.pi / 2), 'right'), ((2.6, 0.03, 0.0), 'past a corner'),
           ((3.0, 5.97, 0.0), 'the other way round')]


@pytest.mark.parametrize('goal, where', ON_LOOP, ids=[w for _, w in ON_LOOP])
def test_onto_a_loop_by_the_edge(goal, where):
    """A goal in the middle of the outermost loop, facing along it: eased onto it from further in, the body where it was
    while the line was recorded, no turn on the spot by the edge; with goal_straight as before."""
    lawn = [(0.0, 0.0), (9.0, 0.0), (9.0, 6.0), (0.0, 6.0)]
    cfg = PlannerConfig(**LOOP)
    t = plan_transit((4.5, 3.0, 0.0), goal, [lawn], [], cfg, max_outside=0.3)
    assert any('eased onto' in w for w in t.warnings) and t.goal_outside == 0.0
    last = t.poses[-1]
    assert (last.x, last.y, last.yaw) == pytest.approx(goal)
    room = Footprint(transit_route.recording_room([lawn], [], cfg), cfg.body_outline)
    assert room.bad_poses(t.poses) == []
    assert all(math.hypot(t.poses[i].x - last.x, t.poses[i].y - last.y) > 1.4 for i in t.spins)
    assert t.length == pytest.approx(path(t.poses)) and t.length < 14.0
    with pytest.raises(PlanningError):
        plan_transit((4.5, 3.0, 0.0), goal, [lawn], [], cfg, goal_straight=0.5, max_outside=0.3)


def path(poses):
    return sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(poses, poses[1:]))


def test_eased():
    """The ways along a loop: ending or starting at the pose, away from the edge at the other end; none for a pose
    facing across the line or far off it."""
    lawn, bed = [(0.0, 0.0), (12.0, 0.0), (12.0, 6.0), (0.0, 6.0)], [(4.0, 2.0), (8.0, 2.0), (8.0, 4.0), (4.0, 4.0)]
    line = Polygon(lawn).exterior
    for yaw in (0.0, math.pi):
        for onto in (True, False):
            at = Pose2D(6.0, 0.03, yaw)
            ways = list(easing.eased(at, onto, [lawn], [], 0.1))
            assert len(ways) >= 8
            for w in ways:
                assert w[-1 if onto else 0] == at
                far = w[0 if onto else -1]
                assert line.distance(Point(far.x, far.y)) > 0.15 and math.cos(far.yaw - yaw) > 0.7
                assert (far.x < at.x) == (onto == (yaw == 0.0))
                assert all(angle_diff(a.yaw, b.yaw) <= math.radians(10) + 1e-9 for a, b in zip(w, w[1:]))
    by_bed = list(easing.eased(Pose2D(6.0, 1.9, 0.0), True, [lawn], [bed], 0.1))
    assert by_bed and all(w[0].y < 1.8 for w in by_bed)
    for at in (Pose2D(6.0, 0.03, 0.6), Pose2D(6.0, 1.0, 0.0)):
        assert not list(easing.eased(at, True, [lawn], [], 0.1))


def test_off_a_loop_by_the_edge():
    """_eased the other way: where nothing else leaves the start (here: said so), off the loop along it, then on."""
    lawn, cfg = [(0.0, 0.0), (9.0, 0.0), (9.0, 6.0), (0.0, 6.0)], PlannerConfig(**LOOP)
    start, goal = (3.0, 0.03, 0.0), (4.5, 4.0)
    asked = []

    def way(at, to):
        asked.append(at)
        if at is start:
            raise transit_route._NoWayOff('no way', word='START_OUTSIDE')
        return plan_transit(at, to, [lawn], [], cfg, max_outside=0.3)
    t = transit_route._eased(start, goal, [lawn], [], cfg, 0.0, (), (), (), way)
    assert len(asked) == 2 and 'eased off' in t.warnings[0] and t.spins[:1] != [0]
    assert (t.poses[0].x, t.poses[0].y) == start[:2] and (t.poses[-1].x, t.poses[-1].y) == pytest.approx(goal)
    asked.clear()

    def none(at, to):
        asked.append(at)
        raise PlanningError('no way', word='START_OUTSIDE')
    with pytest.raises(PlanningError, match='no way'):
        transit_route._eased(start, goal, [lawn], [], cfg, 0.0, (), (), (), none)
    assert 2 < len(asked) <= 1 + transit_route.EASE_TRIES

    def wrong(at, to):
        raise PlanningError('bad', word='BAD_REQUEST')
    with pytest.raises(PlanningError, match='bad'):
        transit_route._eased(start, goal, [lawn], [], cfg, 0.0, (), (), (), wrong)


@pytest.mark.parametrize('aside', [0.0, 0.3])
def test_cut_back_onto_the_loop(aside):
    """Something seen on the outermost loop (or 30 cm in from it), the robot right before it: the loop goes on a few m
    behind it, not with the next loop only."""
    lawn = [(0.0, 0.0), (16.0, 0.0), (16.0, 8.0), (0.0, 8.0)]
    cfg = PlannerConfig(**LOOP)
    poses = [Pose2D(0.1 * k, 0.03, 0.0) for k in range(20, 141)]
    thing = Point(5.0, 0.03 + aside)
    seen, smaller = ([tuple(c) for c in thing.buffer(r, 4).exterior.coords[:-1]] for r in (0.5, 0.25))
    start = (3.85, 0.03, 0.0)
    first = next(i for i, p in enumerate(poses) if p.x > start[0])

    def way(a, b, passing=()):
        return plan_transit(a, b, [lawn], [], cfg, max_outside=0.3, temporary=[seen], passing=passing, turn_off=True)
    cut = transit_route.cut_plan(start, poses, [0], first, [seen], cfg, way, [smaller])
    assert cut.pieces and cut.pieces[-1][1] == len(poses) - 1 and cut.left_out_from == len(poses)
    assert poses[cut.pieces[-1][0]].x < 10.0


# the blade on along the way (round an object, on to the next path): a lawn, a path (navigation) along its south side
# and one in an inside corner of an L
SIDE = [(-1.0, -1.5), (11.0, -1.5), (11.0, 0.0), (-1.0, 0.0)]
OBLONG = [(0.0, 0.0), (10.0, 0.0), (10.0, 6.0), (0.0, 6.0)]
CFG = PlannerConfig(**TRON)
BLADE = {'mower_width': 0.38, 'blade_ahead': 0.23, 'edge_margin': 0.05}


def reach_over(cfg, start, poses, areas):
    """m the blade's disc reaches over areas along poses at most, its middle worked out here, 1 cm apart, turning on
    the spot too."""
    over, at = 0.0, []
    before = Pose2D(*start)
    for p in poses:
        n = max(1, int(math.hypot(p.x - before.x, p.y - before.y) / 0.01), int(angle_diff(p.yaw, before.yaw) / 0.05))
        d = math.remainder(p.yaw - before.yaw, 2.0 * math.pi)
        at += [(before.x + (p.x - before.x) * k / n, before.y + (p.y - before.y) * k / n, before.yaw + d * k / n)
               for k in range(n + 1)]
        before = p
    for x, y, yaw in at:
        q = Point(x + cfg.blade_ahead * math.cos(yaw), y + cfg.blade_ahead * math.sin(yaw))
        for a in areas:
            over = max(over, 0.5 * cfg.mower_width - Polygon(a).distance(q))
    return over


@pytest.mark.parametrize('start,goal,x', [((2.0, 0.24, 0.0), (8.0, 0.24, 0.0), 5.0), ((8.0, 0.3, math.pi),
                                                                                   (2.0, 0.3, math.pi), 5.0),
                                          ((2.0, 0.6, 0.0), (8.0, 0.6, 0.0), 4.0)])
def test_blade_on_kept_off_the_navigation_areas(start, goal, x):
    """Round an object with the blade on: never over the navigation area beside the lawn (Vollpruefung 4, pl02 F1), which
    it is without blade_off where the object leaves room by the edge only."""
    cfg = dataclasses.replace(CFG, **BLADE)
    seen = [circle(x, 1.05, 0.35)]
    kw = dict(temporary=seen, turn_off=True, max_outside=0.3)
    got = plan_transit(start, goal, [OBLONG], [], cfg, blade_off=[SIDE], **kw)
    assert reach_over(cfg, start, got.poses, [SIDE]) <= 0.004
    assert math.hypot(got.poses[-1].x - goal[0], got.poses[-1].y - goal[1]) < 1e-6


def test_blade_on_onto_the_loop_beside_a_path():
    """Back onto the loop the blade cuts right along the path's line on, round an object on it: the blade on its line
    first, the centre drawn in behind it (easing._drawn), never past it."""
    cfg = dataclasses.replace(CFG, **BLADE)
    side = 0.5 * cfg.mower_width
    start, goal = (2.0, side, 0.0), (8.0, side, 0.0)
    seen = [circle(4.3, side, 0.4)]
    got = plan_transit(start, goal, [OBLONG], [], cfg, blade_off=[SIDE], temporary=seen, turn_off=True, max_outside=0.3)
    assert reach_over(cfg, start, got.poses, [SIDE]) <= 0.004 and any('eased onto' in w for w in got.warnings)
    assert math.hypot(got.poses[-1].x - goal[0], got.poses[-1].y - goal[1]) < 1e-6


@pytest.mark.parametrize('ahead', [0.17, 0.23, 0.31])
def test_eased_with_the_blade_on_its_line(ahead):
    """easing.eased onto a loop with the blade ahead: the blade never past the loop's line, which it is on most
    ways without."""
    lawn, at = [(0.0, 0.0), (12.0, 0.0), (12.0, 8.0), (0.0, 8.0)], Pose2D(8.0, 0.14, 0.0)

    def past(ways):
        return [max(at.y - p.y - ahead * math.sin(p.yaw) for p in w) for w in ways]
    ways = list(easing.eased(at, True, [lawn], [], 0.1, ahead))
    assert len(ways) >= 20 and max(past(ways)) <= easing.BLADE_PAST + 1e-3
    assert max(past(easing.eased(at, True, [lawn], [], 0.1))) > 0.005
    for w in ways:
        assert w[-1] == at and all(angle_diff(a.yaw, b.yaw) <= easing.LEAD_TURN for a, b in zip(w, w[1:]))
    assert list(easing.eased(at, False, [lawn], [], 0.1, ahead)) == list(easing.eased(at, False, [lawn], [], 0.1))


def test_blade_on_no_way():
    """Only by reaching over the path: no way with the blade on (the robot goes with it off), one without."""
    cfg = dataclasses.replace(CFG, **BLADE)
    strip = [(0.0, 0.0), (10.0, 0.0), (10.0, 0.9), (0.0, 0.9)]
    seen = [[(4.8, 0.4), (5.2, 0.4), (5.2, 0.9), (4.8, 0.9)]]
    start, goal, kw = (2.0, 0.45, 0.0), (8.0, 0.45, 0.0), dict(temporary=seen, turn_off=True, max_outside=0.3)
    free = plan_transit(start, goal, [strip], [], cfg, **kw)
    assert reach_over(cfg, start, free.poses, [SIDE]) > 0.004
    with pytest.raises(PlanningError) as e:
        plan_transit(start, goal, [strip], [], cfg, blade_off=[SIDE], **kw)
    assert e.value.word in ('', 'NO_WAY', 'START_OUTSIDE') and 'blade' in str(e.value)


def test_blade_on_over_already():
    """A start a bit over the area already (the mower off the loop it mows along it): it stays that deep near there at
    most, off it further on; more than START_DEPTH: none."""
    cfg = dataclasses.replace(CFG, **BLADE)
    start, goal = (2.0, 0.16, 0.0), (8.0, 0.5, 0.0)
    got = plan_transit(start, goal, [OBLONG], [], cfg, blade_off=[SIDE], max_outside=0.3)
    assert reach_over(cfg, start, got.poses, [SIDE]) <= 0.03 + 0.004
    far = [p for p in got.poses if math.hypot(p.x - start[0], p.y - start[1]) > 1.3]
    assert reach_over(cfg, (far[0].x, far[0].y, far[0].yaw), far, [SIDE]) <= 0.004
    with pytest.raises(PlanningError, match='at the start already'):
        plan_transit((2.0, 0.12, 0.0), goal, [OBLONG], [], cfg, blade_off=[SIDE], max_outside=0.3)


def test_blade_off_areas_covered_by_the_lawn():
    """What the lawn covers of an area doesn't count, nothing left: the same way as without."""
    cfg = dataclasses.replace(CFG, **BLADE)
    inside = [(4.0, 2.0), (6.0, 2.0), (6.0, 3.0), (4.0, 3.0)]
    a, b = (plan_transit((2.0, 2.5, 0.0), (8.0, 2.5, 0.0), [OBLONG], [], cfg, **kw)
            for kw in ({}, {'blade_off': [inside]}))
    assert a.poses == b.poses


@pytest.mark.parametrize('kind', ['hard', 'centre', 'wall'])
@pytest.mark.parametrize('heading', [True, False])
def test_goal_not_into_what_is_drawn(kind, heading):
    """A goal with the nose in an obstacle drawn: refused past SEEN_GOAL as for a temporary obstacle (Vollpruefung 4,
    pl02 F2), a thin wall too."""
    front = max(x for x, _ in CFG.body_outline)
    side = max(abs(y) for _, y in CFG.body_outline)
    wall = [(7.0, 1.0), (7.06 if kind == 'wall' else 9.0, 1.0), (7.06 if kind == 'wall' else 9.0, 5.0), (7.0, 5.0)]
    line = 7.0 + (side if kind == 'centre' else 0.0)
    bodies = ((wall, 'centre' if kind == 'centre' else 'hard'),)

    def go(deep):
        goal = (line - front + deep, 3.0) + ((0.0,) if heading else ())
        return plan_transit((2.0, 3.0, 0.0), goal, [OBLONG], [wall], CFG, bodies=bodies, max_outside=0.3)
    if heading:
        assert go(0.02).goal_outside > 0
        with pytest.raises(PlanningError) as e:
            go(0.15)
        assert e.value.word == 'GOAL_OUTSIDE'
        return
    try:
        poses = go(0.15).poses
    except PlanningError as e:
        assert e.word in ('GOAL_OUTSIDE', '')
        return
    body = Footprint(Polygon(OBLONG), CFG.body_outline).body(poses[-1].x, poses[-1].y, poses[-1].yaw)
    assert transit_route._barred_depth(Polygon(wall), body) <= side + 0.031


@pytest.mark.parametrize('bodies', [(), ((OBLONG, 'hard'),)])
@pytest.mark.parametrize('edges', ['recorded', 'hard'])
def test_goal_past_an_edge_as_before(edges, bodies):
    """Where the way to the dock ends the body may reach past the lawn's edge, a hard one too (one hard area makes them
    all hard for the way home): there max_outside goes on counting alone."""
    front = max(x for x, _ in CFG.body_outline)
    cfg = dataclasses.replace(CFG, edges=edges)
    got = plan_transit((2.0, 3.0, 0.0), (10.0 - front + 0.2, 3.0, 0.0), [OBLONG], [], cfg, bodies=bodies,
                       max_outside=0.3)
    assert got.goal_outside > 0


@pytest.mark.parametrize('rounds', [1, 1.5, 2])
@pytest.mark.parametrize('temporary', [False, True])
def test_obstacle_gone_round_twice(rounds, temporary):
    """An obstacle whose line goes round it more than once is one all the same: the way goes round, not through."""
    n = int(16 * rounds)
    ring = [(5.0 + 0.8 * math.cos(k * math.pi / 8), 3.0 + 0.8 * math.sin(k * math.pi / 8)) for k in range(n)]
    kw = dict(temporary=[ring]) if temporary else {}
    got = plan_transit((2.0, 3.0, 0.0), (8.0, 3.0, 0.0), [OBLONG], [] if temporary else [ring], CFG, **kw)
    assert min(Point(p.x, p.y).distance(Point(5.0, 3.0)) for p in got.poses) > 0.75
