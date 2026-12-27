"""Tests of the planner without ROS (python3 -m pytest test/ in the package folder, shapely is enough)."""

import dataclasses
import itertools
import math
import os
import random
import struct
import subprocess
import sys
import threading
import time
import types
from typing import Dict, List

import pytest
from shapely import affinity
from shapely.geometry import LineString, MultiLineString, MultiPoint, Point, Polygon
from shapely.ops import nearest_points, substring, unary_union
from shapely.prepared import prep

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from mowbite_planner import (PlannerConfig, PlanningError, Pose2D, bodyfit, config, footprint, handover,  # noqa: E402
                             native, normalize_angle, plan_coverage, planner, quaternion_to_yaw, rounds, space,
                             swept_area, transit, yaw_to_quaternion)
from mowbite_planner.maneuvers import (CORNER_ANGLE, MAX_ARC_STEP, arc_towards, bulb_turn, connect,  # noqa: E402
                                       drive_polyline, dubins, join, omega, path_length, plan_turn, same_position,
                                       sample_arc, sample_straight, u_turn)
from mowbite_planner.mathutil import angle_diff  # noqa: E402
from mowbite_planner.bodyfit import (FIELD_ARC, FIT_LATER, FIT_PLACE, FIT_REACH, FIT_ROUND, FIT_SPOTS,  # noqa: E402
                                     FIT_START, FIT_TRIES, TURN_AHEAD)
from mowbite_planner.config import (LANE, LOOP_ROUND_TRIES, PERIMETER, SMOOTH_RADII, SPIN_LIMIT, TRANSIT,  # noqa: E402
                                    TRACK, TURN, ZERO_TURN, Lane, NothingLeft, PathSegment)
from mowbite_planner.angles import angle_in_range, longest_edge_angle  # noqa: E402
from mowbite_planner.drive import BODY_OUT, _arcs, _spins, margins, on_spot, turning  # noqa: E402
from mowbite_planner.export import plan_pieces  # noqa: E402
from mowbite_planner import export, lead as leadin, spacing  # noqa: E402
from mowbite_planner.lanes import _lane_cost, scan_lanes, split_cells  # noqa: E402
from mowbite_planner.planner import _plan_coverage, plan_footprint  # noqa: E402
from mowbite_planner.progress import Stopped, stoppable  # noqa: E402
from mowbite_planner import pool  # noqa: E402
from mowbite_planner.assemble import LaneKit, _drive_way  # noqa: E402
from mowbite_planner.stripes import Run, Way  # noqa: E402
from mowbite_planner.objective import Cost, counted  # noqa: E402
from mowbite_planner.order import best_order  # noqa: E402
from mowbite_planner.rings import _Route  # noqa: E402
from mowbite_planner.levels import RING_EPS  # noqa: E402
from mowbite_planner.space import _rows  # noqa: E402
from mowbite_planner.swaths import Swath, body_ends  # noqa: E402
from mowbite_planner.footprint import Footprint  # noqa: E402
from mowbite_planner.geometry import polygons, union  # noqa: E402
from mowbite_planner import geometry, rounds  # noqa: E402
from mowbite_planner.report import LEFT_SHOWN, check_plan, drive_time, track_mowed  # noqa: E402
from mowbite_planner.sweep import blade, left_more  # noqa: E402
from mowbite_planner.transit import TransitPlanner  # noqa: E402
from planrules import check_invariants  # noqa: E402

DEG = math.pi / 180.0


def circle(cx, cy, r, n=24):
    return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


GARDEN = [(0, 0), (22, 0), (24, 9), (13, 9), (13, 16), (0, 16)]
# what every plan without the mower's size warns of
NO_BODY = ['no body check: no mower size set (robot_width, robot_front and robot_rear, or robot_outline)']
TREE = circle(5, 6, 0.9, 16)
BED = rect(15, 2.5, 19, 5)


def coverage(plan, cfg):
    return swept_area(plan, cfg.mower_width).intersection(plan.free_space).area / plan.free_space.area


# quaternion ------------------------------------------------------------------------------------------------


@pytest.mark.parametrize('yaw', [0.0, 0.3, math.pi / 2, math.pi, -math.pi, -2.5, 3 * math.pi, -7.0, 1e-12])
def test_quaternion_round_trip(yaw):
    x, y, z, w = yaw_to_quaternion(yaw)
    assert x == 0.0 and y == 0.0
    assert math.isclose(x * x + y * y + z * z + w * w, 1.0, abs_tol=1e-12)
    assert w >= 0.0
    assert angle_diff(quaternion_to_yaw(x, y, z, w), yaw) < 1e-9


def test_quaternion_values():
    assert yaw_to_quaternion(0.0) == (0.0, 0.0, 0.0, 1.0)
    _, _, z, w = yaw_to_quaternion(math.pi / 2)
    assert math.isclose(z, math.sqrt(0.5)) and math.isclose(w, math.sqrt(0.5))
    # pi and -pi are the same heading and give the same quaternion
    assert yaw_to_quaternion(math.pi) == yaw_to_quaternion(-math.pi)


def test_normalize_angle():
    assert normalize_angle(math.pi) == math.pi
    assert normalize_angle(-math.pi) == math.pi
    assert math.isclose(normalize_angle(3 * math.pi / 2), -math.pi / 2)
    assert math.isclose(normalize_angle(-3 * math.pi / 2), math.pi / 2)
    assert normalize_angle(0.0) == 0.0


# turns -----------------------------------------------------------------------------------------------------


def radii_of(poses):
    """Radius of the circle through every 3 neighbouring points (inf on straight bits)."""
    out = []
    for a, b, c in zip(poses, poses[1:], poses[2:]):
        ab, bc, ca = (math.hypot(b.x - a.x, b.y - a.y), math.hypot(c.x - b.x, c.y - b.y),
                      math.hypot(a.x - c.x, a.y - c.y))
        area2 = abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x))
        out.append(math.inf if area2 < 1e-12 else ab * bc * ca / (2 * area2))
    return out


def ends(m):
    first, last = m.pieces[0].poses[0], m.pieces[-1].poses[-1]
    return first, last


@pytest.mark.parametrize('dx', [0.0, 0.4, -0.4])
def test_u_turn_geometry(dx):
    m = u_turn(0.6, dx, 0.25, 0.05)
    first, last = ends(m)
    assert (first.x, first.y, first.yaw) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    assert (last.x, last.y) == pytest.approx((dx, 0.6), abs=1e-9)
    assert angle_diff(last.yaw, math.pi) < 1e-9
    assert all(r >= 0.25 - 1e-6 for r in radii_of(m.pieces[0].poses))
    assert u_turn(0.4, 0.0, 0.25, 0.05) is None  # lanes closer than two radii


@pytest.mark.parametrize('d', [0.05, 0.187, 0.3, 0.49])
def test_bulb_turn_geometry(d):
    m = bulb_turn(d, 0.0, 0.25, 0.05)
    first, last = ends(m)
    assert (last.x, last.y) == pytest.approx((0.0, d), abs=1e-9)
    assert angle_diff(last.yaw, math.pi) < 1e-9
    assert len(m.pieces) == 1
    poses = m.pieces[0].poses
    assert all(r >= 0.25 - 1e-6 for r in radii_of(poses))
    for a, b in zip(poses, poses[1:]):  # tangent continuous: never more than one arc step at once
        assert angle_diff(a.yaw, b.yaw) <= 10 * DEG + 1e-9


def headland(depth):
    """fits() of a lane end at x = 0 with `depth` of room behind it."""
    space = prep(Polygon(rect(-10, -10, depth, 10)).buffer(1e-6))
    return lambda pts: space.covers(LineString(pts) if len(pts) > 1 else Point(pts[0]))


def test_turn_choice_by_room():
    exit_pose = Pose2D(0.0, 0.0, 0.0)
    entry = (0.0, 0.187)
    # plenty of room: full radius
    assert plan_turn(exit_pose, entry, 0.25, 0.05, headland(5.0)).name == 'bulb'
    # one radius of room: a smaller bulb
    m = plan_turn(exit_pose, entry, 0.25, 0.05, headland(0.26))
    assert m.name == 'bulb' and m.radius < 0.25
    # hardly any room: half circle, then turning on the spot
    assert plan_turn(exit_pose, entry, 0.25, 0.05, headland(0.1)).name == 'u_turn'
    assert plan_turn(exit_pose, entry, 0.25, 0.05, headland(0.01)).name == 'pivot'
    # lanes far apart: a plain U-turn
    assert plan_turn(exit_pose, (0.0, 0.6), 0.25, 0.05, headland(0.3)).name == 'u_turn'


def test_turn_to_the_right_and_rotated():
    # lane heading 120 deg, next lane to its right
    h = 120 * DEG
    exit_pose = Pose2D(3.0, 1.0, h)
    entry = (3.0 + 0.187 * math.sin(h), 1.0 - 0.187 * math.cos(h))
    m = plan_turn(exit_pose, entry, 0.25, 0.05, lambda pts: True)
    last = m.pieces[-1].poses[-1]
    assert (last.x, last.y) == pytest.approx(entry)
    assert angle_diff(last.yaw, h + math.pi) < 1e-9


def test_drive_polyline_rounds_corners_that_fit():
    pts = [(0, 0), (2, 0), (2, 2)]
    sharp = drive_polyline(pts, 0.1)
    assert any(abs(p.x - 2) < 1e-9 and abs(p.y) < 1e-9 for p in sharp)
    # the corner pose already faces the next segment
    corner = next(p for p in sharp if abs(p.x - 2) < 1e-9 and abs(p.y) < 1e-9)
    assert angle_diff(corner.yaw, math.pi / 2) < 1e-9
    rounded = drive_polyline(pts, 0.1, 0.5, lambda p: True)
    assert min(math.hypot(p.x - 2, p.y) for p in rounded) > 0.1
    assert all(math.hypot(b.x - a.x, b.y - a.y) > 1e-7 for a, b in zip(rounded, rounded[1:]))


# lanes -----------------------------------------------------------------------------------------------------


def test_scan_lanes_spacing_never_exceeds_the_lane_spacing():
    rows = scan_lanes(Polygon(rect(0, 0, 10, 3)), 0.0, 0.187, 0.1)
    ys = [r[0].y for r in rows]
    assert ys[0] == pytest.approx(0.0, abs=1e-3) and ys[-1] == pytest.approx(3.0, abs=1e-3)
    assert max(b - a for a, b in zip(ys, ys[1:])) <= 0.187 + 1e-9
    assert all(len(r) == 1 and r[0].x0 == pytest.approx(0) and r[0].x1 == pytest.approx(10) for r in rows)


def test_cells_split_around_an_obstacle():
    region = Polygon(rect(0, 0, 10, 10), [rect(4, 4, 6, 6)])
    cells = split_cells(scan_lanes(region, 0.0, 0.5, 0.1))
    assert len(cells) == 4  # below, left, right, above
    for cell in cells:
        assert [lane.row for lane in cell] == list(range(cell[0].row, cell[0].row + len(cell)))


# whole plans -----------------------------------------------------------------------------------------------


def test_rectangle():
    cfg = PlannerConfig()
    plan = plan_coverage(rect(0, 0, 10, 6), [], cfg)
    check_invariants(plan, cfg)
    assert plan.angle == pytest.approx(0.0)  # along the long edge
    assert coverage(plan, cfg) > 0.997
    assert plan.stats['perimeter_loops'] == 2
    assert plan.stats['turns_pivot'] == 0 and plan.stats['turns_fallback'] == 0
    assert plan.warnings == NO_BODY
    # the first loop runs half a mower width inside the outline
    first = plan.perimeter_loops[0]
    assert min(min(p[0], p[1], 10 - p[0], 6 - p[1]) for p in first) == pytest.approx(0.11, abs=1e-6)


def test_lane_angle_follows_the_longest_edge():
    a = 30 * DEG
    c, s = math.cos(a), math.sin(a)
    boundary = [(x * c - y * s + 5, x * s + y * c - 3) for x, y in rect(0, 0, 12, 5)]
    cfg = PlannerConfig()
    plan = plan_coverage(boundary, [], cfg)
    assert plan.angle == pytest.approx(a)
    check_invariants(plan, cfg)
    assert coverage(plan, cfg) > 0.995
    # a fixed angle and an offset win
    assert plan_coverage(boundary, [], PlannerConfig(angle=0.2)).angle == pytest.approx(0.2)
    assert plan_coverage(boundary, [], PlannerConfig(angle_offset=-0.1)).angle == pytest.approx(a - 0.1)
    assert plan_coverage(boundary, [], PlannerConfig(angle=-0.5)).angle == pytest.approx(math.pi - 0.5)


def test_garden_with_obstacles():
    cfg = PlannerConfig()
    plan = plan_coverage(GARDEN, [TREE, BED], cfg)
    check_invariants(plan, cfg, [TREE, BED])
    assert coverage(plan, cfg) > 0.995
    assert plan.stats['cells'] > 3
    assert plan.stats['transit_length'] > 0
    assert plan.stats['turns_fallback'] == 0
    assert plan.warnings == NO_BODY
    # 2 loops along the outline, 2 around each obstacle
    assert plan.stats['perimeter_loops'] == 6
    # the lanes come after all loops
    kinds = [s.kind for s in plan.segments]
    assert max(i for i, k in enumerate(kinds) if k == 'perimeter') < kinds.index('lane')


@pytest.mark.parametrize('kw', [
    dict(),
    dict(lane_order='skip'),
    dict(perimeter_passes=0),
    dict(perimeter_passes=1, turn_radius=0.4),
    dict(perimeter_passes=4, perimeter_offset=0.0, mower_width=0.18, overlap=0.28),
    dict(waypoint_spacing=0.0),
    dict(perimeter_corner_radius=0.0, transit_clearance=0.0),
    dict(angle_strategy='min_width'),
    dict(overlap=0.0, mower_width=0.5),
])
def test_garden_variants(kw):
    cfg = PlannerConfig(**kw)
    plan = plan_coverage(GARDEN, [TREE, BED], cfg)
    check_invariants(plan, cfg, [TREE, BED])
    assert coverage(plan, cfg) > 0.99


@pytest.mark.parametrize('base, obstacles', [
    (dict(perimeter_passes=3), [TREE, BED]),
    (dict(perimeter_passes=3, narrow_parts='loops'), [TREE, BED]),
    (dict(perimeter_passes=2), [rect(1.0, 6, 3, 8), BED]),  # (an island by the edge: its loops run into the outline's)
])
def test_obstacle_passes(base, obstacles):
    """obstacle_passes: the islands get that many loops, the outline perimeter_passes as ever; -1 (the default) as many
    as the outline, the plan as without. With none the lanes go up to the islands (their turns leave a little there),
    with fewer or more nothing more stays than with as many. Not for fill_pattern concentric."""
    def plan(**kw):
        cfg = PlannerConfig(**dict(base, **kw))
        got = plan_coverage(GARDEN, obstacles, cfg, start=(1, 1, 0.0), end=(1, 1))
        check_invariants(got, cfg, obstacles)
        loops = [o['kind'] for o in got.origins.values() if str(o.get('parent', '')).startswith('level-')]
        return got, cfg, loops.count('outline'), loops.count('obstacle')

    same, cfg, outline, islands = plan()
    count = base['perimeter_passes']
    assert (outline, islands) == (count, 2 * count)
    assert plan(obstacle_passes=count)[0].poses == same.poses
    for n in (1, 2, 5):
        got, cfg, outline, islands = plan(obstacle_passes=n)
        assert (outline, islands) == (count, 2 * n)
        assert coverage(got, cfg) > 0.9995 and check_plan(got)['hard'] == []
    none, cfg, outline, islands = plan(obstacle_passes=0)
    assert (outline, islands) == (count, 0) and 0.995 < coverage(none, cfg) < coverage(same, cfg)
    assert none.stats['path_length'] < same.stats['path_length']
    rings = plan(fill_pattern='concentric')[0]
    assert plan(fill_pattern='concentric', obstacle_passes=1)[0].poses == rings.poses
    for bad in (-2, 256, 1.5, True):
        with pytest.raises(PlanningError, match='obstacle_passes'):
            PlannerConfig(obstacle_passes=bad).validate()


def test_obstacle_passes_without_islands_with_the_body():
    """With the body checked and no island obstacle_passes changes nothing: the lanes stay inside the outline's loops
    (body_levels' level k has the edge's min(k, count) loops and each island's own; with 0 they ran up to the first)."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, perimeter_passes=3))
    same = plan_coverage(GARDEN, [], cfg, start=(1, 1, 0.0), end=(1, 1))
    for n in (0, 2):
        got = plan_coverage(GARDEN, [], dataclasses.replace(cfg, obstacle_passes=n), start=(1, 1, 0.0), end=(1, 1))
        assert got.poses == same.poses


def test_skip_order_turns_forwards_with_the_full_radius():
    cfg = PlannerConfig(lane_order='skip', perimeter_passes=3)
    plan = plan_coverage(rect(0, 0, 12, 8), [], cfg)
    check_invariants(plan, cfg)
    assert coverage(plan, cfg) > 0.997
    assert plan.stats['turns_u_turn'] == plan.stats['lanes'] - 1
    for s in plan.segments:
        if s.kind == TURN:
            assert all(r >= cfg.turn_radius - 1e-6 for r in radii_of(plan.poses[s.start:s.end + 1]))
    # every lane exactly once
    ys = sorted(round(a[1], 6) for a, _ in plan.lanes)
    assert len(ys) == len(set(ys))


def test_deterministic():
    cfg = PlannerConfig()
    a = plan_coverage(GARDEN, [TREE, BED], cfg)
    b = plan_coverage(list(GARDEN), [list(TREE), list(BED)], cfg)
    assert a.poses == b.poses


def test_start_pose_picks_the_closest_loop_entry():
    cfg = PlannerConfig()
    plan = plan_coverage(rect(0, 0, 10, 6), [], cfg, start=(10.5, 3.0, math.pi))
    first = plan.poses[0]
    assert first.x == pytest.approx(10 - 0.11) and first.y == pytest.approx(3.0, abs=0.35)


def test_obstacles_over_the_edge_or_outside():
    cfg = PlannerConfig()
    over = rect(8, 2, 12, 4)
    outside = rect(20, 20, 22, 22)
    plan = plan_coverage(rect(0, 0, 10, 6), [over, outside], cfg)
    check_invariants(plan, cfg, [over, outside])
    assert coverage(plan, cfg) > 0.99


def test_no_way_over_keep_out_areas():
    """The way around the wall through the other lawn, but not over an inactive area or one not to mow in it: the
    centre keeps off it like off an obstacle, nor does the body reach in further than when it was recorded (half its
    width or its reach turning at a corner, obstacle_margin less, away from the wall's own edge). (The places the path
    leaves out at the outline's corners don't make parts of the area.)"""
    wall = rect(4.9, -1, 5.1, 7)
    keep = rect(3, 6.5, 7, 8)  # across the lawn's near half
    cfg = PlannerConfig(**dict(MOWER, **NX60I))
    free = plan_coverage(rect(0, 0, 10, 6), [wall], cfg, drivable=[rect(1, 4, 9, 11)])
    assert not any('parts' in w for w in free.warnings) and any(6.5 < p.y < 8 and 3 < p.x < 7 for p in free.poses)
    plan = plan_coverage(rect(0, 0, 10, 6), [wall], cfg, drivable=[rect(1, 4, 9, 11)], keep_out=[keep])
    check_invariants(plan, cfg, [wall])
    assert not any('parts' in w for w in plan.warnings) and max(p.y for p in plan.poses) > 8.0  # round it, further out
    away = Polygon(keep).buffer(cfg.centre_offset - 1e-6)
    assert not any(away.contains(Point(p.x, p.y)) for p in plan.poses)
    reach = math.hypot(0.5 * cfg.robot_width, cfg.robot_front)  # (turning at its corners)
    deep = Polygon(keep).buffer(cfg.obstacle_margin - reach, join_style=2).difference(Polygon(wall).buffer(0.5))
    assert plan.body_space.intersection(deep).area < 1e-6


@pytest.mark.parametrize('offset', [-1.0, -0.2])
def test_no_further_out_than_the_outline_without_the_body(offset):
    """A negative perimeter_offset without the mower's size set: the centre no further out than the outline (where it
    drove recording), the first loop on it, said in the warnings; one not past it as asked, nothing said."""
    lawn = rect(0, 0, 10, 6)
    cfg = PlannerConfig(**dict(MOWER, perimeter_offset=offset))
    plan = plan_coverage(lawn, [], cfg, start=(1, 1, 0.0))
    assert all(Polygon(lawn).buffer(1e-6).covers(Point(p.x, p.y)) for p in plan.poses)
    assert min(Polygon(lawn).exterior.distance(Point(p.x, p.y)) for p in plan.poses) < 0.01
    assert f'perimeter_offset {offset:.2f}: the first loop with the mower\'s centre on the outline, no further out' in \
        plan.warnings
    inside = plan_coverage(lawn, [], cfg.with_overrides({'perimeter_offset': 0.0}), start=(1, 1, 0.0))
    assert not [w for w in inside.warnings if w.startswith('perimeter_offset')]
    assert inside.poses == plan.poses


def test_keep_out_areas_without_the_body():
    """Without the mower's size set an area to keep out of in the lawn is left out too: the centre keeps centre_offset
    off its line as off an obstacle's, nothing goes over it."""
    keep = rect(4, 2, 6, 4)
    cfg = PlannerConfig(**MOWER)
    assert not cfg.body
    plan = plan_coverage(rect(0, 0, 10, 6), [], cfg, start=(1, 1, 0.0), keep_out=[keep])
    away = Polygon(keep).buffer(cfg.centre_offset - 1e-6)
    assert not any(away.contains(Point(p.x, p.y)) for p in plan.poses)
    assert plan.robot_space.intersection(Polygon(keep)).area < 1e-9


def test_keep_out_areas_like_obstacles():
    """An area to keep out of reaching into the lawn is recorded like an obstacle: the loops go round it obstacle_margin
    off its line (and simplify_tolerance), the body keeps that far off its real edge (half its width inside the line).
    With hard edges its line is a wall: the loops keep half the body's width further off, the body keeps the margins
    off the lines themselves."""
    keep = rect(4, 4, 6, 9)  # the next lawn, not to mow, 2 m into this one
    cfg = PlannerConfig(**dict(MOWER, **NX60I))
    plan = plan_coverage(rect(0, 0, 10, 6), [], cfg, start=(1, 1, 0.0), keep_out=[keep])
    check_invariants(plan, cfg, [keep])
    assert check_plan(plan)['body_out'] == []
    line = Polygon(keep).exterior
    loops = [p for s in plan.segments if s.kind == PERIMETER for p in plan.poses[s.start:s.end + 1]]
    # (round its corners into the lawn RING_EPS closer at most, levels.body_levels)
    near, off = min(line.distance(Point(p.x, p.y)) for p in loops), cfg.obstacle_margin + cfg.simplify_tolerance
    assert off - RING_EPS - 1e-3 <= near <= off + 0.01
    assert outside_rooms(plan, cfg, [rect(0, 0, 10, 6)], [keep], [cfg.obstacle_margin]) == []
    hard_cfg = dataclasses.replace(cfg, edges='hard')
    hard = plan_coverage(rect(0, 0, 10, 6), [], hard_cfg, start=(1, 1, 0.0), keep_out=[keep])
    check_invariants(hard, hard_cfg, [keep])
    assert check_plan(hard)['body_out'] == [] and hard_cfg.wall_half == pytest.approx(0.5 * cfg.robot_width)
    loops = [p for s in hard.segments if s.kind == PERIMETER for p in hard.poses[s.start:s.end + 1]]
    near, off = min(line.distance(Point(p.x, p.y)) for p in loops), off + hard_cfg.wall_half
    assert off - RING_EPS - 1e-3 <= near <= off + 0.01
    walls = Polygon(rect(0, 0, 10, 6)).buffer(-cfg.edge_margin + 1e-6).difference(
        Polygon(keep).buffer(cfg.obstacle_margin - 1e-6))
    assert outside_room(hard, walls) == []


@pytest.mark.parametrize('corridor', [False, True])
def test_obstacle_wall_splits_the_area(corridor):
    cfg = PlannerConfig()
    wall = rect(4.9, -1, 5.1, 7)
    # a drivable area (a path, another lawn) around the end of the wall joins the two halves
    drivable = [rect(1, 4, 9, 9)] if corridor else []
    plan = plan_coverage(rect(0, 0, 10, 6), [wall], cfg, drivable=drivable)
    check_invariants(plan, cfg, [wall])
    # both halves are mowed
    assert coverage(plan, cfg) > 0.99
    if corridor:
        assert plan.warnings == NO_BODY
        assert plan.section_starts == [0]
        assert max(p.y for p in plan.poses) > 7.0  # around the wall
    else:
        # the other half can't be reached without crossing the wall: a section of its own
        assert len(plan.section_starts) == 2 and plan.warnings
        bounds = zip(plan.section_starts, plan.section_starts[1:] + [len(plan.poses)])
        sides = [{p.x < 5 for p in plan.poses[a:b]} for a, b in bounds]
        assert sides in ([{True}, {False}], [{False}, {True}])
    # never across the wall
    jumps = {s - 1 for s in plan.section_starts[1:]}
    for i, (a, b) in enumerate(zip(plan.poses, plan.poses[1:])):
        assert i in jumps or not LineString([(a.x, a.y), (b.x, b.y)]).intersects(Polygon(wall))


def test_closed_ring_and_clockwise_input():
    cfg = PlannerConfig()
    # without a start pose the outline's first point is where it starts looking, give both the same
    ccw = plan_coverage(rect(0, 0, 8, 5), [], cfg, start=(0, 0))
    cw = plan_coverage(rect(0, 0, 8, 5)[::-1] + [(0, 5)], [], cfg, start=(0, 0))
    assert cw.poses == ccw.poses


def test_figure_eight_boundary_is_planned_in_both_loops():
    cfg = PlannerConfig()
    plan = plan_coverage([(0, 0), (6, 4), (6, 0), (0, 4)], [], cfg)
    check_invariants(plan, cfg)
    assert plan.free_space.area == pytest.approx(12.0)
    assert len(plan.section_starts) == 2  # the loops touch in a point only
    assert coverage(plan, cfg) > 0.97  # both, the crossing's tips are too pointed for the blade


@pytest.mark.parametrize('boundary, obstacles, kw', [
    ([(0, 0), (1, 1)], [], {}),
    (rect(0, 0, 5, 5), [rect(-1, -1, 6, 6)], {}),
    (rect(0, 0, 0.2, 5), [], {}),
    (rect(0, 0, 5, 5), [], dict(overlap=1.0)),
    (rect(0, 0, 5, 5), [], dict(mower_width=0.0)),
    (rect(0, 0, 5, 5), [], dict(mower_width=float('nan'))),
    (rect(0, 0, 5, 5), [], dict(perimeter_passes=-2)),
    (rect(0, 0, 5, 5), [], dict(lane_order='spiral')),
    (rect(0, 0, 5, 5), [], dict(angle_strategy='random')),
    ([(0, 0), (1, 0), (float('inf'), 1)], [], {}),
    (rect(0, 0, 5, 5), [], dict(fill_pattern='spiral')),
    (rect(0, 0, 5, 5), [], dict(perimeter_order='middle')),
    (rect(0, 0, 5, 5), [], dict(perimeter_direction='left')),
    (rect(0, 0, 5, 5), [], dict(turn_types=('bulb', 'loop'))),
    (rect(0, 0, 5, 5), [], dict(angle_min=0.1)),
    (rect(0, 0, 5, 5), [], dict(angle_step=0.0)),
    (rect(0, 0, 5, 5), [], dict(angle_step=1e-4)),
])
def test_bad_input(boundary, obstacles, kw):
    with pytest.raises(PlanningError):
        plan_coverage(boundary, obstacles, PlannerConfig(**kw))


def test_transit_goes_around_an_obstacle():
    space = Polygon(rect(0, 0, 10, 10), [rect(3, 3, 7, 7)])
    tp = TransitPlanner(space, clearance=0.05)
    path = tp.path((1, 5), (9, 5))
    assert path is not None and len(path) == 4
    line = LineString(path)
    assert not line.intersects(Polygon(rect(3.01, 3.01, 6.99, 6.99)))
    assert line.length == pytest.approx(2 * math.hypot(2, 2) + 4, abs=0.2)
    assert tp.path((1, 5), (5, 5)) is None  # inside the obstacle


def test_big_garden_is_quick():
    boundary = [(0, 0), (40, 0), (42, 12), (35, 25), (20, 22), (5, 26), (-2, 12)]
    obstacles = [circle(10, 8, 1.2), circle(25, 15, 0.6), rect(30, 4, 34, 7), circle(12, 18, 2.0, 30)]
    cfg = PlannerConfig()
    plan = plan_coverage(boundary, obstacles, cfg)
    check_invariants(plan, cfg, obstacles)
    assert plan.stats['planning_time'] < 5.0
    assert coverage(plan, cfg) > 0.99


def random_polygon(rnd, cx, cy, r_min, r_max, n):
    angles = sorted(rnd.uniform(0, 2 * math.pi) for _ in range(n))
    return [(cx + rnd.uniform(r_min, r_max) * math.cos(a), cy + rnd.uniform(r_min, r_max) * math.sin(a))
            for a in angles]


@pytest.mark.parametrize('seed', range(30))
def test_random_gardens(seed):
    rnd = random.Random(seed)
    boundary = random_polygon(rnd, 0, 0, 3, 9, rnd.randint(4, 14))
    obstacles = [random_polygon(rnd, rnd.uniform(-4, 4), rnd.uniform(-4, 4), 0.2, 1.2, rnd.randint(3, 8))
                 for _ in range(rnd.randint(0, 4))]
    cfg = PlannerConfig(
        mower_width=rnd.choice([0.18, 0.22, 0.3]),
        overlap=rnd.choice([0.0, 0.15, 0.3]),
        perimeter_passes=rnd.choice([0, 1, 2, 3]),
        turn_radius=rnd.choice([0.0, 0.2, 0.3]),
        lane_order=rnd.choice(['snake', 'skip']),
        angle=rnd.choice([None, rnd.uniform(-3, 3)]),
    )
    try:
        plan = plan_coverage(boundary, obstacles, cfg)
    except PlanningError:
        return
    check_invariants(plan, cfg, obstacles)


@pytest.mark.parametrize('seed', range(40))
def test_random_gardens_with_obstacle_passes(seed):
    """Random gardens with islands, their loops of another number than the outline's (obstacle_passes), with and without
    the body checked, some with turn_radius_auto, some with split_zones: the plan keeps its invariants and mows about
    as much as with as many (but with none)."""
    rnd = random.Random(1000 + seed)
    boundary = random_polygon(rnd, 0, 0, 4, 9, rnd.randint(5, 14))
    obstacles = [random_polygon(rnd, rnd.uniform(-4, 4), rnd.uniform(-4, 4), 0.3, 1.2, rnd.randint(3, 8))
                 for _ in range(rnd.randint(1, 4))]
    base = dict(MOWER, **NX60I) if seed % 4 == 0 else dict(
        mower_width=rnd.choice([0.18, 0.22]), turn_radius=rnd.choice([0.2, 0.3]), lane_order=rnd.choice(['snake', 'skip']))
    base.update(perimeter_passes=rnd.choice([1, 2, 3]), narrow_parts=rnd.choice(['lanes', 'loops']))
    count = rnd.choice([0, 1, 2, 4])
    try:
        same = plan_coverage(boundary, obstacles, PlannerConfig(**base))
        cfg = PlannerConfig(**dict(base, obstacle_passes=count, turn_radius_auto=seed % 3 == 0,
                                   split_zones=seed % 2 == 1))
        plan = plan_coverage(boundary, obstacles, cfg)
    except PlanningError:
        return
    check_invariants(plan, cfg, obstacles)
    assert check_plan(plan)['body_out'] == []
    if count:
        assert coverage(plan, cfg) > coverage(same, cfg) - 0.01


# fill patterns ---------------------------------------------------------------------------------------------


def straight_lanes(plan):
    return [s for s in plan.segments if s.kind == LANE and s.maneuver != 'ring']


@pytest.mark.parametrize('boundary, obstacles', [(rect(0, 0, 10, 6), []), (GARDEN, [TREE, BED])])
def test_crosshatch(boundary, obstacles):
    cfg = PlannerConfig(fill_pattern='crosshatch')
    plan = plan_coverage(boundary, obstacles, cfg)
    check_invariants(plan, cfg, obstacles)
    assert len(plan.angles) == 2 and plan.angles[0] == plan.angle
    assert abs(plan.angles[1] - plan.angles[0]) == pytest.approx(math.pi / 2)
    assert coverage(plan, cfg) > 0.99
    assert plan.warnings == NO_BODY
    # lanes both ways, the second set after the first
    sets = [min(range(2), key=lambda k: angle_diff(2 * plan.poses[s.start].yaw, 2 * plan.angles[k]))
            for s in straight_lanes(plan)]
    assert sets == sorted(sets) and set(sets) == {0, 1}


@pytest.mark.parametrize('boundary, obstacles', [(rect(0, 0, 10, 6), []), (GARDEN, []), (GARDEN, [TREE, BED])])
def test_concentric(boundary, obstacles):
    cfg = PlannerConfig(fill_pattern='concentric')
    plan = plan_coverage(boundary, obstacles, cfg)
    # every pose inside robot_space (there are no drivable areas), lanes don't have to be straight
    check_invariants(plan, cfg, obstacles)
    assert not straight_lanes(plan) and not plan.lanes and plan.stats['lanes'] == 0
    assert any(s.maneuver == 'ring' for s in plan.segments)
    assert coverage(plan, cfg) > 0.99
    assert plan.warnings == NO_BODY


@pytest.mark.parametrize('boundary, obstacles', [(rect(0, 0, 10, 6), []), (GARDEN, [TREE, BED])])
def test_concentric_with_narrow_loops_in_one_go(boundary, obstacles):
    """concentric with narrow_parts loops: every loop is driven on the way round of the one next to it further out,
    a part in one go, no drives from loop to loop (but into that from the outermost; with the blade on, stats
    ring_ways), mowed as much."""
    cfg = PlannerConfig(fill_pattern='concentric', narrow_parts='loops')
    plan = plan_coverage(boundary, obstacles, cfg)
    check_invariants(plan, cfg, obstacles)
    apart = plan_coverage(boundary, obstacles, PlannerConfig(fill_pattern='concentric'))
    drives = [sum(1 for s in p.segments if s.kind == TRANSIT) + p.stats['ring_ways']['loops'] for p in (plan, apart)]
    assert drives[0] <= 1 + 2 * len(obstacles) and drives[0] < drives[1]
    assert plan.stats['path_length'] < apart.stats['path_length']
    assert coverage(plan, cfg) > 0.99 and plan.warnings == NO_BODY


# perimeter order and direction -----------------------------------------------------------------------------


@pytest.mark.parametrize('pattern', ['lanes', 'crosshatch', 'concentric'])
def test_perimeter_last_ends_at_the_dock(pattern):
    cfg = PlannerConfig(perimeter_order='last', fill_pattern=pattern)
    dock = (-0.3, 3.0)  # just outside the left edge
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=dock, end=dock)
    check_invariants(plan, cfg, [TREE, BED])
    kinds = [s.kind for s in plan.segments if s.kind != TRANSIT]
    if pattern == 'concentric':
        # each part is a spiral from the inside out, a ring is mowed before the loops further out next to it
        assert kinds[-2:] == [PERIMETER, PERIMETER]
    else:
        assert max(i for i, k in enumerate(kinds) if k == LANE) < kinds.index(PERIMETER)
    assert plan.stats['perimeter_loops'] == 6
    # the last loop is the outermost, it ends where it's closest to the dock
    last = plan.poses[-1]
    assert math.hypot(last.x - dock[0], last.y - dock[1]) == pytest.approx(0.3 + cfg.first_loop_offset, abs=0.02)


def signed_area(poses):
    return 0.5 * sum(a.x * b.y - b.x * a.y for a, b in zip(poses, poses[1:] + poses[:1]))


def loop_poses(plan, start, end):
    """A loop's poses (start to end of its segments) from the one its end comes back to: without the hop over to it
    from the loop before (the blade on, _ring_ways)."""
    last = plan.poses[end]
    return plan.poses[next(i for i in range(start, end + 1) if same_position(plan.poses[i], last)):end + 1]


@pytest.mark.parametrize('pattern', ['lanes', 'concentric'])
@pytest.mark.parametrize('direction', ['ccw', 'cw'])
def test_perimeter_direction(direction, pattern):
    cfg = PlannerConfig(perimeter_direction=direction, fill_pattern=pattern)
    plan = plan_coverage(GARDEN, [TREE, BED], cfg)
    check_invariants(plan, cfg, [TREE, BED])
    # every loop the same way round, around the obstacles too (and concentric's rings)
    loops: Dict[str, List[int]] = {}
    for s in plan.segments:
        if s.kind == PERIMETER or s.kind == LANE and s.maneuver == 'ring':
            span = loops.setdefault(s.source, [s.start, s.end])
            span[0], span[1] = min(span[0], s.start), max(span[1], s.end)
    assert len(loops) >= 6
    sign = 1 if direction == 'ccw' else -1
    for start, end in loops.values():
        assert sign * signed_area(loop_poses(plan, start, end)) > 0


def test_perimeter_direction_random():
    """random: the plan of ccw or cw (round the obstacles too), the same for the same count of finished_mows, another
    at random for another; over a few mows both. The count is a whole number."""
    ways = {d: plan_coverage(GARDEN, [TREE, BED], PlannerConfig(perimeter_direction=d)).poses for d in ('ccw', 'cw')}
    got = []
    for mows in range(4):
        cfg = PlannerConfig(perimeter_direction='random', finished_mows=mows)
        poses = plan_coverage(GARDEN, [TREE, BED], cfg).poses
        got.append(next(d for d, them in ways.items() if them == poses))
        if not mows:
            assert plan_coverage(GARDEN, [TREE, BED], cfg).poses == poses
    assert set(got) == {'ccw', 'cw'}
    for kw in (dict(finished_mows=-1), dict(finished_mows=0.5)):
        with pytest.raises(PlanningError, match='whole number'):
            PlannerConfig(**kw).validate()


@pytest.mark.parametrize('recorded', [1, -1], ids=['ccw', 'cw'])
def test_outermost_loop_the_way_recorded(recorded):
    """With the body set (perimeter_direction auto or random) the outermost loop along the outline goes the way the
    outline was recorded (the way its points go: the body only where it was then), the loops further in as ever
    (random: at random). ccw and cw: every loop that way. The rectangle (robot_width..., no outline) too (mkay 31.10.),
    without the body every loop as ever: the mower facing east by the southern edge, ccw."""
    def ways(plan):  # the way round of the loops along the outline (1 ccw, -1 cw), the outermost first
        got = []
        loops = [(o['level'], name) for name, o in plan.origins.items() if o['kind'] == 'outline']
        for _, name in sorted(loops):
            pts = [p for s in plan.segments if s.source == name and s.kind == PERIMETER
                   for p in plan.poses[s.start:s.end + 1]]
            if pts:
                got.append(1 if signed_area(pts) > 0 else -1)
        return got

    lawn, ends = rect(0, 0, 10, 6)[::recorded], dict(start=(1, 1, 0.0), end=(1, 1))
    cfg = PlannerConfig(**dict(MOWER, robot_outline=NX60, angle=0.0))
    plan = plan_coverage(lawn, [], cfg, **ends)
    check_invariants(plan, cfg)
    assert ways(plan)[0] == recorded and len(ways(plan)) == 4
    for mows, way in ((0, 1), (1, -1)):  # (random: 0 ccw, 1 cw)
        got = ways(plan_coverage(lawn, [], dataclasses.replace(cfg, perimeter_direction='random', finished_mows=mows),
                                 **ends))
        assert got[0] == recorded and set(got[1:]) == {way}
    assert set(ways(plan_coverage(lawn, [], dataclasses.replace(cfg, perimeter_direction='cw'), **ends))) == {-1}
    rectangle = dataclasses.replace(cfg, robot_outline=None, **NX60I)
    got = ways(plan_coverage(lawn, [], rectangle, **ends))
    assert got[0] == recorded and len(got) == 4
    no_body = dataclasses.replace(rectangle, robot_width=None, robot_front=None, robot_rear=None)
    assert set(ways(plan_coverage(lawn, [], no_body, **ends))) == {1}


# body and blade --------------------------------------------------------------------------------------------

FORWARD = dict(lane_order='skip', mower_width=0.18, overlap=1 - 0.13 / 0.18, perimeter_offset=0.0)


def blade_line(poses, off):
    return [(p.x - off * math.sin(p.yaw), p.y + off * math.cos(p.yaw)) for p in poses]


@pytest.mark.parametrize('off', [0.05, -0.05, 0.08])
@pytest.mark.parametrize('pattern', ['lanes', 'crosshatch'])
def test_blade_offset_covers_everything(off, pattern):
    """The centre runs blade_offset to the side of what the blade mows: all is still mowed, the loops go round
    with the blade on the outer side (the blade up to perimeter_offset, the centre that much further in)."""
    cfg = PlannerConfig(**dict(FORWARD, blade_offset=off, fill_pattern=pattern))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg, [TREE, BED])
    assert coverage(plan, cfg) > 0.9999
    # the centre keeps |off| from the outline and the obstacles, the blade's line of the outer loop runs on it
    outline = Polygon(GARDEN).exterior
    cloud = MultiPoint([(p.x, p.y) for p in plan.poses])
    assert outline.distance(cloud) == pytest.approx(abs(off), abs=2e-3)
    for o in (TREE, BED):
        assert Polygon(o).distance(cloud) >= abs(off) - cfg.simplify_tolerance - 2e-3
    loops = [s for s in plan.segments if s.kind == PERIMETER]
    outer = max(loops, key=lambda s: abs(signed_area(plan.poses[s.start:s.end + 1])))
    blade = blade_line(plan.poses[outer.start:outer.end + 1], off)
    near = sorted(outline.distance(Point(p)) for p in blade)
    assert near[int(0.9 * len(near))] < 0.005  # but where the corners are rounded
    # with the mowable side on the left the loops along the outline go ccw and the ones around an obstacle cw:
    # a blade on the left goes the other way round
    for s in loops:
        ring = Polygon([(p.x, p.y) for p in plan.poses[s.start:s.end + 1]]).buffer(0)
        around = any(ring.contains(Polygon(o).centroid) for o in (TREE, BED)) and ring.area < 20
        assert (signed_area(plan.poses[s.start:s.end + 1]) > 0) == ((off < 0) != around)


def test_blade_offset_keeps_lanes_a_spacing_apart():
    off = 0.06
    cfg = PlannerConfig(**dict(FORWARD, blade_offset=off, angle=0.0))
    plan = plan_coverage(rect(0, 0, 12, 8), [], cfg)
    check_invariants(plan, cfg)
    ys = sorted({round(y, 6) for s in plan.segments if s.kind == LANE
                 for y in [blade_line(plan.poses[s.start:s.start + 1], off)[0][1]]})
    gaps = [b - a for a, b in zip(ys, ys[1:])]
    assert max(gaps) <= cfg.lane_spacing + 1e-6 and min(gaps) > 0.5 * cfg.lane_spacing
    # every lane's centre off its blade line by the offset, to the right of the way it goes
    for s in plan.segments:
        if s.kind == LANE:
            p = plan.poses[s.start]
            assert any(abs(blade_line([p], off)[0][1] - y) < 1e-6 for y in ys)


def test_blade_offset_with_few_loops_warns():
    cfg = PlannerConfig(**dict(FORWARD, blade_offset=0.08, perimeter_passes=0, angle=0.0))
    plan = plan_coverage(rect(0, 0, 10, 6), [], cfg)
    check_invariants(plan, cfg)
    assert any('shortened' in w for w in plan.warnings)


@pytest.mark.parametrize('off', [0.0, 0.1])
def test_robot_width_keeps_the_body_inside(off):
    cfg = PlannerConfig(**dict(FORWARD, robot_width=0.4, blade_offset=off, edges='hard'))
    assert cfg.blade_loop_offset == pytest.approx(0.2 - off) and cfg.centre_offset == pytest.approx(0.2)
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg, [TREE, BED])
    cloud = MultiPoint([(p.x, p.y) for p in plan.poses])
    assert Polygon(GARDEN).exterior.distance(cloud) == pytest.approx(0.2, abs=2e-3)
    for o in (TREE, BED):
        assert Polygon(o).distance(cloud) >= 0.2 - cfg.simplify_tolerance - 2e-3
    # what the body keeps it from is left: a strip along the edges, less with the blade further out
    left = plan.free_space.difference(swept_area(plan, cfg.mower_width)).area
    edges = sum(Polygon(o).length for o in (GARDEN, TREE, BED))
    assert left == pytest.approx(edges * (0.2 - off - 0.09), rel=0.35)


@pytest.mark.parametrize('ahead', [0.17, -0.1])
def test_blade_ahead_mows_the_lanes_where_they_are(ahead):
    """The blade ahead of the centre (OpenMower's base_link): the lanes start and end that much earlier, the
    blade covers them where they are."""
    trees = [circle(4, 4, 0.4), circle(9, 10, 0.5)]
    obstacles = [TREE, BED] + trees
    kw = dict(FORWARD, overlap=1 - 0.14 / 0.18, perimeter_passes=4)
    plan = plan_coverage(GARDEN, obstacles, PlannerConfig(**dict(kw, blade_ahead=ahead, bend_max_gap=3.0)))
    cfg = plan.config
    check_invariants(plan, cfg, obstacles)
    assert coverage(plan, cfg) > 0.9999
    # every straight lane's blade runs on the rows of a plan without it (where the lanes end is up to the turns)
    plain = plan_coverage(GARDEN, obstacles, PlannerConfig(**dict(kw, bend_max_gap=3.0)))
    c, s_ = math.cos(plan.angle), math.sin(plan.angle)
    rows = {round(-p.x * s_ + p.y * c, 6) for t in plain.segments if t.kind == LANE and not t.maneuver
            for p in (plain.poses[t.start],)}
    lanes = [plan.poses[s.start] for s in plan.segments if s.kind == LANE and not s.maneuver]
    blade = [(p.x + ahead * math.cos(p.yaw), p.y + ahead * math.sin(p.yaw)) for p in lanes]
    assert lanes and all(round(-x * s_ + y * c, 6) in rows for x, y in blade)
    with pytest.raises(PlanningError, match='blade_ahead'):
        PlannerConfig(blade_ahead=2.0).validate()


@pytest.mark.parametrize('retired', [dict(bend_max_gap=3.0), dict(bend_max_gap=3.0, bend_max_offset=1.0),
                                     dict(lane_overlap_limit=True, lane_overlap_passes=1),
                                     dict(turn_radius_auto=True)])
def test_retired_settings_change_nothing(retired):
    """bend_max_gap, bend_max_offset, lane_overlap_limit and turn_radius_auto are taken and checked, and change
    nothing."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, perimeter_passes=3,
                               lane_overlap_passes=retired.get('lane_overlap_passes', 0)))
    plain = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    plan = plan_coverage(GARDEN, [TREE, BED], dataclasses.replace(cfg, **retired), start=(1, 1, 0.0), end=(1, 1))
    assert plan.poses == plain.poses
    with pytest.raises(PlanningError, match='lane_overlap_limit'):
        PlannerConfig(lane_overlap_limit=1).validate()
    with pytest.raises(PlanningError, match='turn_radius_auto'):
        PlannerConfig(turn_radius_auto=1).validate()


def test_robot_width_narrower_than_the_loop_changes_nothing():
    cfg = PlannerConfig(**FORWARD)
    plan = plan_coverage(GARDEN, [TREE, BED], cfg)
    narrow = plan_coverage(GARDEN, [TREE, BED], PlannerConfig(**dict(FORWARD, perimeter_offset=0.1, robot_width=0.1,
                                                                     edges='hard')))
    wider = plan_coverage(GARDEN, [TREE, BED], PlannerConfig(**dict(FORWARD, perimeter_offset=0.1)))
    assert [(p.x, p.y) for p in narrow.poses] == [(p.x, p.y) for p in wider.poses]
    assert plan.poses != wider.poses


def test_body_and_blade_settings_out_of_range():
    for kw, match in ((dict(robot_width=-0.1), 'robot_width'), (dict(blade_offset=1.5), 'blade_offset'),
                      (dict(blade_offset=math.nan), 'blade_offset'), (dict(robot_width=True), 'robot_width')):
        with pytest.raises(PlanningError, match=match):
            PlannerConfig(**kw).validate()
    assert PlannerConfig().with_overrides({'robot_width': None, 'blade_offset': 0}).blade_offset == 0.0
    for kw, match in ((dict(robot_front=-0.1), 'robot_front'), (dict(robot_rear=math.inf), 'robot_rear'),
                      (dict(edges='soft'), 'edges')):
        with pytest.raises(PlanningError, match=match):
            PlannerConfig(**kw).validate()
    assert PlannerConfig().with_overrides({'robot_front': 1}).robot_front == 1.0
    # a body without an area: refused, not a crash on the way
    for kw, match in ((dict(robot_width=0.0), 'robot_width must be > 0'),
                      (dict(robot_width=0.0, robot_front=0.4, robot_rear=0.1), 'robot_width must be > 0'),
                      (dict(robot_width=0.4, robot_front=0.0, robot_rear=0.0), r'robot_front \+ robot_rear'),
                      (dict(robot_front=0.0, robot_rear=0.0), r'robot_front \+ robot_rear must be > 0')):
        with pytest.raises(PlanningError, match=match):
            PlannerConfig(**kw).validate()
    PlannerConfig(robot_width=0.4, robot_front=0.0, robot_rear=0.1).validate()  # (base_link at its front)


# the body (robot_width, robot_front, robot_rear or robot_outline) ------------------------------------------

NX60I = dict(robot_width=0.40, robot_front=0.43, robot_rear=0.14)
BODY = PlannerConfig(**NX60I).body_outline  # (its corners)
MOWER = dict(FORWARD, mower_width=0.18, overlap=1 - 0.13 / 0.18, perimeter_offset=0.0, blade_ahead=0.17,
             perimeter_passes=4, lane_overlap_passes=1)


def rounded(width, front, rear, r=0.17):
    """The corners of the rectangle with its front corners rounded: arcs of r, a point every 10 degrees."""
    arc = [(front - r + r * math.cos(math.radians(a)), 0.5 * width - r + r * math.sin(math.radians(a)))
           for a in range(0, 91, 10)]
    return [(x, -y) for x, y in arc[::-1]] + arc + [(-rear, 0.5 * width), (-rear, -0.5 * width)]


# outlines of the body (robot_outline): BODY with its front corners rounded, two measured from photos (a YardForce NX60
# scaled to 0.41 x 0.43 / 0.18, a Classic 500B, +-1 cm), one with wheels standing out at the front and the back (lines
# along the heading cross it twice there), a round one (no part further from the centre than the circles round its
# halves)
ROUNDED = rounded(0.40, 0.43, 0.14)
NX60 = [(0.43, 0.047), (0.428, 0.057), (0.398, 0.134), (0.389, 0.148), (0.371, 0.165), (0.203, 0.191), (0.021, 0.205),
        (-0.079, 0.204), (-0.114, 0.194), (-0.137, 0.173), (-0.171, 0.097), (-0.18, 0.055), (-0.18, -0.055),
        (-0.171, -0.097), (-0.137, -0.173), (-0.114, -0.194), (-0.079, -0.204), (0.021, -0.205), (0.203, -0.191),
        (0.371, -0.165), (0.389, -0.148), (0.398, -0.134), (0.428, -0.057), (0.43, -0.047)]
MEASURED = [(0.47, 0.058), (0.455, 0.12), (0.43, 0.167), (0.415, 0.18), (0.363, 0.19), (0.132, 0.212), (0.066, 0.212),
            (-0.043, 0.194), (-0.075, 0.182), (-0.1, 0.07), (-0.1, -0.07), (-0.075, -0.182), (-0.043, -0.194),
            (0.066, -0.212), (0.132, -0.212), (0.363, -0.19), (0.415, -0.18), (0.43, -0.167), (0.455, -0.12),
            (0.47, -0.058)]
WHEELS = [(0.4, -0.18), (0.4, 0.18), (0.34, 0.18), (0.34, 0.22), (0.26, 0.22), (0.26, 0.18), (0.02, 0.18), (0.02, 0.22),
          (-0.12, 0.22), (-0.12, 0.18), (-0.15, 0.18), (-0.15, -0.18), (-0.12, -0.18), (-0.12, -0.22), (0.02, -0.22),
          (0.02, -0.18), (0.26, -0.18), (0.26, -0.22), (0.34, -0.22), (0.34, -0.18)]
ROUND = circle(0, 0, 0.25)


def test_robot_width_alone_changes_nothing_on_recorded_edges():
    plain = plan_coverage(GARDEN, [TREE, BED], PlannerConfig(**FORWARD))
    width = plan_coverage(GARDEN, [TREE, BED], PlannerConfig(**dict(FORWARD, robot_width=0.4)))
    assert width.poses == plain.poses and width.body_space is None
    assert check_plan(width)['body_out'] == []


def test_footprint():
    fp = Footprint(Polygon(rect(0, 0, 10, 10)), BODY)
    assert fp.fits_pose(5, 5, 0.0) and fp.fits_pose(9.5, 5, 0.0) and not fp.fits_pose(9.6, 5, 0.0)
    assert fp.fits_pose(0.2, 5, 0.0) and not fp.fits_pose(0.1, 5, 0.0)  # the rear
    assert fp.fits_turn(0.5, 0.5, 0.0, math.pi) and not fp.fits_turn(0.2, 5, 0.0, math.pi / 2)
    # turning on the spot where the heading jumps from the pose before: half way round the rear corner sticks out
    poses = [Pose2D(9.4, 0.22, 0.0), Pose2D(9.5, 0.22, math.pi / 2), Pose2D(9.5, 0.32, math.pi / 2)]
    assert fp.bad_poses(poses) == [1] and fp.spins(poses, 1) and not fp.poses_fit(poses)
    # about a half turn either way round (the front swings over the edge turning right), less the shorter way only
    assert not fp.fits_turn(5, 0.45, 0.0, math.radians(175)) and fp.fits_turn(5, 0.45, 0.0, math.radians(160))
    # where the heading turns by less than SPIN only the poses count, at a kink of more it turns there like on the spot
    # (OpenMower's FTC does): between the two headings the front's corner gets further out than at either
    assert footprint.SPIN == math.radians(15.0)
    poses = [Pose2D(9.47, 5, 0.0), Pose2D(9.48, 5.01, math.radians(14))]
    assert fp.poses_fit(poses) and fp.poses_fit([poses[0], poses[1]._replace(yaw=math.radians(28))])
    kink = [Pose2D(9.532, 5, math.radians(10)), Pose2D(9.532, 5.01, math.radians(38))]
    assert fp.fit(kink) == [True, True] and fp.bad_poses(kink) == [1] and fp.spins(kink, 1)


def test_footprint_spin_margin(monkeypatch):
    """With a spin_margin the body keeps that much further off the edges turning on the spot, anywhere on the last
    SPIN_BACK of the way in (where OpenMower's FTC turns): a quarter turn left coming in facing east, the rear corner
    gets 0.244 m behind the point halfway round, the way in leads off the edge behind it. Without one, at the point
    only. Poses that don't turn keep the margins as before. Where it turns whatever way it faces lies that much further
    in. With shapely 1.7 the same, a turn at a time."""
    room = Polygon(rect(0, 0, 10, 10))
    plain, spin = Footprint(room, BODY), Footprint(room, BODY, 0.05)
    rear = math.hypot(0.14, 0.2)
    for off, fits in ((0.03, (True, False)), (0.12, (True, False)), (0.16, (True, True))):
        assert (plain.fits_turn(rear + off, 5, 0.0, math.pi / 2), spin.fits_turn(rear + off, 5, 0.0, math.pi / 2)) \
            == fits, off
    assert footprint.SPIN_BACK == 0.1 and plain.turning is plain and spin.turning.space.equals(room.buffer(-0.05))
    poses = [Pose2D(0.15, 5, 0.0), Pose2D(0.25, 5, 0.0), Pose2D(0.35, 5.03, 0.3)]
    assert spin.fit(poses) == plain.fit(poses) == [True] * 3 and spin.poses_fit(poses)
    poses = [Pose2D(rear + 0.02, 5, 0.0), Pose2D(rear + 0.12, 5, math.pi / 2), Pose2D(rear + 0.12, 5.1, math.pi / 2)]
    assert plain.poses_fit(poses) and spin.bad_poses(poses) == [1]
    assert plain.anywhere.contains(Point(0.6, 5)) and not spin.turning.anywhere.contains(Point(0.6, 5))
    assert spin.turning.anywhere.contains(Point(0.7, 5))
    rng = random.Random(3)
    turns = [(rng.uniform(0.2, 1.0), rng.uniform(0.2, 1.0), rng.uniform(-3, 3), rng.uniform(-3, 3)) for _ in range(300)]
    fits = [spin.fits_turn(*t) for t in turns]
    monkeypatch.setattr(footprint, 'contains_xy', None)
    assert [Footprint(room, BODY, 0.05).fits_turn(*t) for t in turns] == fits and 30 < sum(fits) < 270


def test_margins_most_of_it():
    """Where nothing keeps spin_margin the most of it, drive.MARGIN_STEP less each (0.15: 0.1, then 0.05), the same body
    and space; the default's and none: that one alone."""
    room = Polygon(rect(0, 0, 10, 10))
    fp = Footprint(room, BODY, 0.15)
    assert [f.spin_margin for f in margins(fp)] == [0.15, 0.1, 0.05]
    assert all(f.space is room and f.corners == fp.corners for f in margins(fp)) and margins(fp)[1] is fp.spun(0.1)
    assert [f.spin_margin for f in margins(Footprint(room, BODY, 0.08))] == [0.08, 0.05]
    for m in (0.05, 0.0):
        f = Footprint(room, BODY, m)
        assert margins(f) == [f] and f.spun(m) is f


def test_spacing_not_past_the_other():
    """lane_spacing_min or lane_spacing_max not set: half or 0.85 of the blade, not past the other where that's set (a
    0.3 m blade with lane_spacing_max 0.13 was refused); both set the other way round: refused."""
    assert PlannerConfig(mower_width=0.3, lane_spacing_max=0.13).spacing_asked == (0.13, 0.13)
    assert PlannerConfig(mower_width=0.1, lane_spacing_min=0.09).spacing_asked == (0.09, 0.09)
    assert PlannerConfig(mower_width=0.3).spacing_asked == pytest.approx((0.15, 0.255))
    PlannerConfig(mower_width=0.3, lane_spacing_max=0.13, lane_spacing_mode='auto').validate()
    with pytest.raises(PlanningError, match='lane_spacing_min must be <= lane_spacing_max'):
        PlannerConfig(mower_width=0.3, lane_spacing_min=0.2, lane_spacing_max=0.13).validate()


def test_footprint_on_turn(monkeypatch):
    """On a turn between lanes (on_turn: all poses but the first, where it comes from, none, or one by one) the body
    keeps spin_margin further off the edges, facing the pose's way: there the mower keeps less exactly to its path.
    Not by default, turning on the spot as before; out_by says how far out of that space. Without a spin_margin the
    margins as everywhere. With shapely 1.7 the same."""
    room = Polygon(rect(0, 0, 10, 10))
    fp = Footprint(room, BODY, 0.05)
    # 3 cm off the bottom edge (0.2 half the body), 4 cm, turning on the spot by 20 degrees there
    poses = [Pose2D(5.0, 0.23, 0.0), Pose2D(5.1, 0.23, 0.0), Pose2D(5.2, 0.24, 0.0),
             Pose2D(5.2, 0.24, math.radians(20))]
    way = poses[:3]
    assert fp.fit(way) == [True] * 3 and fp.fit(way, True) == [True, False, False]
    assert fp.fit(way, [True, False, False]) == [False, True, True] and fp.fit(way, [False] * 3) == [True] * 3
    assert fp.poses_fit(way) and fp.bad_poses(way, True) == [1, 2] and not fp.poses_fit(way, True)
    assert fp.bad_poses(poses) == [3] and fp.bad_poses(poses, True) == [1, 2, 3]
    assert fp.poses_fit([p._replace(y=p.y + 0.03) for p in way], True)  # (6 cm off it)
    out = fp.out_by([(None, way[0]), (way[0], way[1]), (way[1], way[2])], on_turn=[False, True, True])
    assert [d for d, _ in out] == pytest.approx([0.0, 0.02, 0.01], abs=1e-3) and out[1][1][1] < 0.05
    assert fp.out_by([(way[0], way[1])])[0] == (0.0, None)
    plain = Footprint(room, BODY)
    assert plain.fit(way, True) == [True] * 3 and plain.poses_fit(way, True)
    monkeypatch.setattr(footprint, 'contains_xy', None)
    old = Footprint(room, BODY, 0.05)
    assert old.fit(way, True) == [True, False, False] and old.bad_poses(poses, True) == [1, 2, 3]


def test_footprint_out_by(monkeypatch):
    """out_by: how far the body's farthest point lies out of the space and where. The front 3 cm over the edge: 3 cm,
    on the front; the tip of a corner of 90 degrees 3 cm into its side: 2.1 cm, on the side, none of its corners out; a
    post all under it: the post's middle; turning on the spot near an edge: out of the space spin_margin smaller,
    anywhere on the last SPIN_BACK of the way in (the rear corner swinging out there); in it: 0, nowhere. With shapely
    1.7 the same, without numpy no more than that, at least what its corners and the middles give."""
    tip, post = [(5, 5.17), (5.3, 5.47), (5, 5.77), (4.7, 5.47)], rect(7, 4.99, 7.04, 5.03)
    space = Polygon(rect(0, 0, 10, 10)).difference(Polygon(tip)).difference(Polygon(post))
    turns = [(None, Pose2D(9.6, 3, 0.0)), (None, Pose2D(5, 5, 0.0)), (None, Pose2D(6.9, 5.01, 0.0)),
             (None, Pose2D(3, 3, 1.0)), (Pose2D(0.2, 3, 0.0), Pose2D(0.3, 3, math.pi / 2))]
    rear = math.hypot(0.14, 0.2)
    want = [0.03, 0.03 * math.sqrt(0.5), 0.02, 0.0, 0.05 + rear - 0.2]
    got = Footprint(space, BODY, 0.05).out_by(turns)
    assert [d for d, _ in got] == pytest.approx(want, abs=1.5e-3)
    assert got[0][1][0] == pytest.approx(10.03) and got[1][1] == pytest.approx((5, 5.2), abs=3e-3)
    assert got[2][1] == pytest.approx((7.02, 5.01), abs=2e-3) and got[3][1] is None
    assert got[4][1][0] == pytest.approx(0.2 - rear, abs=0.01)
    # (the edge every step, the corners exact: in steps of 2 cm the front still)
    assert Footprint(space, BODY, 0.05).out_by(turns[:1], 0.02)[0][0] == 0.03
    monkeypatch.setattr(footprint, 'contains_xy', None)
    monkeypatch.setattr(footprint, 'contains_points', lambda prepared, x, y: footprint.numpy.array(
        [prepared.context.contains(Point(p)) for p in zip(x, y)], bool))
    old = Footprint(space, BODY, 0.05).out_by(turns)
    assert [d for d, _ in old] == pytest.approx([d for d, _ in got], abs=1e-3)
    # (x and y one by one: approx takes no points in a list, before pytest 9.2 it compared them exactly)
    assert [c for _, at in old if at is not None for c in at] == pytest.approx(
        [c for _, at in got if at is not None for c in at], abs=1e-3)
    monkeypatch.setattr(footprint, 'contains_points', None)
    plain = [d for d, _ in Footprint(space, BODY, 0.05).out_by(turns)]
    assert plain[0] == want[0] and 0.01 < plain[1] < got[1][0] and plain[2:] == pytest.approx(want[2:], abs=1.5e-3)


@pytest.mark.parametrize('corners', [BODY, ROUNDED, WHEELS, ROUND], ids=['rectangle', 'rounded', 'wheels', 'round'])
def test_footprint_fit(monkeypatch, corners):
    """fit() is fits_pose for every pose: all at once with shapely 2, one at a time with shapely 1.7 (their points at
    once with numpy). Whether the body is in the room, also just off a corner of what's taken out of it, the front's
    corner facing it, or the side of a half facing it; whatever its outline."""
    room = Polygon(rect(0, 0, 4, 3)).difference(Polygon(rect(1.5, 1, 2.5, 2)))
    rng = random.Random(5)
    poses = [Pose2D(rng.uniform(-0.2, 4.2), rng.uniform(-0.2, 3.2), rng.uniform(-math.pi, math.pi)) for _ in range(500)]
    for (cx, cy), r, a in itertools.product(rect(1.5, 1, 2.5, 2), (0.465, 0.47), range(0, 360, 3)):
        x, y = cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))
        poses.append(Pose2D(x, y, math.atan2(cy - y, cx - x) - math.atan2(0.2, 0.43)))
    for (cx, cy), r, a in itertools.product(rect(1.5, 1, 2.5, 2), (0.24, 0.25), range(0, 360, 3)):
        # (the front half's middle that far off the corner, the half's corner facing it)
        x, y, h = cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a)), math.atan2(0.2, 0.1425)
        poses.append(Pose2D(x - 0.2875 * math.cos(math.radians(a) + math.pi + h),
                            y - 0.2875 * math.sin(math.radians(a) + math.pi + h), math.radians(a) + math.pi + h))
    for mode in ('shapely 2', 'shapely 1.7', 'shapely 1.7 with numpy'):
        if mode != 'shapely 2':
            monkeypatch.setattr(footprint, 'contains_xy', None)
            monkeypatch.setattr(footprint, 'contains_points', None if mode == 'shapely 1.7' else
                                lambda prepared, x, y: footprint.numpy.array([prepared.context.contains(Point(p))
                                                                              for p in zip(x, y)], bool))
        fp = Footprint(room, corners)
        fits = fp.fit(poses)
        assert fits == [fp.fits_pose(p.x, p.y, p.yaw) for p in poses] and 50 < sum(fits[:500]) < 450
        assert fits == [room.covers(fp.body(p.x, p.y, p.yaw)) for p in poses]


def test_footprint_blade(monkeypatch):
    """With the blade kept off an area not to mow (footprint.Blade: its disc, half the mower width round its middle
    ahead of the centre) a pose fits where the body does and the blade's off it (BLADE_SLACK to spare); turning on
    the spot its middle goes round, anywhere on the last SPIN_BACK of the way in; turned TRACK_TURN either way too
    (strokes); out_by says how far its middle lies in where that's further than the body; where it turns whatever way
    it faces keeps the blade's reach off it; plain: the body's alone. The body may reach over into the area. With
    shapely 1.7 the same."""
    room, meadow = Polygon(rect(0, 0, 10, 10)), Polygon(rect(6, 0, 10, 10))
    blade = footprint.Blade(meadow, 0.09, 0.17, 0.0)
    fp, plain = Footprint(room, BODY, 0.05, blade=blade), Footprint(room, BODY, 0.05)
    assert fp.plain is not fp and fp.plain.blade is None and plain.plain is plain
    # facing it, the blade's middle 9 cm off its line and 1 cm closer
    assert fp.fits_pose(5.74, 5, 0.0) and not fp.fits_pose(5.75, 5, 0.0) and plain.fits_pose(6.0, 5, 0.0)
    # along it, the centre 9 cm off: it fits, the body over it; turning there away from it, towards it, half round
    assert fp.fits_pose(5.91, 5, math.pi / 2) and not meadow.disjoint(fp.body(5.91, 5, math.pi / 2))
    assert fp.fits_turn(5.91, 5, math.pi / 2, math.pi) and not fp.fits_turn(5.91, 5, math.pi / 2, 0.0)
    assert not fp.fits_turn(5.91, 5, math.pi / 2, -math.pi / 2) and plain.fits_turn(5.91, 5, math.pi / 2, 0.0)
    # (the way in: turning anywhere on the last 10 cm of it, there facing it)
    assert fp.fits_turn(5.74, 5, 0.0, math.pi / 2) and not fp.fits_turn(5.75, 5, 0.0, math.pi / 2)
    assert fp.fits_turn(5.65, 5, 0.0, math.pi) and not fp.turning.fits_turn(5.83, 5.0, 0.0, -math.pi / 2)
    swung = blade.turned(math.radians(8))
    assert blade.off([(5.91, 5, math.pi / 2)]) == [True] and swung.off([(5.91, 5, math.pi / 2)]) == [False]
    assert swung.off([(5.88, 5, math.pi / 2)]) == [True]
    turn = (Pose2D(5.91, 4.9, math.pi / 2), Pose2D(5.91, 5, 0.0))
    out = fp.out_by([(None, Pose2D(5.76, 5, 0.0)), (None, Pose2D(5.5, 5, 0.0)), turn])
    assert out[0][0] == pytest.approx(0.018, abs=1e-3) and out[0][1] == pytest.approx((5.93, 5.0))
    assert out[1] == (0.0, None) and out[2][0] == pytest.approx(0.088 + 0.08, abs=1e-3)
    assert plain.anywhere.contains(Point(5.75, 5)) and not fp.anywhere.contains(Point(5.75, 5))
    assert not fp.turning.anywhere.contains(Point(5.65, 5)) and fp.turning.anywhere.contains(Point(5.5, 5))
    rng = random.Random(11)
    poses = [Pose2D(rng.uniform(5.2, 6.2), rng.uniform(4, 6), rng.uniform(-math.pi, math.pi)) for _ in range(400)]
    fits = fp.fit(poses)

    def off(p):
        return meadow.distance(Point(p.x + 0.17 * math.cos(p.yaw), p.y + 0.17 * math.sin(p.yaw))) >= 0.088
    assert fits == [fp.fits_pose(p.x, p.y, p.yaw) for p in poses]
    assert fits == [plain.fits_pose(p.x, p.y, p.yaw) and off(p) for p in poses] and 50 < sum(fits) < 350
    turns = [(rng.uniform(5.3, 6.0), rng.uniform(4, 6), rng.uniform(-3, 3), rng.uniform(-3, 3)) for _ in range(200)]
    turned = [fp.fits_turn(*t) for t in turns]
    monkeypatch.setattr(footprint, 'contains_xy', None)
    old = Footprint(room, BODY, 0.05, blade=footprint.Blade(meadow, 0.09, 0.17, 0.0))
    assert old.fit(poses) == fits and [old.fits_turn(*t) for t in turns] == turned and 20 < sum(turned) < 180


def test_all_fit_each_and_swung():
    """all_fit_each is all_fit for each of the ways, their poses looked at at once (loop_round); swung, the outline
    turned either way about the centre (the completion stage's moves), holds the body at every heading in between but
    for a mm."""
    room = Polygon(rect(0, 0, 4, 3)).difference(Polygon(rect(1.5, 1, 2.5, 2)))
    fp = Footprint(room, BODY)
    rng = random.Random(7)
    ways = []
    for _ in range(300):
        x, y, h = rng.uniform(0.3, 3.7), rng.uniform(0.3, 2.7), rng.uniform(-math.pi, math.pi)
        n = rng.randint(1, 30)
        ways.append([Pose2D(x + 0.05 * k * math.cos(h), y + 0.05 * k * math.sin(h), h) for k in range(n)])
    got = fp.all_fit_each(ways)
    assert got == [fp.all_fit(way) for way in ways] and 30 < sum(got) < 270
    hull = Polygon(footprint.swung(BODY, math.radians(8)))
    assert all(hull.buffer(0.0012).covers(affinity.rotate(Polygon(BODY), a, origin=(0, 0))) for a in range(-8, 9))
    assert not hull.buffer(-0.001).covers(affinity.rotate(Polygon(BODY), 8, origin=(0, 0)))


def test_zones_keep_off():
    """space.buffer(-d / KEEP_OFF, 4) keeps d off space's edge, also where it bends a little at every point (recorded)
    and round corners of every angle (GEOS rounds them coarser than with 4 sides a quarter circle)."""
    rng = random.Random(3)
    outline = [(10 * math.cos(t) + rng.uniform(-0.03, 0.03), 6 * math.sin(t) + rng.uniform(-0.03, 0.03))
               for t in (2 * math.pi * i / 900 for i in range(900))]
    space = Polygon(outline, [circle(-4, 0, 0.5, 7)[::-1], rect(2, -1, 3, 1)[::-1],
                              [(5, 2), (6.5, 2.2), (5.2, 2.6)]])
    assert space.is_valid
    for d in (0.2456, 0.4742, 1.0):
        # (what's in the zone is no closer to the edge than the zone's own edge)
        assert space.buffer(-d / footprint.KEEP_OFF, 4).boundary.distance(space.boundary) >= d


def test_zone_has_points_for_sure(monkeypatch):
    """A _Zone has a point only where it lies in it, on its edge at most (where the square of the map it's in does): on
    and next to its edge, round its corners and holes, far out; and every point further in than a few squares."""
    rng = random.Random(4)
    geom = Polygon(circle(0, 0, 3, 50), [rect(-1, -1, 0.5, 0.3)[::-1], circle(1.5, 1, 0.4, 7)[::-1]])
    edge = [geom.boundary.interpolate(rng.uniform(0, geom.boundary.length)) for _ in range(3000)]
    pts = [(p.x + rng.gauss(0, 0.03), p.y + rng.gauss(0, 0.03)) for p in edge] + [(p.x, p.y) for p in edge]
    pts += [(rng.uniform(-4, 4), rng.uniform(-4, 4)) for _ in range(5000)] + [(1e6, -1e6), (-3.0, 0.0)]
    far = geom.buffer(-3 * max(footprint.RASTER, footprint.CELL))
    for mode in ('shapely 2', 'shapely 1.7'):
        if mode != 'shapely 2':
            monkeypatch.setattr(footprint, 'contains_xy', None)
        zone = footprint._Zone(geom)
        has = [zone.has(x, y) for x, y in pts]
        assert not any(h and not geom.covers(Point(p)) for p, h in zip(pts, has))
        assert all(h for p, h in zip(pts, has) if far.contains(Point(p))) and sum(has) > 1500


def test_body_turns_and_lane_ends_stay_inside():
    """The turns fit with the body: lane ends pulled back for the U-turns, no turn on the spot or replaced by a
    drive, and the body nowhere it wasn't when the edges were recorded (driving along them, turning at the corners).
    The outer loop, its centre on the line (perimeter_offset 0, no edge_margin), can't turn round a corner or get on
    the line at a slant without its rear or front swinging out: the path gets off the line before a corner, turns
    further in and gets back on after it, easing off and on, nowhere jumping (the loop driven anew there, trace.py)."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, edge_margin=0.0))
    plan = plan_coverage(rect(0, 0, 10, 6), [], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg)
    assert plan.stats['turns_u_turn'] == plan.stats['lanes'] - 1 > 0
    assert plan.stats['turns_pivot'] == plan.stats['turns_fallback'] == plan.stats['turns_detour'] == 0
    report = check_plan(plan)
    # (left: the corners, round them further in, turning there spin_margin further off the edges)
    assert report['body_out'] == [] and report['left_m2'] < 0.6
    fit = plan.stats['body_fit']
    assert fit['jumps'] == [] and len(plan.section_starts) == 1
    outer = [p for s in plan.segments if s.kind == PERIMETER and s.source == 'loop-0'
             for p in plan.poses[s.start:s.end + 1]]
    for cx, cy in rect(0, 0, 10, 6)[1:]:
        assert min(math.hypot(p.x - cx, p.y - cy) for p in outer) < 0.6
    # the lanes end where the U-turn's arc keeps the front in: a turn of 0.25 reaches 0.62 past the end, the body
    # may go 0.2 past the edge (the next lane may start further out where the turn gets into it at a slant)
    reach = math.hypot(0.25 + 0.2, 0.43)
    ends = [plan.poses[s.start] for s in plan.segments if s.maneuver == 'u_turn']
    assert all(reach - 0.2 - 0.02 <= p.x <= 10 + 0.2 - reach + 0.02 for p in ends)
    assert any('lanes shortened' in w for w in plan.warnings)


def test_body_in_the_garden():
    obstacles = [TREE, BED]
    for edges in ('recorded', 'hard'):
        cfg = PlannerConfig(**dict(MOWER, **NX60I, edges=edges))
        plan = plan_coverage(GARDEN, obstacles, cfg, start=(1, 1, 0.0), end=(1, 1))
        check_invariants(plan, cfg, obstacles)
        # (where a lane end is far from the last one's, a drive rather than a turn leaving half the lane out; the lines
        # walls, a few turns on the spot more in the tight corners)
        assert plan.stats['turns_fallback'] + plan.stats['turns_pivot'] <= (3 if edges == 'recorded' else 5)
        report = check_plan(plan)
        # where it would stick out the path goes another way
        assert report['body_out'] == [] and not any('body sticks out' in h for h in report['hard'])
        assert plan.stats['body_fit']['fixed'] > 0 and plan.stats['body_fit']['jumps'] == []
        # left: the corners the body keeps the mower out of (rounded further in, turning there spin_margin further
        # off the edges), and the lane starts of the turns (all along them spin_margin further off them too). The outer
        # loop starting away from the corner by the dock, a way in to it from where the mower turns: 0.15 m2 of that.
        # The lines walls: what the body keeps the blade off along them too
        assert report['left_m2'] < (2.15 if edges == 'recorded' else 2.45)
    # (the lines walls: the body inside them, the margins kept)
    walls = Polygon(GARDEN).buffer(-cfg.edge_margin + 1e-6).difference(
        unary_union([Polygon(o).buffer(cfg.obstacle_margin - 1e-6) for o in obstacles]))
    assert outside_room(plan, walls) == []


def test_loop_further_in_round_a_bend(monkeypatch):
    """Round a bend of the edge the body's front swings out on the first loop: that stretch runs a little further in
    (_Route.loops_in) and the blade still mows along the edge, where the loop was left out all along the bend. (Driven
    the other way round than the outline was recorded: the way it was, the body may be where it was then. Without
    mop_up, that mows what's left there after.)"""
    r = 1.5
    bend = [(4 + r * math.cos(a), r + r * math.sin(a)) for a in (math.radians(d) for d in range(-90, 91, 6))]
    lawn = [(0, 0)] + bend + [(0, 2 * r)]
    cfg = PlannerConfig(**dict(MOWER, **NX60I, perimeter_direction='cw', mop_up=False))
    plan = plan_coverage(lawn, [], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg)
    assert check_plan(plan)['body_out'] == []
    # the strip along the bend, but for where it begins and ends
    disc = Polygon(bend)
    strip = disc.difference(disc.buffer(-0.15)).intersection(Polygon(rect(4.0, 0.3 * r, 6.0, 1.7 * r)))

    def left(p):
        return strip.difference(swept_area(p, cfg.mower_width)).area

    monkeypatch.setattr(_Route, 'loops_in', lambda self, places: {})
    before = plan_coverage(lawn, [], cfg, start=(1, 1, 0.0), end=(1, 1))
    assert left(before) > 0.15 and left(plan) < 0.08
    assert plan.stats['body_fit']['skipped_m'] < before.stats['body_fit']['skipped_m'] - 4.0
    # (the first loop only, the others are as they were)
    loops, were = plan.perimeter_loops, before.perimeter_loops
    assert loops[0] != were[0] and loops[1:] == were[1:]


def test_loop_repair_at_short_places(monkeypatch):
    """loopfit.fit_rings tries a loop further in where the body fit leaves LOOP_LEFT m of it out at a place, at the
    long places first (1.5 m), then at the short ones too (0.3 m), each kept where the path then leaves LOOP_GAIN m2 less
    unmowed (0.01 m2 too)."""
    from mowbite_planner import loopfit
    asked, back = [], []

    def fit_body(route, poses, segments):
        return poses, segments, {'places': [(1.0, 2.0, 0.4), (3.0, 4.0, 0.25)], 'left': 0, 'unchecked': [],
                                 'spans': {}}

    unmowed = {}
    route = types.SimpleNamespace(cfg=None, segments=[], loop_side={}, loops_on=lambda ends: {},
                                  loops_back=back.append,
                                  loops_in=lambda places: asked.append(places) or ({0: []} if places else {}))
    monkeypatch.setattr(loopfit, '_fit_body', fit_body)
    monkeypatch.setattr(loopfit, '_assemble', lambda segments: (['in'], []))
    monkeypatch.setattr(loopfit, '_round_corners', lambda route, poses, segments: (poses, segments))
    monkeypatch.setattr(loopfit, '_loop_ends', lambda *args: {})
    monkeypatch.setattr(loopfit, 'left_more', lambda cfg, old, new, free: float('nan'))  # (from all of both)
    monkeypatch.setattr(loopfit, '_unmowed', lambda route, poses, segments, free: types.SimpleNamespace(
        area=unmowed[poses[0]]))
    for gain, kept in ((0.02, True), (0.005, False)):
        unmowed.update({'planned': 1.0, 'in': 1.0 - gain})
        asked.clear()
        back.clear()
        _, (poses, _, _) = loopfit.fit_rings(route, (['planned'], []), None)
        assert asked == [[], [(1.0, 2.0, 0.4)]]
        assert (poses == ['in']) is kept and bool(back) is not kept


def test_body_reaches_over_unmowed():
    """A lawn next to one not to mow (unmowed: a mowing area set so): the body may reach over the edge into it like into
    a navigation area, the centre keeps half the mower width off the line (the first loop, the turns, the ways round),
    the blade (17 cm ahead of it) stays off it everywhere, turning between the lanes too (footprint.Blade; check_plan's
    blade_over); also where it reaches round a corner (there the corner where it meets itself is left: the blade goes
    round it ahead of the centre); as an area to keep out of the body stays off it (mkay 31.10., Master: planner 2)."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, edge_margin=0.05))
    lawn, meadow = rect(0, 0, 10, 6), Polygon(rect(10, 0, 14, 6))
    plan = plan_coverage(lawn, [], cfg, start=(1, 1, 0.0), end=(1, 1), unmowed=[rect(10, 0, 14, 6)])
    check_invariants(plan, cfg)
    got = check_plan(plan)
    assert got['body_out'] == [] and got['blade_over'] == [] and plan.stats['body_fit']['jumps'] == []
    assert max(p.x for p in plan.poses) <= 10.0 - 0.5 * cfg.mower_width + 1e-6
    fp = plan_footprint(plan)
    assert max(fp.body(p.x, p.y, p.yaw).bounds[2] for p in plan.poses) > 10.15
    blade = swept_area(plan, cfg.mower_width).intersection(meadow)
    assert blade.area < 1e-3 and (blade.is_empty or blade.bounds[2] < 10.0 + footprint.BLADE_SLACK + 1e-3)
    kept = plan_coverage(lawn, [], cfg, start=(1, 1, 0.0), end=(1, 1), keep_out=[rect(10, 0, 14, 6)])
    assert plan.body_space.intersection(meadow).area > kept.body_space.intersection(meadow).area + 1.0
    # (round the corner: above too)
    around = [(10, 0), (14, 0), (14, 10), (0, 10), (0, 6), (10, 6)]
    plan = plan_coverage(lawn, [], cfg, start=(1, 1, 0.0), end=(1, 1), unmowed=[around])
    got = check_plan(plan)
    assert got['body_out'] == [] and got['blade_over'] == []
    assert swept_area(plan, cfg.mower_width).intersection(Polygon(around)).area < 2e-3
    corner = Polygon(lawn).intersection(Point(10, 6).buffer(0.6)).difference(swept_area(plan, cfg.mower_width))
    fp = plan_footprint(plan)
    assert corner.area < 0.08 and max(fp.body(p.x, p.y, p.yaw).bounds[3] for p in plan.poses) > 6.1


@pytest.mark.parametrize('ahead, order, radius', [(0.0, 'skip', 0.4), (0.17, 'snake', 0.25), (0.17, 'skip', 0.25)])
def test_blade_keeps_off_navigation_areas(ahead, order, radius):
    """A navigation area next to the lawn (reach_over, a path into a notch of it): the body may reach over it, the
    blade not, as by an area not to mow (mkay 14.12.): the turns, the ways round and mop_up neither (they went up to
    body_tolerance further out than the first loop, the blade ahead of the centre further still)."""
    lawn = [(0, 0), (6, 0), (6, 1.7), (1, 1.7), (1, 2.3), (6, 2.3), (6, 4), (0, 4)]
    path = [(1, 1.7), (7, 1.7), (7, 2.3), (1, 2.3)]
    cfg = PlannerConfig(**dict(NX60I, mower_width=0.18, lane_spacing_max=0.15, blade_ahead=ahead, angle=0.0,
                               lane_order=order, turn_radius=radius))
    plan = plan_coverage(lawn, [], cfg, start=(0.5, 0.5, 0.0), end=(0.5, 0.5), reach_over=[path])
    got = check_plan(plan)
    assert got['body_out'] == [] and got['blade_over'] == []
    blade = footprint.Blade(Polygon(path).difference(Polygon(lawn)), 0.5 * cfg.mower_width, ahead, 0.0)
    over = [(round(p.x, 2), round(p.y, 2)) for p in plan.poses if blade.depth(p.x, p.y, p.yaw)[0] > 0.0]
    assert over == []
    fp = plan_footprint(plan)
    assert any(fp.body(p.x, p.y, p.yaw).intersection(Polygon(path)).area > 0.01 for p in plan.poses)


def reach_past(plan, lawn, path):
    """How far past the lawn's line the blade's disc reaches over path at the plan's poses (turning on the spot: every
    2 degrees between): from its middle out of the lawn its distance to it and the half width, in it the half width
    less its distance to the line."""
    cfg, lawn = plan.config, Polygon(lawn)
    half, ahead, left = 0.5 * cfg.mower_width, cfg.blade_ahead, cfg.blade_offset
    over, deepest = Polygon(path).difference(lawn), 0.0
    for p, q in zip(plan.poses, plan.poses[1:] + plan.poses[-1:]):
        turn = normalize_angle(q.yaw - p.yaw) if math.hypot(q.x - p.x, q.y - p.y) < 1e-3 else 0.0
        n = max(1, int(abs(turn) / math.radians(2)))
        for k in range(n + 1):
            yaw = p.yaw + turn * k / n
            mid = Point(p.x + ahead * math.cos(yaw) - left * math.sin(yaw),
                        p.y + ahead * math.sin(yaw) + left * math.cos(yaw))
            if over.distance(mid) < half:
                inside = lawn.contains(mid)
                deepest = max(deepest, half - lawn.exterior.distance(mid) if inside else lawn.distance(mid) + half)
    return deepest


TANGO = dict(robot_width=0.505, robot_front=0.6, robot_rear=0.21, mower_width=0.30, blade_ahead=0.225,
             lane_spacing_max=0.25)  # (Apehaenger's John Deere Tango E5, outline as a rectangle)
TRON = dict(robot_width=0.47, robot_front=0.605, robot_rear=0.12, mower_width=0.281, blade_ahead=0.17,
            lane_spacing_max=0.23, recorded_loop=True)


@pytest.mark.parametrize('body, order, radius', [
    (dict(NX60I, mower_width=0.18, lane_spacing_max=0.15), 'skip', 0.4),
    (dict(NX60I, mower_width=0.18, lane_spacing_max=0.15, blade_ahead=0.17), 'snake', 0.25),
    (dict(NX60I, mower_width=0.18, lane_spacing_max=0.15, blade_ahead=0.17, perimeter_offset=0.0, edge_margin=0.0),
     'skip', 0.25), (TANGO, 'skip', 0.0), (TRON, 'skip', 0.44)])
def test_blade_over_navigation(body, order, radius):
    """blade_over_navigation: the blade may reach over a navigation area next to the lawn as far as the turns, the
    ways round and mop_up go out, never further past the lawn's line than blade_reach (the bound the pages show, mkay
    17.12.: the Tango's blade 0.286 m over a path in Apehaenger's garden, past body_tolerance + blade_ahead), the plan
    has nothing the blade keeps off then; off by default, true or false only."""
    lawn = [(0, 0), (6, 0), (6, 1.7), (1, 1.7), (1, 2.3), (6, 2.3), (6, 4), (0, 4)]
    path = [(1, 1.7), (7, 1.7), (7, 2.3), (1, 2.3)]
    base = dict(NX60I, angle=0.0, lane_order=order, turn_radius=radius, **body)
    assert PlannerConfig().blade_over_navigation is False
    off = plan_coverage(lawn, [], PlannerConfig(**base), start=(0.5, 0.5, 0.0), end=(0.5, 0.5), reach_over=[path])
    cfg = PlannerConfig(**dict(base, blade_over_navigation=True))
    plan = plan_coverage(lawn, [], cfg, start=(0.5, 0.5, 0.0), end=(0.5, 0.5), reach_over=[path])
    got = check_plan(plan)
    assert got['body_out'] == [] and got['blade_over'] == [] and plan.unmowed is None and off.unmowed is not None
    assert reach_past(off, lawn, path) <= footprint.BLADE_SLACK
    assert 0.0 < reach_past(plan, lawn, path) <= cfg.blade_reach + 1e-6
    with pytest.raises(PlanningError, match='blade_over_navigation must be true or false'):
        PlannerConfig(blade_over_navigation=1).validate()


def test_blade_over_navigation_not_over_unmowed():
    """blade_over_navigation is the navigation areas' only: off an area not to mow the blade keeps as ever."""
    lawn, around = rect(0, 0, 10, 6), [(10, 0), (14, 0), (14, 6), (10, 6)]
    cfg = PlannerConfig(**dict(NX60I, mower_width=0.18, lane_spacing_max=0.15, angle=0.0, blade_over_navigation=True))
    plan = plan_coverage(lawn, [], cfg, start=(1, 1, 0.0), end=(1, 1), unmowed=[around])
    assert check_plan(plan)['blade_over'] == [] and plan.unmowed is not None
    assert swept_area(plan, cfg.mower_width).intersection(Polygon(around)).area < 2e-3


def test_blade_on_drives_keep_off_unmowed():
    """A drive goes with the blade on (handover._blade_on, _ring_ways) only where the blade keeps off the areas not to
    mow: facing one by its line the blade 17 cm ahead reaches over, along it not, turning on the spot towards it."""
    blade = footprint.Blade(Polygon(rect(10, 0, 14, 6)), 0.09, 0.17, 0.0)

    def kept(poses, start=0, starts=(0,)):
        plan = types.SimpleNamespace(poses=poses, section_starts=list(starts))
        return handover._blade_kept(blade, plan, config.SegmentInfo(TRANSIT, start, len(poses) - 1, False, ''))
    towards = [Pose2D(9.6 + 0.05 * k, 3, 0.0) for k in range(5)]
    along = [Pose2D(9.91, 1 + 0.05 * k, math.pi / 2) for k in range(5)]
    assert not kept(towards) and kept(towards[:2]) and kept(along)
    assert handover._blade_kept(None, types.SimpleNamespace(poses=towards, section_starts=[0]),
                                config.SegmentInfo(TRANSIT, 0, 4, False, ''))
    # (turning on the spot towards it on the way, at its first pose from the pose before: not where a section starts)
    turned = along[:3] + [along[2]._replace(yaw=0.0)]
    assert not kept(turned) and not kept(turned, 3)
    jump = [Pose2D(9.5, 3, 0.0)] + along[:2]
    assert not kept(jump, 1) and kept(jump, 1, (0, 1))


def test_blade_on_drives_keep_the_blade_middle_on_the_lawn():
    """A drive goes with the blade on only where the blade's middle (blade_ahead ahead) stays on the lawn as drawn,
    BLADE_PAST to spare, turning on the spot too (handover._on_lawn; Master 31.10.: no blade-on piece over the lawn's
    edge): facing the edge from 15 cm off it the middle is 2 cm past it, along it, away from it it isn't."""
    on_lawn = handover._on_lawn(Polygon(rect(0, 0, 10, 6)))
    cfg = PlannerConfig(**dict(MOWER, **NX60I))

    def kept(poses, start=0, starts=(0,)):
        plan = types.SimpleNamespace(poses=poses, section_starts=list(starts), config=cfg)
        return on_lawn(plan, config.SegmentInfo(TRANSIT, start, len(poses) - 1, False, ''))
    towards = [Pose2D(9.65 + 0.05 * k, 3, 0.0) for k in range(5)]
    along = [Pose2D(9.85, 1 + 0.05 * k, math.pi / 2) for k in range(5)]
    assert not kept(towards) and kept(towards[:3]) and kept(along) and kept([Pose2D(9.85, 3, math.pi)])
    # (round on the spot the other way, facing the edge half way round; not where its section starts there)
    turned = along[:3] + [along[2]._replace(yaw=-0.5 * math.pi)]
    assert not kept(turned) and not kept(turned, 3) and kept(turned, 3, (0, 3))
    assert handover._on_lawn(None)(None, None)


def test_compact_leaves_out_poses_on_the_line():
    """The plan handed on without the poses within COMPACT_OFF of the line between the ones kept round them
    (handover._compact): a straight with a pose every cm a pose every waypoint_spacing, an arc one where it bends that
    much, both of a turn on the spot and every segment's ends kept, the poses kept as they were."""
    cfg = PlannerConfig(**MOWER)
    straight = [Pose2D(0.01 * k, 0.0, 0.0) for k in range(101)]
    arc = [Pose2D(1.0 + math.sin(0.01 * k), 1.0 - math.cos(0.01 * k), 0.01 * k) for k in range(1, 158)]
    spin = [arc[-1]._replace(yaw=math.pi)] + [Pose2D(arc[-1].x - 0.01 * k, arc[-1].y, math.pi) for k in range(1, 30)]
    poses = straight + arc + spin
    a, b = len(straight) - 1, len(straight) + len(arc) - 1
    segments = [config.SegmentInfo(LANE, 0, a, False, 'lane-0'), config.SegmentInfo(TURN, a, b, False, 'lane-0'),
                config.SegmentInfo(TRANSIT, b, len(poses) - 1, False, 'lane-1')]
    plan = config.CoveragePlan(poses=poses, segments=segments, angle=0.0, lane_spacing=0.2, perimeter_loops=[],
                               lanes=[], stats={'poses': len(poses)}, warnings=[], config=cfg, section_starts=[0])
    got = handover._compact(plan)
    kept = got.poses
    assert len(kept) < len(poses) / 4 and all(any(q is p for p in poses) for q in kept)
    assert [s.kind for s in got.segments] == [LANE, TURN, TRANSIT] and got.stats['poses'] == len(kept)
    assert [kept[s.start] for s in got.segments] == [poses[s.start] for s in segments]
    assert [kept[s.end] for s in got.segments] == [poses[s.end] for s in segments]
    assert any(q is spin[0] for q in kept) and any(q is arc[-1] for q in kept)
    line = LineString([(q.x, q.y) for q in kept])
    assert max(line.distance(Point(p.x, p.y)) for p in poses) <= handover.COMPACT_OFF + 1e-9
    assert max(math.hypot(q.x - p.x, q.y - p.y) for p, q in zip(kept, kept[1:])) <= cfg.waypoint_spacing + 1e-9


def test_trace_gets_back_onto_a_loop_before_its_end():
    """A way driven anew (trace.repaired) gets back onto the loop, blended onto it, only where that's done before the
    loop's end (where it was opened): past it it'd be on its start again, a step back (real-ape/2@tango, 5b)."""
    from mowbite_planner import pursuit, trace
    pts = [(0.03 * k, 0.0) for k in range(100)] + [(3.0, 0.03 * k) for k in range(100)] + \
        [(3.0 - 0.03 * k, 3.0) for k in range(100)] + [(0.0, 3.0 - 0.03 * k) for k in range(100)]
    poses = [Pose2D(x, y, math.atan2(b[1] - y, b[0] - x)) for (x, y), b in zip(pts, pts[1:] + pts[:1])]
    poses.append(poses[0])
    # (the body doesn't fit at (3, 1.5) only: the loop's opened across from there, the place half way round)
    fp = types.SimpleNamespace(fit=lambda ps: [math.hypot(p.x - 3.0, p.y - 1.5) > 0.02 for p in ps],
                               fits_turn=lambda *a: True, spins=lambda ps, i: False, fits_pose=lambda *a: True,
                               fitting=len)
    mend = trace._Mend(poses, fp, lambda xs, ys: [True] * len(xs) if isinstance(xs, list) else True)
    n, at = mend.n, mend.at
    assert len(mend.bad) == 1 and 5.0 < at[mend.bad[0]] < 7.0
    joined = mend._joined([0])
    u = at[mend.bad[0]] + pursuit.TRACE_PAST + 0.01
    late = at[n] - pursuit.TRACE_STEP - 0.05  # (the blend, TRACE_BLEND long, would end past the loop's end)
    for along, ok in ((u, True), (late, False)):
        x, y = mend.ring.at(along)
        ps = [Pose2D(x, y, mend.ring.heading(along))]
        assert (joined(list(ps), [along]) is not None) == ok, along


def test_body_where_it_was_while_recording():
    """The body may be where it was while the edges were recorded, its centre on them the way their points go: at a
    corner it turned on the spot from one edge's heading to the next one's, its front ahead past the corner and its rear
    behind (recorded the other way round, that's on the other side of the corner), but facing out of the corner its
    front would be where it never was."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, edge_margin=0.0))
    ccw = plan_coverage(rect(0, 0, 10, 6), [], cfg, start=(1, 1, 0.0))
    cw = plan_coverage(rect(0, 0, 10, 6)[::-1], [], cfg, start=(1, 1, 0.0))
    fp = plan_footprint(ccw)
    # (a mm more: right on the edge of the space floats may count it out)
    room = ccw.body_space.buffer(1e-3)
    assert all(room.covers(fp.body(0.0, 0.0, (k / 18 - 0.5) * math.pi)) for k in range(10))
    assert not fp.fits_pose(0.0, 0.0, -0.75 * math.pi)
    # at (10, 0) ccw arrived facing +x, cw facing -y
    ahead, below = Point(10.4, -0.1), Point(10.1, -0.4)
    assert ccw.body_space.contains(ahead) and not ccw.body_space.contains(below)
    assert cw.body_space.contains(below) and not cw.body_space.contains(ahead)


def test_recorded_body():
    """bodies: a ring recorded with another body is swept with that one. The same body as the planning one plans the
    same; the outline recorded with a narrower one leaves less room past it, the loops that much further in (half the
    extra width), the body still in, the plan in one piece; an obstacle has its own; hard edges as without."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, perimeter_passes=2))
    lawn, bed = rect(0, 0, 6, 4), rect(2.5, 1.5, 3.5, 2.5)
    small = PlannerConfig(robot_width=0.3, robot_front=0.3, robot_rear=0.1).body_outline
    plain = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0))
    same = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0), bodies=((lawn, BODY), (bed, BODY)))
    assert same.poses == plain.poses and same.body_space.equals(plain.body_space)
    narrow = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0), bodies=((lawn, small),))
    near_bed = Polygon(bed).buffer(0.6)
    assert narrow.body_space.difference(near_bed).area < plain.body_space.difference(near_bed).area
    assert narrow.body_space.intersection(near_bed).equals(plain.body_space.intersection(near_bed))
    assert check_plan(narrow)['body_out'] == [] and len(narrow.section_starts) == 1
    wall = 0.2 - 0.15
    assert min(Polygon(lawn).exterior.distance(Point(p.x, p.y)) for p in narrow.poses) >= \
        min(Polygon(lawn).exterior.distance(Point(p.x, p.y)) for p in plain.poses) + wall - 1e-6
    by_bed = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0), bodies=((bed, small),))
    assert by_bed.body_space.intersection(near_bed).area < plain.body_space.intersection(near_bed).area
    assert check_plan(by_bed)['body_out'] == []
    hard = cfg.with_overrides({'edges': 'hard'})
    assert plan_coverage(lawn, [bed], hard, start=(1, 1, 0.0), bodies=((lawn, small), (bed, small))).poses == \
        plan_coverage(lawn, [bed], hard, start=(1, 1, 0.0)).poses


def test_drawn_rings():
    """bodies DRAWN_HARD: the ring's line is its edge, every ring drawn so plans as with hard edges; DRAWN_CENTRE: the
    line is the centre's track either way (the front past a corner both ways round), the plan inside that, no recorded
    loop on either; DRAWN_LOOP: as DRAWN_CENTRE, and the recorded loop (mkay 01.12.)."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, perimeter_passes=2))
    lawn, bed = rect(0, 0, 6, 4), rect(2.5, 1.5, 3.5, 2.5)
    hard = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0), bodies=((lawn, 'hard'), (bed, 'hard')))
    assert hard.poses == plan_coverage(lawn, [bed], cfg.with_overrides({'edges': 'hard'}), start=(1, 1, 0.0)).poses
    assert hard.body_space.within(Polygon(lawn).buffer(1e-9)) and check_plan(hard)['body_out'] == []
    loose = cfg.with_overrides({'edge_margin': 0.0})
    plain = plan_coverage(lawn, [bed], loose, start=(1, 1, 0.0))
    centre = plan_coverage(lawn, [bed], loose, start=(1, 1, 0.0), bodies=((lawn, 'centre'),))
    # past the corner at (6, 0): ahead going +x and going -y round it
    ahead, below = Point(6.4, -0.1), Point(6.1, -0.4)
    assert centre.body_space.contains(ahead) and centre.body_space.contains(below)
    assert plain.body_space.contains(ahead) != plain.body_space.contains(below)
    assert plain.body_space.difference(centre.body_space).area < 1e-6 and check_plan(centre)['body_out'] == []
    same = plan_coverage(lawn, [bed], loose, start=(1, 1, 0.0), bodies=((lawn, 'loop'),))
    assert same.poses == centre.poses and same.body_space.equals(centre.body_space)
    on = cfg.with_overrides({'recorded_loop': True})
    loop = plan_coverage(lawn, [bed], on, start=(1, 1, 0.0), bodies=((lawn, 'loop'), (bed, 'hard')))
    assert not [w for w in loop.warnings if 'recorded_loop' in w] and loop.recorded_loops
    assert check_plan(loop)['body_out'] == [] and not loop.body_space.intersection(Polygon(bed).buffer(-1e-6)).area
    for edge in ('hard', 'centre'):
        none = plan_coverage(lawn, [bed], on, start=(1, 1, 0.0), bodies=((lawn, edge), (bed, 'hard')))
        assert not [w for w in none.warnings if 'recorded_loop' in w] and none.recorded_loops == ()


WALLED = [(3, 2.5), (5, 2.5), (5, 3.4), (7, 3.4), (7, 3.6), (5, 3.6), (5, 4.5), (3, 4.5)]  # a house, a wall on it


def test_narrow_parts_of_drawn_obstacles():
    """An obstacle drawn as the centre track: a part narrower than the body is a hard line, the plan keeps its margin off
    it, the wide rest as before; the band of one drawn isn't taken off another one, nor off one recorded."""
    side = 0.2
    for wide in (rect(0, 0, 2, 2), [(math.cos(a / 5), math.sin(a / 5)) for a in range(31)], rect(0, 0, 0.45, 3),
                 [(0, 0), (3, 0), (4.15, 2), (1.15, 2)], WALLED[:3] + [(5.04, 3.4), (5.04, 3.6)] + WALLED[5:]):
        assert space._narrow(Polygon(wide), side).is_empty
    wall = Polygon(rect(5.25, 3.4, 7, 3.6))
    assert wall.within(space._narrow(Polygon(WALLED), side).buffer(1e-6))
    assert space._narrow(Polygon(WALLED), side).bounds[0] > 5.0
    post = space._narrow(Polygon(WALLED[:3] + [(5.18, 3.4), (5.18, 3.6)] + WALLED[5:]), side)
    assert Polygon(rect(5.08, 3.41, 5.17, 3.59)).within(post)
    # (two beds, a hedge between, however short: from what's wide of either to it no body's width)
    for long in (0.1, 0.3, 1.0):
        beds = Polygon(rect(0, 0, 2, 2)).union(Polygon(rect(2, 0.9, 2 + long, 1.1))).union(
            Polygon(rect(2 + long, 0, 4 + long, 2)))
        hedge = space._narrow(beds, side)
        assert all(hedge.distance(p) < 2 * side - 0.05 for p in polygons(beds.buffer(-side))) and not hedge.is_empty
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, perimeter_passes=2))
    lawn = rect(0, 0, 10, 7)
    walled = plan_coverage(lawn, [WALLED], cfg, start=(1, 1, 0.0), bodies=((WALLED, 'centre'),))
    assert walled.body_space.distance(wall) >= cfg.obstacle_margin - 1e-3
    assert walled.body_space.intersection(Polygon(WALLED)).area > 0.5  # (the house's own band)
    assert check_plan(walled)['body_out'] == []
    # a house and a terrace, 0.3 m over each other: no way through where they meet
    house, terrace = rect(2, 2, 5.15, 5), rect(4.85, 2, 8, 5)
    both = plan_coverage(lawn, [house, terrace], cfg, start=(1, 1, 0.0),
                         bodies=((house, 'centre'), (terrace, 'centre')))
    assert both.body_space.intersection(Polygon(rect(4.5, 2.7, 5.5, 4.3))).area < 0.1 * 0.8 * 1.6
    assert check_plan(both)['body_out'] == []
    # one recorded keeps what's its own whatever is drawn by it
    alone = plan_coverage(lawn, [house], cfg, start=(1, 1, 0.0)).body_space
    beside = plan_coverage(lawn, [house, terrace], cfg, start=(1, 1, 0.0), bodies=((terrace, 'centre'),)).body_space
    assert beside.difference(alone).area < 1e-9


def test_slivers_between_drawn_areas():
    """Two drawn areas meant to meet, the zone's edge straight lines along the lawn's: the holes between them no wider
    than JOIN_GAP are theirs (the body may go over them, Tron 28.11.), a wider one, one of a single area and a gap
    open to the outside stay as they are."""
    lawn = rect(0, 0, 6, 4)

    def zone(out):  # (its left edge 2 cm into the lawn at its ends, out past the lawn's edge in between)
        return [(5.98, 0.5), (6 + out, 1.5), (6 + out, 2.5), (5.98, 3.5), (8, 3.5), (8, 0.5)]

    near, far = Polygon(zone(0.02)), Polygon(zone(0.07))
    assert len(union([Polygon(lawn), near]).interiors) == 1 and not geometry.joined([Polygon(lawn), near]).interiors
    assert geometry.joined([Polygon(lawn), far]).equals(union([Polygon(lawn), far]))
    holed = Polygon(lawn, [rect(2, 2, 2.02, 2.5)])
    assert geometry.joined([holed]).equals(holed)
    apart = [Polygon(rect(0, 0, 2, 2)), Polygon(rect(2.02, 0, 4, 2))]
    assert geometry.joined(apart).equals(union(apart))
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, perimeter_passes=2))
    spaces = [plan_coverage(lawn, [], cfg, start=(1, 1, 0.0), drivable=[z],
                            bodies=((lawn, 'hard'), (z, 'hard'))).body_space for z in (zone(0.02), zone(0.07))]
    assert spaces[0].contains(Point(6.01, 2.0)) and not spaces[1].contains(Point(6.05, 2.0))


def test_robot_outline_settings():
    """robot_outline: [[x, y], ...] (JSON) as tuples, the body checked without robot_width, robot_front and robot_rear
    (it beats them), counter-clockwise whichever way round it's given, a closing point once; None: the rectangle again.
    The loops perimeter_passes -1 works out: one less where the rounded front reaches less far out turning."""
    square = [[0.4, 0.2], [-0.1, 0.2], [-0.1, -0.2], [0.4, -0.2]]
    cfg = PlannerConfig().with_overrides({'robot_outline': square})
    cfg.validate()
    assert cfg.robot_outline == tuple(map(tuple, square)) and cfg.body and cfg.robot_width is None
    assert cfg.body_outline == cfg.robot_outline and cfg.with_overrides({'robot_outline': None}).robot_outline is None
    cw = cfg.with_overrides({'robot_outline': [[0.4, -0.2], [-0.1, -0.2], [-0.1, 0.2], [0.4, 0.2], [0.4, -0.2]]})
    assert cw.body_outline == ((0.4, -0.2), (0.4, 0.2), (-0.1, 0.2), (-0.1, -0.2))
    diamond = PlannerConfig().with_overrides({'robot_outline': [[1, 0], [0, 1], [-1, 0], [0, -1]]})
    diamond.validate()
    assert diamond.body_outline == ((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0))
    assert PlannerConfig(**NX60I, robot_outline=ROUNDED).body_outline == tuple(ROUNDED)
    auto = dict(MOWER, perimeter_passes=-1)
    # (lanes closer than two turn_radius turn by a bulb, see test_passes_worked_out)
    assert PlannerConfig(**auto, robot_outline=BODY).passes == PlannerConfig(**dict(auto, **NX60I)).passes == 8
    assert PlannerConfig(**auto, robot_outline=ROUNDED).passes == 7


@pytest.mark.parametrize('outline', [
    [[0.4, 0.2], [-0.1, 0.2]], [[0.4, 0.2], [-0.1, -0.2], [-0.1, 0.2], [0.4, -0.2]],
    [[1.0, 0.2], [0.5, 0.2], [0.5, -0.2], [1.0, -0.2]], [[0.4, 0.2], [-0.1, 'a'], [-0.1, -0.2]],
    [[0.4, 0.2], [-0.1, True], [-0.1, -0.2]], [[0.4, 0.2], [-0.1, math.nan], [-0.1, -0.2]],
    [[0.4, 0.2], [-0.1, math.inf], [-0.1, -0.2]], [[0.4, 0.2, 0.0], [-0.1, 0.2, 0.0], [-0.1, -0.2, 0.0]],
    [None, None, None], [[0.4, 0.2], 5, [-0.1, -0.2]], [], 0.4, 'square',
])
def test_robot_outline_refused(outline):
    """Fewer than 3 points, no numbers, crossing itself, base_link not in it."""
    with pytest.raises(PlanningError, match='robot_outline must be'):
        PlannerConfig().with_overrides({'robot_outline': outline}).validate()


def forget_bodies():
    """No body spaces nor _fit_body's checkpoints kept from plans before."""
    config._FITTED.clear()
    config._BODY_SPACES.clear()
    config._BODY_SPACE.__dict__.pop('last', None)


def test_robot_outline_of_the_rectangle_plans_the_same():
    """robot_outline the corners of the rectangle of robot_width, robot_front and robot_rear: the same plans to the
    last bit (poses, segments, stats, warnings, body space), at other angles, with headland_turns, concentric with the
    loops worked out, in a dead end; given on its own or with them (as JSON gives it)."""
    shape = [(0, 0), (6, 0), (6, 3), (3.5, 3), (3.1, 9), (2.9, 9), (2.5, 3), (0, 3)]
    garden = dict(start=(1, 1, 0.0), end=(1, 1))
    cases = [(GARDEN, [TREE, BED], PlannerConfig(**dict(MOWER, **NX60I, angle=math.radians(33))), garden),
             (GARDEN, [TREE, BED], PlannerConfig(**dict(MOWER, robot_width=0.41, robot_front=0.43, robot_rear=0.18,
                                                        angle=0.4, headland_turns=True, perimeter_passes=-1)), garden),
             (SHADE_LAWN, [SHADE_TABLE, SHADE], PlannerConfig(**dict(SHADE_MOWER, edge_margin=0.04,
                                                                     obstacle_margin=0.04)),
              dict(start=(0.54, 9.5, 0.0), end=(0.54, 9.5))),
             (shape, [], PlannerConfig(**dict(MOWER, **NX60I)), dict(start=(1, 1, 0.0)))]
    for i, (lawn, obstacles, cfg, ends) in enumerate(cases):
        corners = [list(p) for p in cfg.body_outline]
        outline = cfg.with_overrides({'robot_outline': corners}) if i % 2 else \
            dataclasses.replace(cfg, robot_width=None, robot_front=None, robot_rear=None, robot_outline=corners)
        plans = []
        for c in (cfg, outline):
            forget_bodies()
            plans.append(plan_coverage(lawn, obstacles, c, **ends))
        a, b = ({k: v for k, v in p.stats.items() if k not in ('planning_time', 'timings')} for p in plans)
        assert plans[0].poses == plans[1].poses and plans[0].segments == plans[1].segments and a == b
        assert plans[0].warnings == plans[1].warnings and plans[0].body_space.wkb == plans[1].body_space.wkb
        assert plans[1].config.robot_outline is not None and a['body_fit']['fixed'] > 0


def test_robot_outline_rounded_front(monkeypatch):
    """The front corners rounded: turning on the spot the body reaches 4 cm less far from the centre, a turn by a wall
    the rectangle's front corner swings over fits. The real edges are where the rounded body was while they were
    recorded, less than the rectangle's. In a dead end too narrow to turn round in at its end the path drives a metre
    further in before it turns round than the rectangle's with its outermost loop going round by the heading
    (loops_by_heading), leaving less unmowed, nothing sticking out (also against the real edges worked out here on their
    own with the rounded body)."""
    room = Polygon(rect(0, 0, 10, 10))
    box, front = Footprint(room, BODY), Footprint(room, ROUNDED)
    assert box.reach == math.hypot(0.43, 0.2) and front.reach < box.reach - 0.04
    assert (box.front, box.rear, box.half) == (0.43, 0.14, 0.2)
    assert (front.front, front.rear, front.half) == pytest.approx((0.43, 0.14, 0.2), abs=1e-12)
    assert front.fits_turn(9.55, 5, 0.0, math.pi / 2) and not box.fits_turn(9.55, 5, 0.0, math.pi / 2)
    shape = [(0, 0), (6, 0), (6, 3), (3.5, 3), (3.1, 9), (2.9, 9), (2.5, 3), (0, 3)]
    rounded = plan_coverage(shape, [], PlannerConfig(**dict(MOWER, robot_outline=ROUNDED)), start=(1, 1, 0.0))
    loops_by_heading(monkeypatch)
    plans = [plan_coverage(shape, [], PlannerConfig(**dict(MOWER, **NX60I)), start=(1, 1, 0.0)), rounded]
    assert plans[0].body_space.buffer(1e-6).covers(plans[1].body_space)
    assert plans[1].body_space.area < plans[0].body_space.area - 0.05
    plan, cfg = plans[1], plans[1].config
    check_invariants(plan, cfg)
    assert plan.stats['body_fit']['jumps'] == [] and check_plan(plan)['body_out'] == []
    assert outside_room(plan, recorded_room(cfg, [shape], [], []), spin=cfg.spin_margin) == []
    # (the rectangle's plan, starting away from the corner by the dock too, gets further in than it did before that)
    assert max(p.y for p in plan.poses) > max(p.y for p in plans[0].poses) + 0.5
    assert check_plan(plan)['left_m2'] < check_plan(plans[0])['left_m2'] - 0.5


@pytest.mark.parametrize('corners, pieces', [(BODY, 1), (ROUNDED, 1), (NX60, 1), (MEASURED, 1), (WHEELS, 5)],
                         ids=['rectangle', 'rounded', 'nx60', 'measured', 'wheels'])
def test_driven_sweeps_the_outline(corners, pieces):
    """_driven: along an edge the body sweeps from where it was at the edge's start to where it was at its end, whatever
    its outline (the wheels' cut into pieces every line along the heading crosses once): what the body every mm along
    the edges covers (and turning at the points like there), a hair more between them (where a corner of it is the
    leftmost or rightmost)."""
    corners = PlannerConfig(robot_outline=corners).body_outline
    ring = [(0.0, 0.0), (1.0, 0.0), (1.4, 0.7), (0.2, 0.5)]
    swept = space._driven([ring], [corners])
    bodies = []
    for i, (a, b) in enumerate(zip(ring, ring[1:] + ring[:1])):
        h, n = math.atan2(b[1] - a[1], b[0] - a[0]), int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.001))
        turn = normalize_angle(math.atan2(ring[(i + 2) % 4][1] - b[1], ring[(i + 2) % 4][0] - b[0]) - h)
        m = int(math.ceil(abs(turn) / footprint.TURN_STEP))
        for x, y, yaw in [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, h) for k in range(n + 1)] + \
                [(b[0], b[1], h + turn * k / m) for k in range(1, m)]:
            c, s = math.cos(yaw), math.sin(yaw)
            bodies.append(Polygon([(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in corners]))
    sampled = unary_union(bodies)
    assert swept.is_valid and sampled.difference(swept).area < 1e-9 and swept.difference(sampled).area < 1e-4
    assert len(_rows(corners)) == pieces


def sticks_out(room, shape):
    """m the farthest point of shape lies out of room (0.5 mm short of it at most), worked out here on its own: how far
    the room round it has to grow to cover it."""
    x0, y0, x1, y1 = shape.bounds
    near, lo, hi = room.intersection(Polygon(rect(x0 - 1, y0 - 1, x1 + 1, y1 + 1))), 0.0, 1.0
    while hi - lo > 5e-4:
        lo, hi = (lo, 0.5 * (lo + hi)) if near.buffer(0.5 * (lo + hi), 32).covers(shape) else (0.5 * (lo + hi), hi)
    return lo


def as_planned(*args, **kw):
    """plan_coverage with every pose as planned (not only the poses the plan needs, handover._compact): the path the
    safety net's places in stats['body_fit'] are at (check_places), and the rest of the path's poses."""
    compact = rounds._compact
    rounds._compact = lambda plan: plan
    try:
        return plan_coverage(*args, **kw)
    finally:
        rounds._compact = compact


def check_places(plan, off):
    """Every place of stats['body_fit'] at the pose of the path as planned (off: without body_fit, the poses before
    turning on the spot, TURN_AHEAD, there too) its 'poses' say: where the body sticks out of body_space, or turning on
    the spot there (spin 1, the heading jumping from the pose before by more than SPIN) of it spin_margin smaller,
    anywhere on the last SPIN_BACK of the way in (its hull every 2 degrees, both ways round about a half turn), as far
    as they say (worked out here; of a pose the path gets to twice one of those, 0: less than half a mm)."""
    fit, fp, cfg = plan.stats['body_fit'], plan_footprint(plan), plan.config
    assert len(fit['poses']) == len(fit['places']) > 0

    def out(i):  # m the body sticks out at off.poses[i] (turning there where it does), spin
        p, q = off.poses[i], off.poses[i - 1]
        if i in off.section_starts or angle_diff(p.yaw, q.yaw) <= footprint.SPIN:
            return sticks_out(plan.body_space, fp.body(p.x, p.y, p.yaw)), 0
        dx, dy = footprint.SPIN_BACK * math.cos(q.yaw), footprint.SPIN_BACK * math.sin(q.yaw)
        turn = normalize_angle(p.yaw - q.yaw)
        hulls = [MultiPoint([c for x0, y0 in ((p.x, p.y), (p.x - dx, p.y - dy)) for c in fp.body(
            x0, y0, q.yaw + t * k / n).exterior.coords]).convex_hull
            for t in ((turn, turn - math.copysign(2 * math.pi, turn)) if abs(turn) > math.pi - footprint.TURN_STEP
                      else (turn,)) for n in [int(math.ceil(abs(t) / math.radians(2)))] for k in range(n + 1)]
        return sticks_out(plan.body_space.buffer(-cfg.spin_margin, 16), unary_union(hulls)), 1

    at: Dict[tuple, List[int]] = {}
    for i, p in enumerate(off.poses):
        at.setdefault((round(p.x, 3), round(p.y, 3), round(p.yaw, 3)), []).append(i)
    for (x, y, m), (px, py, yaw, d, spin) in zip(fit['places'], fit['poses']):
        assert [x, y] == pytest.approx([px, py], abs=0.0051) and m >= 0 and d >= 0  # (to cm)
        assert any(s == spin and abs(e - d) < 2.5e-3 for e, s in map(out, at[(px, py, yaw)]))


@pytest.mark.parametrize('deg', [0, 33, 101])
def test_body_fits_at_any_angle(deg):
    """Where the body would stick out the path goes another way, whatever the angle: nothing sticks out (also against
    the real edges worked out here on their own), nowhere does it jump, the rest of the path is as planned, and stats
    has every way in place, at the pose of the path as planned where the body sticks out the most there (check_places).
    Left: where the loops along the lines don't turn round a corner or get on their line without the body's rear or
    front swinging out, they get off it before the corner and back on after it (turning at a kink of more than SPIN
    the body keeps spin_margin further in, like on the spot)."""
    obstacles = [TREE, BED]
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=math.radians(deg), mop_up=False))  # (the net on its own)
    plan = plan_coverage(GARDEN, obstacles, cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg, obstacles)
    # without it: what sticks out are loops, spins and drives, the turns and lane ends fit on their own
    off = as_planned(GARDEN, obstacles, dataclasses.replace(cfg, body_fit=False), start=(1, 1, 0.0), end=(1, 1))
    report, before = check_plan(plan), check_plan(off)
    # (0.4 m2 of that: the dock by a corner of the garden, the outer loop starting in it where the mower can't turn, it
    # gets on after the corner from where it can, see bodyfit.FIT_SPOTS)
    assert report['body_out'] == [] and report['left_m2'] <= before['left_m2'] + 1.75
    assert outside_rooms(plan, cfg, [GARDEN], obstacles, [cfg.obstacle_margin] * 2, spin=0.05) == []
    assert plan.stats['body_fit']['jumps'] == [] and len(plan.section_starts) == 1
    out = before['body_out']
    assert {'x', 'y', 'yaw', 'kind'} == set(out[0]) and not [o for o in out if o['kind'] in ('turn', 'lane_end')]
    planned = {(p.x, p.y) for p in off.poses}
    # (a way between two pieces of loops is part of them where its centre stays where theirs may, handover._ring_ways)
    ways = [s for s in plan.segments if s.kind in (TRANSIT, PERIMETER) and s.maneuver == 'body']
    # (the drives' corners rounded, also into the ends of loops and lanes next to them, turn_radius at most)
    drives = prep(MultiPoint([(p.x, p.y) for s in plan.segments if s.kind == TRANSIT or s in ways
                              for p in plan.poses[s.start:s.end + 1]]).buffer(cfg.turn_radius + 1e-6))
    # (a loop's stretch further in where the body would stick out, loopfit.fit_rings: config.LOOP_IN[1] at most)
    loops = prep(MultiLineString([[(p.x, p.y) for p in off.poses[s.start:s.end + 1]] for s in off.segments
                                  if s.kind == PERIMETER and s.end > s.start]).buffer(config.LOOP_IN[1] + 1e-6))
    assert all((p.x, p.y) in planned or drives.contains(Point(p.x, p.y)) or
               s.kind == PERIMETER and loops.contains(Point(p.x, p.y)) for s in plan.segments
               if s.kind != TRANSIT and s not in ways for p in plan.poses[s.start:s.end + 1])
    fit = plan.stats['body_fit']
    assert fit['fixed'] == len(ways) > 0 and len(fit['places']) == fit['fixed'] + fit['left']
    assert fit['skipped_m'] == pytest.approx(sum(m for _, _, m in fit['places']), abs=0.01)
    check_places(plan, off)
    # (round the way in place, a pose it goes round. The way to the start and the one from the end: their places come
    # after the others')
    mid = ways[1 if ways[0].start == 0 else 0:len(ways) - (ways[-1].end == len(plan.poses) - 1)]
    for s, (x, y, _) in zip(mid, fit['places']):
        assert min(math.hypot(p.x - x, p.y - y) for p in plan.poses[s.start:s.end + 1]) < 4 * cfg.turn_radius
    lines = unary_union([Polygon(ring).exterior for ring in [GARDEN] + obstacles])
    assert all(lines.distance(Point(x, y)) < 0.3 for x, y, _ in fit['places'][fit['fixed']:])
    assert any('places left out' in w for w in plan.warnings) == (fit['left'] > 0)


def test_body_fits_through_narrow_gaps():
    """A table recorded 8 cm off the outline, a sunshade 18 cm: the body doesn't fit between the table and the outline,
    the loops go round both (where it doesn't fit at the table's corners the path goes another way, stats saying where
    and what that leaves out); between the sunshade and the outline it fits, the outermost loop goes through there
    (levels.body_levels)."""
    table, shade = rect(3, 5.0, 5, 5.92), circle(8, 5.47, 0.35, 16)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.3, narrow_parts='loops',
                               perimeter_passes=3))
    plan = plan_coverage(rect(0, 0, 10, 6), [table, shade], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg, [table, shade])
    report = check_plan(plan)
    assert report['body_out'] == [] and not any('poses outside' in h for h in report['hard'])
    fit = plan.stats['body_fit']
    assert fit['places'] and fit['skipped_m'] == pytest.approx(sum(m for _, _, m in fit['places']), abs=0.01)
    path = LineString([(p.x, p.y) for p in plan.poses])
    assert path.intersects(LineString([(8, 5.82), (8, 6)])) and not path.intersects(LineString([(4, 5.92), (4, 6)]))


def test_body_drives_through_the_area(monkeypatch):
    """Where a drive finds no way through the transit space (to a lane's end a little out of it, here by the right
    edge) it goes through the mowing area (_Route.go_to), with the body checked up to body_tolerance further out: no
    finding of check_plan, the body keeps the margins there (also against the real edges worked out here on their own).
    A drive's pose 1 cm further out than the space the mower may drive in is one. (Drives keeping 5 cm off the edges:
    farther off they find a way.)"""
    trees = [circle(4, 4, 0.4), circle(8, 4.3, 0.5)]
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, perimeter_passes=3, lane_overlap_passes=2,
                               transit_clearance=0.05))
    through = []
    drive_to = _Route.drive_to

    def drive_to_noted(self, target, heading, head=None, space=None, start=None):
        poses = drive_to(self, target, heading, head, space, start)
        if poses is not None and space is self.area and self.area is not self.transit:
            through.append(target)
        return poses

    monkeypatch.setattr(_Route, 'drive_to', drive_to_noted)
    plan = plan_coverage(rect(0, 0, 12, 8), trees, cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg, trees)
    assert through
    report = check_plan(plan)
    assert report['body_out'] == [] and not any('poses outside' in h for h in report['hard'])
    assert outside_rooms(plan, cfg, [rect(0, 0, 12, 8)], trees, [cfg.obstacle_margin] * 2) == []
    # (of the poses within the drives, not their ends, the one closest to that space's edge, moved 1 cm past it)
    near = [(plan.robot_space.boundary.distance(Point(plan.poses[i].x, plan.poses[i].y)), i)
            for s in plan.segments if s.kind == TRANSIT for i in range(s.start + 1, s.end)]
    i = min((d, i) for d, i in near if d > 1e-6)[1]
    p = plan.poses[i]
    q = nearest_points(plan.robot_space.boundary, Point(p.x, p.y))[0]
    d = math.hypot(q.x - p.x, q.y - p.y)
    poses = list(plan.poses)
    poses[i] = p._replace(x=q.x + 0.01 * (q.x - p.x) / d, y=q.y + 0.01 * (q.y - p.y) / d)
    report = check_plan(dataclasses.replace(plan, poses=poses))
    assert '1 poses outside the space the mower may drive in' in report['hard']


def test_body_fit_starts_later(monkeypatch):
    """Where nothing fits FIT_START after the plan's (a section's) start at most, it starts later instead of jumping
    there (or turning round, FIT_ROUND 0 here), the body fitting from there. At the plan's start, by the dock, that's no
    place left out: the mower drives to its first pose on its own. Where nothing else fits either (turning round,
    driving on) FIT_LATER after it at most, it starts later too, that a place left out. Places left out further on
    still are, with a warning. (Not starting elsewhere, see rings.START_CLEAR: as where the plan doesn't start with a
    loop. The loops as planned: trace.repaired drives the corner by the dock anew, the body fitting all along. The dock
    a little closer to the western edge: the loop starts on it, the corner right after. The outermost loop going round
    by the heading, loops_by_heading.)"""
    monkeypatch.setattr('mowbite_planner.planner.left_ends', lambda plan: plan)  # (_fit_body's own, see below)
    loops_by_heading(monkeypatch)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0))
    monkeypatch.setattr(bodyfit, 'FIT_ROUND', 0)
    monkeypatch.setattr(_Route, '_start_at', lambda self, poses, target: None)
    monkeypatch.setattr('mowbite_planner.rings.repaired', lambda poses, *args, **kw: (poses, 0, 0))
    # (nor the loops' repairs, loopfit.fit_rings: they'd go another way at other places either way)
    monkeypatch.setattr(_Route, 'loops_in', lambda self, places: {})
    monkeypatch.setattr(_Route, 'loops_on', lambda self, ends: {})
    plans = []
    for start in (0.0, FIT_START):
        monkeypatch.setattr(bodyfit, 'FIT_START', start)
        monkeypatch.setattr(bodyfit, 'FIT_LATER', start)
        plans.append(plan_coverage(GARDEN, [TREE, BED], cfg, start=(0.95, 1, 0.0), end=(1, 1)))
    jumped, later = (p.stats['body_fit'] for p in plans)
    assert len(jumped['jumps']) == len(plans[0].section_starts) - 1 > 0 and later['jumps'] == []
    assert jumped['left'] == len(jumped['jumps']) and any('places left out' in w for w in plans[0].warnings)
    assert len(plans[1].section_starts) == 1 and plans[1].poses[0] != plans[0].poses[0]
    assert plan_footprint(plans[1]).fits_pose(*plans[1].poses[0])
    assert later['left'] == 0 and not any('places left out' in w for w in plans[1].warnings)

    def planned(plan):  # (the path but for mop_up's moves at its end: they go where what's left is)
        end = min([s.start for s in plan.segments if s.maneuver == 'mop_up'] or [len(plan.poses) - 1])
        return path_length(plan.poses[:end + 1])
    assert planned(plans[1]) < planned(plans[0])
    # FIT_LATER further on: no jump there either, the start a place left out
    monkeypatch.setattr(bodyfit, 'FIT_START', 0.0)
    monkeypatch.setattr(bodyfit, 'FIT_LATER', FIT_LATER)
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(0.95, 1, 0.0), end=(1, 1))
    fit = plan.stats['body_fit']
    assert fit['jumps'] == [] and len(plan.section_starts) == 1 and fit['left'] == 1
    assert plan.poses[0] == plans[0].poses[plans[0].section_starts[1]]
    monkeypatch.setattr(bodyfit, 'FIT_START', FIT_START)  # (as for the later plan above)
    monkeypatch.setattr(bodyfit, 'FIT_LATER', FIT_START)
    # nothing tried for a place: those further on are left out, the path jumping over them, the start still isn't one
    monkeypatch.setattr(bodyfit, 'FIT_PLACE', (0, 0))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(0.95, 1, 0.0), end=(1, 1))
    fit = plan.stats['body_fit']
    assert plan.poses[0] == plans[1].poses[0] and fit['left'] == len(fit['jumps']) == len(plan.section_starts) - 1 > 0
    assert any('places left out' in w for w in plan.warnings)


def test_body_fit_drives_on_within_its_tries(monkeypatch):
    """With the ways tried for a place spent (FIT_TRIES 0) the safety net works out no drives on to the poses after a
    place (drive_on): they'd be turned down anyway (a wide body by sharp edges: 4482 for nothing, half the time)."""
    from mowbite_planner import route as route_module
    asked = []
    drive_to = route_module.Route.drive_to

    def counted(self, *args, **kw):
        asked.append(sys._getframe(1).f_code.co_name)
        return drive_to(self, *args, **kw)
    monkeypatch.setattr(route_module.Route, 'drive_to', counted)
    monkeypatch.setattr(bodyfit, 'FIT_TRIES', 0)
    monkeypatch.setattr(bodyfit, 'FIT_TRIES_M', 0.0)
    config._FITTED.clear()
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(0.95, 1, 0.0), end=(1, 1))
    assert plan.stats['body_fit']['left'] > 0 and 'drive_on' not in asked


def test_body_fit_jump_ways_through_turn_room(monkeypatch):
    """Review 19: where the path jumps within a section (nothing tried for a place here, FIT_TRIES 0), mower_logic turns
    on the spot where the section before ends and where the next one starts unchecked: a way from there to where the
    body turns whatever way it faces and one from there in, both checked (the sections ending and starting there, or a
    step off: the same place is one pose), else (no ways tried for them, FIT_ROUND 0) the
    place said, unchecked, and check_plan finding the turn there."""
    monkeypatch.setattr('mowbite_planner.planner.left_ends', lambda plan: plan)  # (_fit_body's own, see below)
    loops_by_heading(monkeypatch)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0))
    monkeypatch.setattr(_Route, '_start_at', lambda self, poses, target: None)
    monkeypatch.setattr('mowbite_planner.rings.repaired', lambda poses, *args, **kw: (poses, 0, 0))
    monkeypatch.setattr(bodyfit, 'FIT_TRIES', 0)
    monkeypatch.setattr(bodyfit, 'FIT_TRIES_M', 0.0)
    for tried in (FIT_ROUND, 0):
        monkeypatch.setattr(bodyfit, 'FIT_ROUND', tried)
        config._FITTED.clear()
        plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(0.95, 1, 0.0), end=(1, 1))
        fit, fp = plan.stats['body_fit'], plan_footprint(plan)
        room = fp.turning.anywhere.intersection(plan.transit_space)
        assert fit['left'] == len(fit['jumps']) == len(plan.section_starts) - 1 > 0
        out = check_plan(plan)['body_out']
        if tried:
            assert fit['unchecked'] == [] and out == [] and fit['fixed'] >= 2 * fit['left']
            for a in plan.section_starts[1:]:
                assert all(room.distance(Point(p.x, p.y)) < cfg.waypoint_spacing + 1e-3 for p in plan.poses[a - 1:a + 1])
            continue
        said = [a for a in plan.section_starts[1:] if any(
            room.distance(Point(p.x, p.y)) > 1e-3 for p in plan.poses[a - 1:a + 1])]
        assert said and [[round(plan.poses[a].x, 2), round(plan.poses[a].y, 2)] for a in said] == \
            fit['unchecked'][-len(said):]
        assert any("the body isn't checked" in w for w in plan.warnings)
        assert any(o['kind'] == 'spin' for o in out)
        assert all(min(math.hypot(o['x'] - plan.poses[a].x, o['y'] - plan.poses[a].y) for a in said) <= 1.0
                   for o in out)
        # (a plan whose sections a robot's arrives got to, starts.reached_starts: the ways over are its, not checked)
        assert check_plan(dataclasses.replace(plan, stats=dict(plan.stats, starts={})))['body_out'] == []


def test_body_fit_place_where_it_sticks_out_most():
    """A loop getting closer to the edge till it turns away (the body sticking out further and further, most turning on
    the spot at the corner, its rear corner swinging out 0.244 - 0.15 m): the path goes another way there, the place at
    the corner, not where it starts sticking out, stats['body_fit']['poses'] saying how far (Footprint.out_by of the
    worst of the poses there that don't fit) and that it turns on the spot there."""
    room = Polygon(rect(0, 0, 10, 10))
    transit, fp = TransitPlanner(room, 0.05), Footprint(room, BODY)
    route = _Route(PlannerConfig(**dict(MOWER, **NX60I)), transit, transit, None, None, None, fp)
    loop = join(straight(1, 9.45, 6, 9.85), straight(6, 9.85, 8, 8))
    poses, infos = bodyfit._assemble([PathSegment(PERIMETER, loop)])
    _, _, fit = bodyfit._fit_body(route, poses, infos)
    bad = fp.bad_poses(poses)
    worst = max(bad, key=lambda i: fp.out_by([(poses[i - 1], poses[i])])[0][0])
    corner = poses[worst]
    assert len(fit['places']) == len(fit['poses']) == 1 and (corner.x, corner.y) == pytest.approx((6, 9.85))
    assert worst != bad[0] and fit['places'][0][:2] == [6.0, 9.85]
    d = fp.out_by([(poses[worst - 1], corner)])[0][0]
    assert fit['poses'][0] == [6.0, 9.85, round(corner.yaw, 3), d, 1] and d == round(math.hypot(0.14, 0.2) - 0.15, 3)


def test_body_fit_path_ending_where_the_body_doesnt_fit():
    """The path's last poses running into the edge, none fitting after them: it ends before, a way from there to where
    the body turns whatever way it faces (else the end said unchecked), as where something fitting comes after them
    (Vollanalyse 2, planer01-geometrie-a F1)."""
    room = Polygon(rect(0, 0, 10, 10))
    transit, fp = TransitPlanner(room, 0.05), Footprint(room, BODY)
    route = _Route(PlannerConfig(**dict(MOWER, **NX60I)), transit, transit, None, None, None, fp)
    poses, infos = bodyfit._assemble([PathSegment(PERIMETER, straight(0.5, 5, 9.95, 5))])
    out, segments, fit = bodyfit._fit_body(route, poses, infos)
    assert fp.bad_poses(out) == []
    last = out[-1]
    assert fit['unchecked'] or fp.fits_turn(last.x, last.y, last.yaw, last.yaw + math.pi)


def test_body_ends_by_an_edge_all_along():
    """A lane along an edge, the turn at its end towards it: its arc doesn't fit anywhere along the lane, pulling the
    lane back makes no room for it. A long lane keeps its length (before: pulled back to its middle, 4 m of 8 unmowed),
    the turn finds another way; a short one is pulled back as before, so is one with room for the arc further in."""
    room = Polygon(rect(0, 0, 10, 10))
    fp = Footprint(room, BODY)
    cfg = PlannerConfig(**dict(MOWER, **NX60I))

    def ends(b, leave):
        s = body_ends(fp, cfg, Swath((1.0, 0.4), b, 0.0), 0.0, leave, lambda _: None)
        return s.a, s.b

    assert ends((9.0, 0.4), -1.0) == ((1.0, 0.4), (9.0, 0.4))
    assert ends((2.0, 0.4), -1.0) == ((1.0, 0.4), (1.5, 0.4))
    a, b = ends((9.9, 0.4), 1.0)  # (to the left: the arc fits short of the end)
    assert a == (1.0, 0.4) and 9.0 < b[0] < 9.9


def test_plan_starts_where_the_mower_gets_on(monkeypatch):
    """The dock by a corner of the garden: the outer loop doesn't start just before the corner (the body not fitting
    FIT_START after it, the path would start later, after the corner, mower_logic driving there and turning on the spot
    unchecked), but where a way in fits from where the mower turns whatever way it faces (rings.START_CLEAR): the plan
    starts there, the way getting onto the loop where it starts (nothing left out at the start), the corner driven
    another way like any other, none in the loop's first metre. Hardly more left unmowed than starting later there."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg, [TREE, BED])
    fit, p, way = plan.stats['body_fit'], plan.poses[0], plan.segments[0]
    assert plan_footprint(plan).turning.anywhere.distance(Point(p.x, p.y)) < 1e-6
    assert (way.kind, way.maneuver) in ((TRANSIT, 'body'), (PERIMETER, 'lead')) and fit['unchecked'] == []
    assert plan.segments[1].kind == PERIMETER and plan.segments[1].start == way.end
    start = plan.poses[way.end]
    first = plan.poses[way.end:plan.segments[1].end + 1]
    ahead = [q for q in first if math.hypot(q.x - start.x, q.y - start.y) < 1.0]  # (no corner right after the start)
    assert len(ahead) > 10 and max(angle_diff(q.yaw, start.yaw) for q in ahead) < math.radians(30)
    monkeypatch.setattr(_Route, '_start_at', lambda self, poses, target: None)
    later = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    assert later.poses[later.segments[0].end] != start
    assert check_plan(plan)['left_m2'] <= check_plan(later)['left_m2'] + 0.2


def test_lead_onto_the_first_loop(monkeypatch):
    """The outermost loop keeps no room for the body turned leadin.START_SWING either way (OpenMower takes a path on up
    to 20 deg off its first pose's heading): the plan starts with a way onto it (lead.way_onto) from where the body
    turns whatever way it faces, along the loop on its mowable side and easing onto it, the body turned START_SWING
    fitting its first START_SWUNG, turning LEAD_TURN a step at most; nothing more left unmowed for it."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0))
    plan = plan_coverage(rect(0, 0, 10, 6), [], cfg, start=(5, 1, 0.0), end=(5, 1))
    check_invariants(plan, cfg)
    first = plan.segments[0]
    assert first.kind == PERIMETER and first.maneuver == 'lead' and plan.segments[1].kind == PERIMETER
    assert first.source == plan.segments[1].source and plan.segments[1].start == first.end
    way, fp = plan.poses[first.start:first.end + 1], plan_footprint(plan)
    assert fp.turning.anywhere.distance(Point(way[0].x, way[0].y)) < 1e-6
    swing = Footprint(fp.space, footprint.swung(fp.corners, leadin.START_SWING))
    ahead = [p for k, p in enumerate(way) if path_length(way[:k + 1]) <= leadin.START_SWUNG]
    assert all(swing.fit(ahead)) and not all(swing.fit(plan.poses[first.end:first.end + 6]))
    assert max(angle_diff(a.yaw, b.yaw) for a, b in zip(way, way[1:])) <= leadin.LEAD_TURN + 1e-9
    assert check_plan(plan)['body_out'] == []
    monkeypatch.setattr(leadin, 'way_onto', lambda route, poses, side: [])
    plain = plan_coverage(rect(0, 0, 10, 6), [], cfg, start=(5, 1, 0.0), end=(5, 1))
    assert plain.segments[0].maneuver != 'lead'
    assert check_plan(plan)['left_m2'] <= check_plan(plain)['left_m2'] + 0.01
    assert not [w for w in plan.warnings + plain.warnings if 'way onto' in w]
    # (where none fits, from no pose of the loop: the plan says so, the start may swing the body out)
    monkeypatch.setattr(leadin, 'way_onto', lambda route, poses, side: None)
    none = plan_coverage(rect(0, 0, 10, 6), [], cfg, start=(5, 1, 0.0), end=(5, 1))
    assert none.segments[0].maneuver != 'lead' and [w for w in none.warnings if 'way onto' in w]


def test_path_cuts_where_openmower_gets_on_well(monkeypatch):
    """OpenMower takes a path on up to 20 deg off its first pose's heading and ends one up to 0.2 m short of its last
    pose: where the plan changes between loops and the rest within a section, the cut between its paths goes where the
    way is straight PIECE_STRAIGHT either side and the body turned PIECE_SWING either way fits from PIECE_STRAIGHT
    before it to PIECE_AFTER after it, within PIECE_REACH of the change (export._move_cuts). The poses the same."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.3))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    pieces = plan_pieces(plan)
    monkeypatch.setattr(export, '_move_cuts', lambda plan, runs: None)
    plain = plan_pieces(plan)
    assert len(pieces) == len(plain) and pieces[0][1] == 0 and pieces[-1][2] == len(plan.poses) - 1
    for (_, _, end), (_, start, _) in zip(pieces, pieces[1:]):
        assert start in (end, end + 1)
    P = plan.poses
    at = [path_length(P[:k + 1]) for k in range(len(P))]
    swing = Footprint(plan.body_space, footprint.swung(cfg.body_outline, export.PIECE_SWING))
    moved = 0
    for (o, a, b), (_, c, d) in zip(pieces, plain):
        if b == d:
            continue
        moved += 1
        assert abs(at[b] - at[d]) <= export.PIECE_REACH + 1e-9
        near = [k for k in range(len(P)) if abs(at[k] - at[b]) <= export.PIECE_STRAIGHT]
        heads = [P[near[0]].yaw]
        for k in near[1:]:
            heads.append(heads[-1] + math.remainder(P[k].yaw - P[k - 1].yaw, 2 * math.pi))
        assert max(heads) - min(heads) <= export.PIECE_BEND + 1e-9
        assert all(swing.fit([P[k] for k in range(len(P)) if -export.PIECE_STRAIGHT <= at[k] - at[b] <=
                              export.PIECE_AFTER]))
    assert moved > 0


def test_body_fit_late_start_left_out(monkeypatch):
    """Where the body doesn't fit at the plan's start (its first poses here) it starts later: a way from where the body
    turns whatever way it faces, closest to where it would start, gets it there with the body checked (getting from
    the dock to the path mower_logic doesn't check it), a place driven another way. Where none gets there from that
    point, one from another of those (FIT_SPOTS). Where no such way fits it starts later all the same and says where
    (unchecked, a warning), no place left out while that leaves FIT_START m of loops and lanes out at most. With more
    it's a place left out like any other, a warning saying so. (Not starting elsewhere, see rings.START_CLEAR: as where
    the plan doesn't start with a loop. The loops as planned: trace.repaired would drive the poses made not to fit
    here anew.)"""
    monkeypatch.setattr(_Route, '_start_at', lambda self, poses, target: None)
    monkeypatch.setattr(leadin, 'way_onto', lambda route, poses, side: [])
    monkeypatch.setattr('mowbite_planner.rings.repaired', lambda poses, *args, **kw: (poses, 0, 0))
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0))
    lawn, dock = rect(0, 0, 10, 6), (5, -0.3, 0.0)
    planned = plan_coverage(lawn, [], dataclasses.replace(cfg, body_fit=False), start=dock, end=dock[:2])
    fits_pose, fitting, fit = Footprint.fits_pose, Footprint.fitting, Footprint.fit
    is_free = TransitPlanner.is_free
    # (where it turns whatever way it faces closest to where it would start)
    room = plan_footprint(planned).turning.anywhere.intersection(planned.transit_space)
    q = nearest_points(room, Point(planned.poses[0].x, planned.poses[0].y))[0]
    # (lead 'other': no way gets there from that point, False: nor from any other, only that one tried)
    for gone, lead in itertools.product((0.5 * FIT_START, 3.0), (True, 'other', False)):
        k = next(k for k in range(len(planned.poses)) if path_length(planned.poses[:k + 1]) > gone)
        head = {(p.x, p.y, p.yaw) for p in planned.poses[:k]}  # the body doesn't fit there
        monkeypatch.setattr(Footprint, 'fits_pose', lambda fp, x, y, yaw: (x, y, yaw) not in head
                            and fits_pose(fp, x, y, yaw))
        monkeypatch.setattr(Footprint, 'fitting', lambda fp, poses: next(
            (n for n, p in enumerate(poses) if p in head or not fitting(fp, [p])), len(poses)))
        monkeypatch.setattr(Footprint, 'fit', lambda fp, poses, on_turn=False: [
            f and (p.x, p.y, p.yaw) not in head for f, p in zip(fit(fp, poses, on_turn), poses)])
        monkeypatch.setattr(TransitPlanner, 'is_free', lambda t, pts: (lead is True or all(
            math.hypot(x - q.x, y - q.y) > 1e-6 for x, y in pts)) and is_free(t, pts))
        monkeypatch.setattr(bodyfit, 'FIT_SPOTS', FIT_SPOTS if lead else 1)
        config._FITTED.clear()
        plan = plan_coverage(lawn, [], cfg, start=dock, end=dock[:2])
        fitted = plan.stats['body_fit']
        assert fitted['jumps'] == [] and len(plan.section_starts) == 1 and check_plan(plan)['body_out'] == []
        warned = [w for w in plan.warnings if "places left out where the body doesn't fit" in w or 'unchecked' in w or
                  "the body isn't checked" in w]
        if lead:
            p, way = plan.poses[0], plan.segments[0]
            room = plan_footprint(plan).turning.anywhere
            assert room.distance(Point(p.x, p.y)) < 1e-6 and way.kind == TRANSIT and way.maneuver == 'body'
            # (where it gets on the path: the pose as planned there, rounding a corner after the way the closest of
            # those within reach)
            e, reach = plan.poses[way.end], FIT_REACH[0 if lead is True else -1]
            near = [i for i in range(k, len(planned.poses)) if path_length(planned.poses[k:i + 1]) <= reach]
            j = min(near, key=lambda i: math.hypot(planned.poses[i].x - e.x, planned.poses[i].y - e.y))
            assert math.hypot(planned.poses[j].x - e.x, planned.poses[j].y - e.y) < (1e-9 if lead is True else 0.25)
            assert fitted['left'] == 0 and fitted['unchecked'] == [] and not warned
            assert (math.hypot(p.x - q.x, p.y - q.y) < 1e-6) == (lead is True)
            # (at the pose of those left out the body sticks out the most at: nowhere here, it fits but for this test,
            # the first of them. Getting on at a corner, the corner rounded after the way: up to there at most)
            m = path_length(planned.poses[:j + 1])
            assert fitted['places'][-1][:2] == [round(planned.poses[0].x, 2), round(planned.poses[0].y, 2)]
            if lead is True:
                assert fitted['places'][-1][2] == pytest.approx(m, abs=0.15)
            else:
                assert 0 < fitted['places'][-1][2] <= m + 0.15
            assert fitted['poses'][-1][3:] == [0.0, 0]
            continue
        p = planned.poses[k]
        assert plan.poses[0] == p and fitted['unchecked'] == [[round(p.x, 2), round(p.y, 2)]]
        assert any(f'({p.x:.2f}, {p.y:.2f}) the body isn\'t checked' in w for w in warned)
        if gone < FIT_START:
            assert fitted['left'] == 0 and len(warned) == 1
            continue
        first = planned.poses[0]
        assert fitted['left'] == 1 and len(warned) == 2
        assert fitted['places'][-1] == [round(first.x, 2), round(first.y, 2), pytest.approx(gone, abs=0.1)]
    config._FITTED.clear()


def test_body_fit_turns_round(monkeypatch):
    """A dead end narrowing to a point, too narrow to turn round in at its end without backing up: the path drives in
    only as far as it can still turn round and turns there, nowhere jumping, nothing sticking out (also against the real
    edges worked out here on their own), stats saying where and what that leaves out. (The outermost loop going round
    by the heading, loops_by_heading.)"""
    loops_by_heading(monkeypatch)
    shape = [(0, 0), (6, 0), (6, 3), (3.5, 3), (3.1, 9), (2.9, 9), (2.5, 3), (0, 3)]
    cfg = PlannerConfig(**dict(MOWER, **NX60I))
    plan = plan_coverage(shape, [], cfg, start=(1, 1, 0.0))
    check_invariants(plan, cfg)
    fit = plan.stats['body_fit']
    assert fit['jumps'] == [] and len(plan.section_starts) == 1 and fit['left'] == 0
    assert check_plan(plan)['body_out'] == [] and outside_rooms(plan, cfg, [shape], [], []) == []
    # (0.54 m between the lines at 6.5, the body's 0.4 and its margins: 1 m wide, room to turn round one way. Turning
    # it keeps spin_margin further off them, 0.1 m more: about 0.75 m further back, the way in counting too)
    assert 4.5 < max(p.y for p in plan.poses) < 6.0
    assert any(y > 4.0 and m > 0 for _, y, m in fit['places']) and any('driven another way' in w for w in plan.warnings)


# a sunshade recorded 11.6 cm off a table and the outline round them (part of a garden, simplified to 2 cm)
SHADE_LAWN = [(0.54, 9.5), (0.67, 10.24), (0.68, 10.47), (0.54, 11.0), (0.36, 11.97), (0.36, 12.86), (0.53, 13.65),
              (0.59, 13.85), (0.67, 14.0), (4.0, 14.0), (4.0, 9.5)]
SHADE_TABLE = [(3.17, 11.66), (3.61, 12.22), (3.65, 12.44), (3.63, 12.67), (3.57, 12.88), (3.35, 13.29), (3.17, 13.54),
               (2.99, 13.65), (2.66, 13.73), (2.33, 13.7), (2.11, 13.64), (1.67, 13.3), (1.33, 12.89), (1.29, 12.68),
               (1.29, 12.45), (1.4, 12.13), (1.67, 11.77), (2.05, 11.5), (2.47, 11.37), (2.8, 11.39)]
SHADE = [(1.51, 11.79), (1.33, 11.91), (1.12, 11.97), (0.91, 11.94), (0.81, 11.89), (0.69, 11.71), (0.65, 11.51),
         (0.68, 11.28), (0.8, 11.11), (0.98, 11.01), (1.19, 10.98), (1.29, 11.0), (1.47, 11.11), (1.58, 11.3),
         (1.6, 11.45), (1.55, 11.69)]
SHADE_MOWER = dict(FORWARD, perimeter_offset=0.05, blade_ahead=0.185, robot_width=0.41, robot_front=0.43,
                   robot_rear=0.18, narrow_parts='loops', lane_overlap_passes=2,
                   lane_spacing_mode='auto', fill_pattern='concentric', perimeter_passes=-1)


@pytest.mark.parametrize('away', [0.0, 0.1])
def test_body_gap_between_obstacles(away):
    """The sunshade 11.6 cm off the table, margins 4 cm: facing straight across the body (41 cm wide) has 3.6 cm to
    spare between their real edges, less than body_tolerance. The gap is closed, the loops go round both: the path
    doesn't go between them, nowhere does it jump, nothing sticks out (also against the real edges worked out here on
    their own). 10 cm further apart it goes between them."""
    a, b = nearest_points(Polygon(SHADE), Polygon(SHADE_TABLE))
    shade = [(x + away * (a.x - b.x) / a.distance(b), y + away * (a.y - b.y) / a.distance(b)) for x, y in SHADE]
    gap = LineString(nearest_points(Polygon(shade), Polygon(SHADE_TABLE)))
    cfg = PlannerConfig(**dict(SHADE_MOWER, edge_margin=0.04, obstacle_margin=0.04))
    plan = plan_coverage(SHADE_LAWN, [SHADE_TABLE, shade], cfg, start=(0.54, 9.5, 0.0), end=(0.54, 9.5))
    check_invariants(plan, cfg, [SHADE_TABLE, shade])
    assert plan.stats['body_fit']['jumps'] == [] and len(plan.section_starts) == 1
    assert check_plan(plan)['body_out'] == []
    assert outside_room(plan, recorded_room(cfg, [SHADE_LAWN], [SHADE_TABLE, shade], [0.04, 0.04])) == []
    assert LineString([(p.x, p.y) for p in plan.poses]).intersects(gap) == (away > 0)


@pytest.mark.parametrize('bulge, nav', [(True, False), (False, False), (True, True)])
def test_body_gap_to_the_edge(bulge, nav, monkeypatch):
    """A bed 13.5 cm off the edge (between the lines), margins 5 cm: the body facing straight across has 3.5 cm to
    spare between their real edges, less than body_tolerance (the loops' centres alone would still get through). The
    edge drawn out round the bed (bulge), the slot round half of it: the body can't follow the outermost loop through it
    (a slot like that took a long mower's whole outermost loop), the loops' levels close it, the loops go round the bed
    as round one on the edge. A short slot by a straight edge: going through leaves less, the path goes between. A
    navigation area beyond the edge there (reach_over): the body may reach over into it, the blade not (mkay 14.12.),
    so with the first loop 5 cm off the line (perimeter_offset 0) it's closed all the same. (The slots in the plan's
    space stay open, see plan_coverage.)"""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, edge_margin=0.05, obstacle_margin=0.05))
    lawn, bed = rect(0, 0, 10, 6), circle(5.0, 0.935, 0.8, 48)
    if bulge:
        bed = circle(5.0, 0.6, 0.8, 48)
        lawn = list(Polygon(lawn).union(Polygon(circle(5.0, 0.6, 0.935, 48))).exterior.coords)[:-1]
    plan = plan_coverage(lawn, [bed], cfg, start=(1, 3, 0.0), end=(1, 3),
                         reach_over=[rect(3.5, -1.0, 6.5, 0.05)] if nav else [])
    check_invariants(plan, cfg, [bed])
    assert plan.stats['body_fit']['jumps'] == [] and check_plan(plan)['body_out'] == []
    closed = bulge
    assert plan.stats['edge_slots'] == 0
    low = 0.6 - 0.8 if bulge else 0.135
    slot = LineString([(5.0, low - 0.135), (5.0, low)])
    assert LineString([(p.x, p.y) for p in plan.poses]).intersects(slot) != closed
    if nav:
        assert check_plan(plan)['blade_over'] == []
        return
    # (the other way, without the navigation area: through it, or closed, what each leaves of the lawn as drawn)
    if closed:
        monkeypatch.setattr('mowbite_planner.levels._follows', lambda *args: True)
    other = _plan_coverage(lawn, [bed], cfg, start=(1, 3, 0.0), end=(1, 3), edge_slots=not closed)
    lawn_left = (other if closed else plan).free_space
    # (the plan's lawn is the map's as drawn, the slot open either way)
    assert plan.free_space.equals(lawn_left) and plan.stats['area'] == pytest.approx(lawn_left.area)

    def left(p):
        return sum(g.area for g in polygons(lawn_left.difference(swept_area(p, cfg.mower_width, 0.01)))
                   if g.area >= 0.02)

    assert left(plan) < left(other)


@pytest.mark.parametrize('gap', [0.08, 0.10])
def test_body_gap_to_the_edge_closer(gap):
    """A bed closer to the edge than the loops' centres keep off both (no way between them anyway): the slot by it is
    closed all the same (edge_slots; plan_coverage leaves that to the loops' levels), the wedges either side of where
    it comes closest with it, which the loops would run into and get left out of where the body can't follow (a bed
    10 cm off a curved edge: 18 m of loops left out)."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, edge_margin=0.05, obstacle_margin=0.05))
    lawn, bed = rect(0, 0, 10, 6), circle(5.0, 0.8 + gap, 0.8, 48)
    closed = _plan_coverage(lawn, [bed], cfg, start=(1, 3, 0.0), end=(1, 3), edge_slots=True)
    opened = _plan_coverage(lawn, [bed], cfg, start=(1, 3, 0.0), end=(1, 3))
    assert closed.stats['edge_slots'] == 1 and opened.stats['edge_slots'] == 0
    assert check_plan(closed)['left_m2'] < check_plan(opened)['left_m2']


def test_turn_radius_zero():
    """turn_radius 0 with the body checked: on the spot at the lanes' ends, lane after lane, every other curve ZERO_TURN
    wide, the plan of turn_on_spot and lane_order snake (all on the spot a long front by the edges wouldn't fit: whole
    loops were left out). Without the body as set."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0))
    lawn, bed = rect(0, 0, 10, 6), rect(4, 2, 6, 3)
    zero = plan_coverage(lawn, [bed], dataclasses.replace(cfg, turn_radius=0.0), start=(1, 1, 0.0))
    spot = plan_coverage(lawn, [bed], dataclasses.replace(cfg, turn_radius=ZERO_TURN, turn_on_spot=True,
                                                          lane_order='snake', turn_radius_auto=False),
                         start=(1, 1, 0.0))
    assert zero.poses == spot.poses and zero.config.turn_radius == ZERO_TURN and zero.config.turn_on_spot
    bare = dict(FORWARD, angle=0.0, turn_radius=0.0)
    assert plan_coverage(lawn, [bed], PlannerConfig(**bare), start=(1, 1, 0.0)).config.turn_radius == 0.0


def test_loop_round_tight_tip(monkeypatch):
    """A tip too tight for a long front: the loop is driven anew there where the body fits (trace.py), hardly anything
    left with loop_round's arcs (0.3 m2 without them, the outermost loop keeping edge_margin at the tip, mkay
    10.11.)."""
    nose = [(0.6, 0.06), (0.55, 0.16), (0.35, 0.23), (0.0, 0.26), (-0.12, 0.23), (-0.21, 0.1), (-0.21, -0.1),
            (-0.12, -0.23), (0.0, -0.26), (0.35, -0.23), (0.55, -0.16), (0.6, -0.06)]
    # a neck going up from the lawn, its east edge meeting the curve over its top at a sharp tip
    neck = [(0, 0), (6.5, 0), (6.5, 2.0), (5.32, 2.0), (2.1, 5.45), (1.8, 5.35), (1.45, 5.15), (1.15, 5.0),
            (1.0, 4.6), (1.0, 2.0), (0, 2.0)]
    cfg = PlannerConfig(edges='recorded', turn_radius=0.0, mower_width=0.3, blade_ahead=0.225, perimeter_passes=3,
                        robot_outline=nose, lane_order='skip', perimeter_offset=0.0)
    plan = plan_coverage(neck, [], cfg, start=(0.5, 0.5, 0.0))
    monkeypatch.setattr('mowbite_planner.loopfit.LOOP_ROUND', ())
    without = plan_coverage(neck, [], cfg, start=(0.5, 0.5, 0.0))
    report, before = check_plan(plan), check_plan(without)
    assert report['body_out'] == [] and before['body_out'] == []
    # (mop_up takes none of what's left here: not worth the way, complete.PER_M)
    assert report['left_m2'] < 0.07 and before['left_m2'] < 0.35


def test_loop_round_where_beds_meet_the_edge(monkeypatch):
    """Beds by a round edge, the slots by them open or closed: the outermost loop's sharp corners onto the beds driven
    anew where the body fits (trace.py), little of it left out and unmowed, however many arcs loop_round tries (the
    wedges between a bed and the edge where the further loops' levels are rounded near the islands, levels.RING_TIP,
    stay the completion stage's: 0.9 m2 here without it, 0.85 with it; 1.0 since the safety net keeps spin_margin
    where the way turns as a turn does, stage 8; 1.34 since the outermost loop keeps the margins like the others, mkay
    10.11.)."""
    lawn = [(1.96, 6.72), (1.99, 7.14), (2.06, 7.57), (2.16, 8.03), (2.3, 8.48), (2.47, 8.88), (2.69, 9.23),
            (2.94, 9.54), (3.23, 9.81), (3.56, 10.02), (3.93, 10.19), (4.34, 10.32), (4.79, 10.4), (5.27, 10.44),
            (6.63, 10.44), (7.69, 10.4), (8.24, 10.34), (8.46, 10.3), (8.65, 10.26), (8.81, 10.19), (8.95, 10.09),
            (9.07, 9.95), (9.16, 9.77), (9.24, 9.56), (9.29, 9.31), (9.33, 9.03), (9.34, 8.71), (9.33, 8.35),
            (9.25, 7.55), (9.13, 6.78), (8.99, 6.06), (8.82, 5.39), (8.62, 4.78), (8.5, 4.5), (8.37, 4.24), (8.22, 4.0),
            (8.03, 3.79), (7.81, 3.61), (7.56, 3.46), (7.28, 3.34), (6.98, 3.25), (6.64, 3.19), (6.28, 3.15),
            (5.88, 3.14), (5.48, 3.16), (5.1, 3.2), (4.74, 3.27), (4.39, 3.36), (4.06, 3.48), (3.75, 3.62),
            (3.46, 3.79), (3.19, 3.98), (2.94, 4.19), (2.7, 4.43), (2.49, 4.69), (2.31, 4.98), (2.17, 5.28),
            (2.07, 5.61), (2.0, 5.96), (1.96, 6.33)]
    beds = [[(2.99, 4.7), (3.38, 4.94), (3.38, 5.32), (3.42, 5.52), (2.64, 5.74), (2.43, 5.42), (2.47, 4.92)],
            [(6.58, 4.36), (5.35, 3.37), (4.44, 4.49), (5.67, 5.48)],
            [(8.55, 6.74), (7.46, 6.31), (7.78, 5.49), (8.87, 5.92)]]
    body = ((0.44, 0.048), (0.407, 0.139), (0.376, 0.174), (0.204, 0.201), (0.021, 0.215), (-0.08, 0.214),
            (-0.145, 0.179), (-0.19, 0.056), (-0.19, -0.056), (-0.145, -0.179), (-0.08, -0.214), (0.021, -0.215),
            (0.204, -0.201), (0.376, -0.174), (0.407, -0.139), (0.44, -0.048))
    cfg = PlannerConfig(mower_width=0.18, blade_ahead=0.185, robot_outline=body, edges='recorded',
                        perimeter_offset=0.05, turn_radius=0.25, lane_spacing_mode='fixed', overlap=0.15,
                        perimeter_passes=4, angle=0.4, mop_up=False)
    dock = (2.94, 10.21, 2.38)
    for slots in (False, True):
        plan = _plan_coverage(lawn, beds, cfg, start=dock, end=dock[:2], edge_slots=slots)
        report = check_plan(plan)
        # (the slots closed in free: the outermost loop keeping edge_margin round them, 15 m of it to the safety net)
        most = 16.0 if slots else 5.0
        assert (plan.stats['edge_slots'] > 0) == slots and plan.stats['body_fit']['skipped_m'] < most
        assert report['body_out'] == [] and report['left_m2'] < 1.4
    monkeypatch.setattr('mowbite_planner.loopfit.LOOP_ROUND_TRIES', LOOP_ROUND_TRIES // 4)
    fewer = _plan_coverage(lawn, beds, cfg, start=dock, end=dock[:2], edge_slots=True)
    assert fewer.stats['body_fit']['skipped_m'] < 16.0


def test_loop_on_past_its_start():
    """_loop_ends: what a place of _fit_body leaves out of a loop's start and of its end (not of its middle, nothing of
    a loop it leaves out all of). loops_on: the loop goes on past its start by as much as it's told, along itself
    (what's left out where it gets onto it is mowed at its end), the drive from there to the next loop anew, arriving
    the way that one starts; loops_back puts both back."""
    space = TransitPlanner(Polygon(rect(0, 0, 10, 6)), 0.05)
    cfg = PlannerConfig(**dict(FORWARD, turn_on_spot=True))
    route = _Route(cfg, space, space, (1.0, 1.0), 0.0, None)
    for ring in (rect(2, 2, 4, 4)[::-1], rect(6, 2, 8, 4)[::-1]):  # (round two beds, holes come cw)
        route.drive_ring(ring, True)
    assert [(s.kind, s.source) for s in route.segments] == [(PERIMETER, 'loop-0'), (TRANSIT, 'loop-1'),
                                                             (PERIMETER, 'loop-1')]
    poses, infos = bodyfit._assemble(route.segments)
    (s, e), (s1, e1) = (infos[0].start, infos[0].end), (infos[2].start, infos[2].end)
    ends = bodyfit._loop_ends(poses, infos, [(s, s + 10), (e - 5, e + 3), (s1 + 10, s1 + 20), (s1 - 2, e1 + 2)],
                              route.loop_side)
    assert ends == {'loop-0': pytest.approx(path_length(poses[s:s + 11]) + path_length(poses[e - 6:e + 1]))}
    loop, drive, then = route.segments
    were, way = list(loop.poses), list(drive.poses)
    before = route.loops_on({'loop-0': 1.0})
    assert sorted(before) == [0, 1]
    more = loop.poses[len(were):]
    assert more == were[1:len(more) + 1]
    assert 1.0 <= path_length(were[:len(more) + 1]) < 1.0 + cfg.waypoint_spacing + 1e-9
    assert drive.poses[0] == loop.poses[-1] and same_position(drive.poses[-1], way[-1])
    assert angle_diff(drive.poses[-1].yaw, then.poses[0].yaw) < 1e-9
    assert route.loops[0] == [(p.x, p.y) for p in loop.poses]
    route.loops_back(before)
    assert loop.poses == were and drive.poses == way and route.loops[0] == [(p.x, p.y) for p in were]


def test_spin_margin_kept():
    """Turning on the spot the body keeps spin_margin further off the real edges than the margins (worked out here on
    their own), anywhere on the last SPIN_BACK of the way in, where OpenMower's FTC turns: round the sunshade and the
    table, nowhere jumping, nothing sticking out. With spin_margin 0 it turns closer to them than that."""
    cfg = PlannerConfig(**dict(SHADE_MOWER, edge_margin=0.04, obstacle_margin=0.04))
    room = recorded_room(cfg, [SHADE_LAWN], [SHADE_TABLE, SHADE], [0.04, 0.04])
    plans = [plan_coverage(SHADE_LAWN, [SHADE_TABLE, SHADE], dataclasses.replace(cfg, spin_margin=m),
                           start=(0.54, 9.5, 0.0), end=(0.54, 9.5)) for m in (cfg.spin_margin, 0.0)]
    for plan in plans:
        check_invariants(plan, plan.config, [SHADE_TABLE, SHADE])
        assert plan.stats['body_fit']['jumps'] == [] and check_plan(plan)['body_out'] == []
        assert outside_room(plan, room) == []
    assert cfg.spin_margin == 0.05 and outside_room(plans[0], room, spin=0.05) == []
    assert outside_room(plans[1], room, spin=0.05)


def test_turns_keep_spin_margin():
    """All along the turns between lanes (turn_poses) the body keeps spin_margin further off the real edges than the
    margins (worked out here on their own), where the mower keeps less exactly to its path than going straight; with
    spin_margin 0 they come up to the margins."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0))
    room = recorded_room(cfg, [GARDEN], [TREE, BED], [cfg.obstacle_margin] * 2)
    off = []
    for m in (cfg.spin_margin, 0.0):
        plan = plan_coverage(GARDEN, [TREE, BED], dataclasses.replace(cfg, spin_margin=m), start=(1, 1, 0.0),
                             end=(1, 1))
        fp, turns = plan_footprint(plan), turn_poses(plan)
        assert len(turns) > 1000
        off.append(min(room.boundary.distance(fp.body(p.x, p.y, p.yaw)) for p in (plan.poses[i] for i in turns)))
    assert cfg.spin_margin == 0.05 and off[0] > 0.05 - 1e-3 and off[1] < 0.01


@pytest.mark.parametrize('spin', [0.05, 0.15])
def test_turns_from_the_way_keep_spin_margin(spin):
    """Where the path turns as a turn does (drive.turning: 90 degrees within 0.3 m, as the measuring tools find it), on
    the loops only turning on the spot, the body keeps spin_margin (but BODY_OUT) further off the edges of its space:
    the drives into the lanes and the safety net's ways too, a bigger spin_margin as well (it kept none on some of
    those, stage 8)."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, spin_margin=spin))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    fp, poses = Footprint(plan.body_space, cfg.body_outline, spin), plan.poses
    ring = [False] * len(poses)
    for s in plan.segments:
        if (s.kind == PERIMETER or s.maneuver == 'ring') and s.maneuver != 'mop_up':
            ring[s.start:s.end + 1] = [True] * (s.end + 1 - s.start)
    turn = [False] * len(poses)
    for a, b in zip(plan.section_starts, plan.section_starts[1:] + [len(poses)]):
        turn[a:b] = turning(poses[a:b]).tolist()
    at = [i for i in range(1, len(poses)) if turn[i] and (not ring[i] or on_spot(poses, i)) and
          i not in plan.section_starts]
    assert len(at) > 500
    out = fp.out_by([(poses[i - 1], poses[i]) for i in at], on_turn=True)
    assert max(d for d, _ in out) <= BODY_OUT, [(i, d) for i, (d, _) in zip(at, out) if d > BODY_OUT][:5]


@pytest.mark.parametrize('corners', [NX60, MEASURED, WHEELS], ids=['nx60', 'measured', 'wheels'])
def test_robot_outline_kept_off_the_edges(corners):
    """With the body's outline (robot_outline) round the sunshade and the table: nowhere jumping, nothing sticking out,
    the margins kept off the real edges (worked out here on their own with that outline), turning on the spot
    spin_margin further off them; stats has every way in place at the pose where the body sticks out the most there,
    as far as it does (check_places)."""
    cfg = PlannerConfig(**dict(SHADE_MOWER, edge_margin=0.04, obstacle_margin=0.04, robot_outline=corners))
    ends = dict(start=(0.54, 9.5, 0.0), end=(0.54, 9.5))
    plan = plan_coverage(SHADE_LAWN, [SHADE_TABLE, SHADE], cfg, **ends)
    check_invariants(plan, cfg, [SHADE_TABLE, SHADE])
    assert plan.stats['body_fit']['jumps'] == [] and check_plan(plan)['body_out'] == []
    room = recorded_room(cfg, [SHADE_LAWN], [SHADE_TABLE, SHADE], [0.04, 0.04])
    assert outside_room(plan, room, spin=cfg.spin_margin) == []
    check_places(plan, as_planned(SHADE_LAWN, [SHADE_TABLE, SHADE], dataclasses.replace(cfg, body_fit=False), **ends))


# the south end of a path (part of a garden's outline, simplified to 1 cm), too narrow at its end to turn round in
PATH_END = [(6.809, -4.12), (6.631, -4.748), (6.553, -4.971), (6.358, -5.828), (6.239, -6.169), (6.083, -6.829),
            (5.968, -7.125), (5.875, -7.465), (5.825, -7.915), (5.729, -8.381), (5.544, -8.883), (5.352, -9.856),
            (5.249, -10.178), (5.131, -10.633), (4.868, -11.356), (4.874, -11.459), (4.841, -11.58), (4.787, -11.678),
            (4.717, -11.897), (4.325, -12.735), (4.247, -12.814), (4.15, -12.846), (3.92, -12.877), (3.806, -12.852),
            (3.734, -12.778), (3.73, -12.671), (3.839, -12.144), (3.957, -11.963), (4.121, -11.539), (4.343, -10.892),
            (4.434, -10.565), (4.659, -9.941), (4.787, -9.32), (4.991, -8.654), (5.402, -7.768), (5.467, -7.563),
            (5.515, -7.12), (5.599, -6.808), (5.615, -6.69), (5.687, -6.013), (5.694, -5.768), (5.932, -4.71),
            (5.925, -4.491), (5.967, -4.188), (5.973, -4.0), (6.881, -4.0)]


def test_body_fit_turns_round_further_to_the_side():
    """Where the loops go round the end of the path a front rounded a little fits facing their way closer to its edge
    than it turns round there: where nothing else fits the path turns round further to the side, nowhere jumping,
    nothing sticking out (also against the real edges worked out here on their own)."""
    cfg = PlannerConfig(**dict(SHADE_MOWER, fill_pattern='lanes', perimeter_passes=3, edge_margin=0.04,
                               obstacle_margin=0.04, robot_outline=rounded(0.41, 0.43, 0.18, 0.15)))
    plan = plan_coverage(PATH_END, [], cfg, start=(5.973, -4.3, -1.57), end=(5.973, -4.3))
    check_invariants(plan, cfg)
    assert plan.stats['body_fit']['jumps'] == [] and len(plan.section_starts) == 1
    assert check_plan(plan)['body_out'] == []
    assert outside_room(plan, recorded_room(cfg, [PATH_END], [], []), spin=cfg.spin_margin) == []


def test_body_fit_drives_on(monkeypatch):
    """A strip between a table and the outline, closed at its end by a sunshade: where the body doesn't get round
    there and no other way fits nor turning round, the path drives on (through the transit space) to where it fits
    again instead of jumping there, nothing sticking out (also against the real edges worked out here on their own),
    getting back on at the first pose it gets to of every FIT_STEP[-1] m (FIT_ON). Trying twice as far each time from
    the place on (FIT_ON 0) it gets back on further round the loop, more of it left out, more unmowed (the loops not
    going on past their start for what's left out of them there, _Route.loops_on: FIT_ON's own). The outermost loop
    going round by the heading (loops_by_heading). Without mop_up, that mows what either leaves."""
    monkeypatch.setattr(_Route, 'loops_on', lambda self, ends: {})
    loops_by_heading(monkeypatch)
    lawn, obstacles = rect(0, 0, 5.3, 4.9), [rect(0.28, 2.7, 1.82, 3.86), circle(0.42, 2.25, 0.33, 16)]
    cfg = PlannerConfig(**dict(SHADE_MOWER, edge_margin=0.05, obstacle_margin=0.05, angle=math.radians(30),
                               mop_up=False))
    plan = plan_coverage(lawn, obstacles, cfg, start=(5.0, 0.3, 1.6), end=(5.0, 0.3))
    check_invariants(plan, cfg, obstacles)
    fit, report = plan.stats['body_fit'], check_plan(plan)
    assert fit['jumps'] == [] and len(plan.section_starts) == 1 and fit['fixed'] > 0
    assert report['body_out'] == []
    assert outside_rooms(plan, cfg, [lawn], obstacles, [0.05, 0.05]) == []
    monkeypatch.setattr(bodyfit, 'FIT_ON', 0.0)
    doubled = plan_coverage(lawn, obstacles, cfg, start=(5.0, 0.3, 1.6), end=(5.0, 0.3))
    fitted, checked = doubled.stats['body_fit'], check_plan(doubled)
    assert fitted['jumps'] == [] and checked['body_out'] == []
    assert fit['skipped_m'] < fitted['skipped_m'] and report['left_m2'] < checked['left_m2']


def test_workers_plan_the_same():
    """With processes of their own (set_workers) the same plan: a bed 0.1 m from the edge leaves a slot too narrow for
    the body, the plans with it closed and open made at once; lane_spacing_mode auto with the widest and the second
    spacing planned at once."""
    args = (rect(0, 0, 10, 8), [rect(0.1, 3, 1.3, 4)], PlannerConfig(**MOWER, **NX60I))
    auto = (args[0], args[1], PlannerConfig(**MOWER, **NX60I, lane_spacing_mode='auto'))
    alone = [plan_coverage(*a, start=(5, 1, 0.0)) for a in (args, auto)]
    try:
        planner.set_workers(2)
        together = [plan_coverage(*a, start=(5, 1, 0.0)) for a in (args, auto)]
    finally:
        planner.set_workers(0)
    assert space._edge_slot_count(args[0], args[1], args[2], (), (), (), ()) == 1
    for one, other in zip(together, alone):
        assert [(p.x, p.y, p.yaw) for p in one.poses] == [(p.x, p.y, p.yaw) for p in other.poses]
        assert one.stats['edge_slots'] == other.stats['edge_slots'] and one.stats['chosen'] == other.stats['chosen']


def test_workers_plan_at_the_lowest_priority():
    """The pool's processes plan at nice 19 (POOL_NICE), this one as it was."""
    before = os.nice(0)
    try:
        planner.set_workers(1)
        assert pool._pool().submit(os.nice, 0).result(60) == pool.POOL_NICE == 19
    finally:
        planner.set_workers(0)
    assert os.nice(0) == before


def test_the_pool_ends_with_its_parent():
    """The process planning killed: the pool's end too, the one at a plan and the idle one (each of them keeps stdout
    open, run waits for that)."""
    code = '''if True:
        import os, signal, sys, timeit
        sys.path.insert(0, sys.argv[1])
        from mowbite_planner import pool
        pool.set_workers(2)
        busy = pool._pool().submit(timeit.timeit, 'pass', number=10 ** 10)
        assert pool._pool().submit(divmod, 7, 2).result(60) == (3, 1)
        print(len(pool._pool()._processes), busy.running(), flush=True)
        os.kill(os.getpid(), signal.SIGKILL)'''
    folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
    done = subprocess.run([sys.executable, '-c', code, folder], stdout=subprocess.PIPE, timeout=30)
    assert done.stdout.split() == [b'2', b'True'] and done.returncode == -9


def test_a_broken_pool_is_replaced():
    """A process of the pool died while it was idle: the next plan goes to a new pool, not to this process."""
    try:
        planner.set_workers(1)
        old = pool._pool()
        assert old.submit(divmod, 7, 2).result(60) == (3, 1)
        for process in list(old._processes.values()):
            process.terminate()
            process.join(10)
        until = time.monotonic() + 10
        while not old._broken and time.monotonic() < until:
            time.sleep(0.05)
        assert old._broken
        future = pool.later(divmod, 7, 2)
        assert future.result(60) == (3, 1) and pool._POOL is not None and pool._POOL is not old
        assert all(p.is_alive() for p in pool._POOL._processes.values())
    finally:
        planner.set_workers(0)


def test_stopped_planning():
    """A planning stopped from outside (progress.stoppable) ends with Stopped at its next step, in this thread and with
    processes of its own (those at its plans ended); the same planned after is the plan planned without it."""
    args = (rect(0, 0, 10, 8), [rect(0.1, 3, 1.3, 4)], PlannerConfig(**MOWER, **NX60I, lane_spacing_mode='auto'))
    alone = plan_coverage(*args, start=(5, 1, 0.0))
    looks = []

    def stop():
        looks.append(time.perf_counter())
        return len(looks) > 3

    with stoppable(stop), pytest.raises(Stopped):
        plan_coverage(*args, start=(5, 1, 0.0))
    assert len(looks) in (4, 5)  # (a plan in this thread hands it on in its future: one look more, the next one's)
    processes = []

    def handed():
        if pool._HANDED and not processes:
            processes.extend(pool._POOL._processes.values())
        return bool(pool._HANDED)

    try:
        planner.set_workers(2)
        with stoppable(handed), pytest.raises(Stopped):
            plan_coverage(*args, start=(5, 1, 0.0))
        for process in processes:
            process.join(10)
        assert processes and not any(p.is_alive() for p in processes) and pool._POOL is None
        again = [plan_coverage(*args, start=(5, 1, 0.0))]
    finally:
        planner.set_workers(0)
    again.append(plan_coverage(*args, start=(5, 1, 0.0)))
    for plan in again:
        assert [(p.x, p.y, p.yaw) for p in plan.poses] == [(p.x, p.y, p.yaw) for p in alone.poses]
        assert plan.stats['chosen'] == alone.stats['chosen']


def test_body_rounded_corners():
    """robot_front_width and robot_rear_width round the rectangle's corners off (a quarter circle each, half what it's
    narrower than robot_width): as long and wide as before, smaller, never inside the circles (the body no smaller
    than it says). Without them the rectangle as it was; wider than the body: an error."""
    square = PlannerConfig(**NX60I)
    assert square.body_outline == ((0.43, 0.2), (-0.14, 0.2), (-0.14, -0.2), (0.43, -0.2))
    for front, rear in ((0.10, None), (0.10, 0.12), (0.0, 0.40)):
        cfg = PlannerConfig(**NX60I, robot_front_width=front, robot_rear_width=rear)
        shape = Polygon(cfg.body_outline)
        assert shape.is_valid and shape.exterior.is_ccw and shape.bounds == Polygon(square.body_outline).bounds
        assert shape.area < Polygon(square.body_outline).area
        r = 0.2 - 0.5 * front
        arc = [(0.43 - r + r * math.cos(a), 0.2 - r + r * math.sin(a))
               for a in (0.5 * math.pi * k / 49 for k in range(50))]
        assert all(shape.buffer(1e-9).covers(Point(p)) for p in arc)
        assert not shape.covers(Point(0.43 - 0.1 * r, 0.2 - 0.1 * r))  # (the square corner's gone)
    with pytest.raises(PlanningError, match='robot_front_width'):
        PlannerConfig(**NX60I, robot_front_width=0.5).validate()


@pytest.mark.parametrize('off', [0.08, -0.08])
def test_island_by_the_edge_blade_to_the_side(off):
    """More loops round the islands than along the outline (none here): an island 0.25 m from the edge gets its ring
    round it and that strip of edge. With the blade off to the side the centre runs that far outside the ring, past
    the edge: those rings are left out like the first one by the edge, nothing driven outside the space for the
    centre (the body checked or not)."""
    for body in ({}, dict(NX60I, body_fit=False)):
        cfg = PlannerConfig(mower_width=0.18, perimeter_passes=0, obstacle_passes=2, blade_offset=off, **body)
        plan = plan_coverage(rect(0, 0, 10, 8), [rect(0.25, 3, 1.25, 4)], cfg, start=(5, 1, 0.0))
        assert not [h for h in check_plan(plan)['hard'] if 'outside' in h]


def test_union_of_a_polygon_crossing_itself():
    """union() repairs what GEOS can't unite: a figure eight (as GEOS now and then buffers a way crossing itself, the
    union of a garden's swept area fails on it) becomes its two loops, nothing of either lost."""
    eight = Polygon([(0, 0), (2, 2), (2, 0), (0, 2)])
    square = Polygon(rect(0.5, 0.5, 1.5, 1.5))
    assert not eight.is_valid
    got = union([eight, square])
    assert got.is_valid and math.isclose(got.area, 2.5) and got.covers(Point(0.2, 1.0)) and got.covers(Point(1.8, 1.0))


def test_body_fit_drives_on_not_too_far(monkeypatch):
    """A rectangle body (its front corners square) in a benchmark's garden of hard bits (the main zone of
    RTK_Planner_Ultimate_Benchmark_v2: points twice, a 2 cm spike, a 23 degree spike, an hourglass, a horseshoe, a dead
    end, round trees 0.32 m apart; the points as OpenMower keeps them, float32): where the outermost loop got into the
    23 degree spike's tip nothing fit, and driving on got back onto the path only some 140 m further on, the outer loops
    all left out in between. Driving on leaves FIT_ON_MAX m of loops and lanes out at most (with the loops' levels from
    the body no place there comes near that any more: shown with a limit of 4 m), turning round further to the side
    instead, less left out, no jump. (The outermost loop going round by the heading, loops_by_heading.)"""
    def kept(pts):
        return [tuple(struct.unpack('f', struct.pack('f', v))[0] for v in p) for p in pts]

    zone = [(0.0, 0.0), (0.0, 0.0), (4.0, 0.0), (8.0, 0.0), (8.01, -0.02), (8.02, 0.0), (12.0, 0.0), (18.0, 0.0),
            (12.0, 2.5), (12.0, 5.0), (8.0, 5.0), (8.0, 6.5), (12.0, 6.5), (12.0, 14.0), (8.0, 14.0), (8.0, 8.5),
            (4.0, 8.5), (4.0, 14.0), (0.0, 14.0), (0.0, 12.7), (-4.0, 12.7), (-4.0, 12.0), (0.0, 12.0), (0.0, 6.5),
            (7.3, 6.5), (7.3, 5.0), (0.0, 5.0), (0.04, 4.5), (-0.03, 4.0), (0.04, 3.5), (-0.04, 3.0), (0.03, 2.5),
            (-0.03, 2.0), (0.04, 1.5), (-0.02, 1.0)]
    trees = [[(round(x + r * math.cos(-math.radians(15 * k)), 3), round(2.5 + r * math.sin(-math.radians(15 * k)), 3))
              for k in range(24)] for x, r in ((3.5, 0.6), (4.92, 0.5))]
    islands = [kept(o) for o in trees + [rect(3.75, 3.5, 4.75, 4.3), rect(0.25, 9.5, 1.25, 10.5),
                                         rect(9.5, 10.5, 10.5, 11.5)]]
    zone = kept(zone)
    cfg = PlannerConfig(mower_width=0.18, overlap=1 - 0.14 / 0.18, perimeter_passes=3, angle=0.0, perimeter_offset=0.0,
                        lane_order='skip', narrow_parts='loops', robot_width=0.41, robot_front=0.43, robot_rear=0.18,
                        blade_ahead=0.185)
    loops_by_heading(monkeypatch)
    monkeypatch.setattr(leadin, 'way_onto', lambda route, poses, side: [])  # (where it starts as before)
    before = plan_coverage(zone, islands, cfg, start=(-1.5, 0.5, 0.0), end=(-1.5, 0.5))
    was = before.stats['body_fit']
    assert max(m for _, _, m in was['places']) <= bodyfit.FIT_ON_MAX
    monkeypatch.setattr(bodyfit, 'FIT_ON_MAX', 4.0)
    plan = plan_coverage(zone, islands, cfg, start=(-1.5, 0.5, 0.0), end=(-1.5, 0.5))
    fit = plan.stats['body_fit']
    assert max(m for _, _, m in was['places']) > bodyfit.FIT_ON_MAX
    assert fit['skipped_m'] < was['skipped_m'] and fit['jumps'] == [] and len(plan.section_starts) == 1
    assert check_plan(plan)['left_m2'] < check_plan(before)['left_m2']


@pytest.mark.parametrize('lead', [True, 'other', False])
def test_body_fit_ends_before(monkeypatch, lead):
    """Where the body doesn't fit by the path's end (the outer loop, all round its last pose but the last two here) and
    nothing else does, it ends before instead of jumping to its last two poses: no place left out while that leaves
    FIT_START m of loops and lanes out at most. From there a way to where the body turns whatever way it faces, closest
    to where it would end, the body checked (from the path to the dock mower_logic doesn't check it), else to another
    of those (FIT_SPOTS). Where none fits (nothing but the path does near the end here) it says where it ends
    (unchecked, a warning). mop_up off: a move of its after the loop would end the path."""
    monkeypatch.setattr(native, 'LIB', None)  # (it knows nothing of bad)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, perimeter_order='last', mop_up=False))
    lawn, dock = rect(0, 0, 10, 6), (5, -0.3, 0.0)
    # (nor the loops' repairs, loopfit.fit_rings: the loops as planned; nor the way on from where they end)
    monkeypatch.setattr(_Route, 'loops_in', lambda self, places: {})
    monkeypatch.setattr(_Route, 'loops_on', lambda self, ends: {})
    monkeypatch.setattr('mowbite_planner.planner.away_ends', lambda plan: plan)
    planned = plan_coverage(lawn, [], dataclasses.replace(cfg, body_fit=False), start=dock, end=dock[:2])
    end, last = planned.poses[-1], set(planned.poses[-2:])

    def bad(x, y, yaw):
        return math.hypot(x - end.x, y - end.y) < 0.3 and Pose2D(x, y, yaw) not in last

    if lead is not True:  # (no way gets to where it turns whatever way it faces closest to the end, False: only that
        # one tried)
        room = plan_footprint(planned).turning.anywhere.intersection(planned.transit_space)
        q, is_free = nearest_points(room, Point(end.x, end.y))[0], TransitPlanner.is_free
        monkeypatch.setattr(TransitPlanner, 'is_free', lambda t, pts: all(
            math.hypot(x - q.x, y - q.y) > 1e-6 for x, y in pts) and is_free(t, pts))
        monkeypatch.setattr(bodyfit, 'FIT_SPOTS', FIT_SPOTS if lead else 1)
    fits_pose, fitting, fit = Footprint.fits_pose, Footprint.fitting, Footprint.fit
    monkeypatch.setattr(Footprint, 'fits_pose', lambda fp, x, y, yaw: not bad(x, y, yaw) and fits_pose(fp, x, y, yaw))
    monkeypatch.setattr(Footprint, 'fitting', lambda fp, poses: next(
        (n for n, p in enumerate(poses) if bad(*p) or not fitting(fp, [p])), len(poses)))
    monkeypatch.setattr(Footprint, 'fit', lambda fp, poses, on_turn=False: [
        f and not bad(p.x, p.y, p.yaw) for f, p in zip(fit(fp, poses, on_turn), poses)])
    config._FITTED.clear()
    plan = plan_coverage(lawn, [], cfg, start=dock, end=dock[:2])
    fitted, way = plan.stats['body_fit'], plan.segments[-1]
    assert fitted['jumps'] == [] and len(plan.section_starts) == 1 and fitted['left'] == 0
    assert check_plan(plan)['body_out'] == [] and plan.segments[-2 if lead else -1].kind == PERIMETER
    k = planned.poses.index(plan.poses[way.start - 1 if lead else -1])
    assert 0.3 < path_length(planned.poses[k:]) <= FIT_START + (FIT_REACH[0 if lead is True else -1] if lead else 0.0)
    p = plan.poses[-1]
    if lead:
        room = plan_footprint(plan).turning.anywhere
        assert way.kind == TRANSIT and way.maneuver == 'body' and room.distance(Point(p.x, p.y)) < 1e-6
        assert fitted['unchecked'] == [] and not any("the body isn't checked" in w for w in plan.warnings)
    else:
        assert fitted['unchecked'] == [[round(p.x, 2), round(p.y, 2)]]
        assert any(f"({p.x:.2f}, {p.y:.2f}) the body isn't checked" in w for w in plan.warnings)
    config._FITTED.clear()


def test_body_fit_bounded(monkeypatch):
    """A dead end too narrow to turn round in without backing up: the plan gets done, nothing sticking out, no more than
    FIT_PLACE ways tried for a place (none: none tried), FIT_ROUND turning round there, nor FIT_TRIES for all
    (FIT_TRIES_M 0 here), but for the ways to the start and from the end: FIT_ROUND from each of their points on top.
    Where it may try none it leaves out what doesn't fit and jumps over it, a warning saying where, the turn there
    unchecked (Review 19)."""
    monkeypatch.setattr('mowbite_planner.planner.left_ends', lambda plan: plan)  # (_fit_body's own, see below)
    shape = [(0, 0), (6, 0), (6, 3), (3.3, 3), (3.3, 13), (2.7, 13), (2.7, 3), (0, 3)]
    cfg = PlannerConfig(**dict(MOWER, **NX60I))
    monkeypatch.setattr(bodyfit, 'FIT_TRIES_M', 0.0)
    for tries, place, turning in ((FIT_TRIES, FIT_PLACE, FIT_ROUND), (50, FIT_PLACE, FIT_ROUND),
                                  (FIT_TRIES, (0, 0), 0)):
        monkeypatch.setattr(bodyfit, 'FIT_TRIES', tries)
        monkeypatch.setattr(bodyfit, 'FIT_PLACE', place)
        monkeypatch.setattr(bodyfit, 'FIT_ROUND', turning)
        plan = plan_coverage(shape, [], cfg, start=(1, 1, 0.0))
        check_invariants(plan, cfg)
        fit = plan.stats['body_fit']
        leads = 2 * turning * (FIT_SPOTS + 1)
        out = check_plan(plan)['body_out']
        assert fit['tries'] <= tries + 2 * leads  # (a jump in the dead end: ways out of it and in tried too)
        assert (fit['tries'] > 0) == (sum(place) > 0)
        assert bool(fit['jumps']) == (tries == 50 or not turning) == (len(plan.section_starts) > 1)
        if not fit['jumps']:
            assert out == []
        else:
            # (turning round where it jumps, in the dead end, is mower_logic's own, unchecked: said, the report finds it
            # there; with no ways tried for them at the others too)
            said = fit['unchecked']
            assert said and out and all(min(math.hypot(o['x'] - x, o['y'] - y) for x, y in said) <= 1.0 for o in out)
            assert any(y > 9 for _, y in said)
            assert all(y > 9 for _, y in fit['jumps'][-1:])
            assert any('places left out' in w and f'({fit["jumps"][-1][0]:.2f}, {fit["jumps"][-1][1]:.2f})' in w
                       for w in plan.warnings)
        if tries == 50:
            assert fit['tries'] >= 50


def test_dead_end_left_out(monkeypatch):
    """A dead end too narrow to turn round in (the path jumping where it'd turn, nothing tried there): without arrives
    (mower_logic drives from where a section ends to the next one's start itself) and backing up the ends and starts
    there are left out till that way fits (ends.left_ends, mkay 24.11.), said with what's left unmowed, nothing for
    the report; the dead end's place no longer unchecked. Every section two poses at least."""
    shape = [(0, 0), (6, 0), (6, 3), (3.3, 3), (3.3, 13), (2.7, 13), (2.7, 3), (0, 3)]
    cfg = PlannerConfig(**dict(MOWER, **NX60I))
    monkeypatch.setattr(bodyfit, 'FIT_TRIES_M', 0.0)
    monkeypatch.setattr(bodyfit, 'FIT_TRIES', 50)
    plan = plan_coverage(shape, [], cfg, start=(1, 1, 0.0))
    check_invariants(plan, cfg)
    got, fit = plan.stats['left_ends'], plan.stats['body_fit']
    assert got['places'] and not got['stuck'] and got['unmowed_m2'] > 0
    assert check_plan(plan)['body_out'] == []
    assert not any(p[:2] in fit['unchecked'] for p in got['places'])
    assert any('their ends and starts left out' in w for w in plan.warnings)
    ends = list(plan.section_starts[1:]) + [len(plan.poses)]
    assert all(b - a >= 2 for a, b in zip(plan.section_starts, ends))
    # (with arrives the robot's own: none of this)
    assert 'left_ends' not in plan_coverage(shape, [], cfg, start=(1, 1, 0.0),
                                            arrives=lambda pose, came: True).stats


def test_dead_end_stuck_ends_the_plan(monkeypatch):
    """Where leaving out the ends and starts doesn't make the way between them fit (stuck), the plan ends where the
    section before does, the rest unmowed rather than mower_logic turning with no room for the body (Vollanalyse 2,
    planer03-dienste-b F3)."""
    from mowbite_planner import ends as ends_module
    shape = [(0, 0), (6, 0), (6, 3), (3.3, 3), (3.3, 13), (2.7, 13), (2.7, 3), (0, 3)]
    cfg = PlannerConfig(**dict(MOWER, **NX60I))
    monkeypatch.setattr(bodyfit, 'FIT_TRIES_M', 0.0)
    monkeypatch.setattr(bodyfit, 'FIT_TRIES', 50)
    monkeypatch.setattr(ends_module, '_pair', lambda *a, **k: None)
    plan = plan_coverage(shape, [], cfg, start=(1, 1, 0.0))
    check_invariants(plan, cfg)
    got = plan.stats['left_ends']
    assert got['stuck'] and got['unmowed_m2'] > 0
    assert check_plan(plan)['body_out'] == []
    assert any('the rest of the plan left out' in w for w in plan.warnings)


@pytest.mark.parametrize('more', [{}, {'fill_pattern': 'concentric'}, {'perimeter_passes': 1}], ids=str)
@pytest.mark.parametrize('drawn', [False, True])
def test_end_with_room_to_turn(more, drawn):
    """Loops last with hard edges: the path would end right by the wall, mower_logic turning on the spot towards the
    dock from there: it goes on to where the body turns whatever way (Vollpruefung 4, pl01 F1), the loop mowed
    whole. The innermost concentric one ends elsewhere with another GEOS, the nose in a corner with the mower's: no way
    on from there, so a little earlier."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, perimeter_order='last', back_out=False, **more),
                        edges='recorded' if drawn else 'hard')
    lawn = rect(0, 0, 6, 4)
    plan = plan_coverage(lawn, [], cfg, end=(-1, -1), bodies=((lawn, config.DRAWN_HARD),) if drawn else ())
    check_invariants(plan, cfg)
    last = plan.poses[-1]
    assert plan_footprint(plan).fits_turn(last.x, last.y, last.yaw, last.yaw + math.pi)
    got = plan.stats['away_ends']
    assert len(got['places']) == 1 and not got['stuck']
    assert not got['ended'] or 'fill_pattern' in more and got['ended'][0][2] < 1.5 and got['unmowed_m2'] < 0.2
    assert plan.segments[-1].maneuver == 'away' and plan.segments[-1].kind == TRANSIT
    pieces = plan_pieces(plan)
    assert pieces[-1][2] == len(plan.poses) - 1 and pieces[-1][0]  # (no path of its own)


def test_end_without_room_to_turn(monkeypatch):
    """No way on to where the body turns: the path ends earlier where it does, said with what's left unmowed."""
    from mowbite_planner import ends as ends_module
    monkeypatch.setattr(ends_module, '_away', lambda *a, **k: None)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, perimeter_order='last', back_out=False), edges='hard')
    plan = plan_coverage(rect(0, 0, 6, 4), [], cfg, end=(-1, -1))
    check_invariants(plan, cfg)
    last, got = plan.poses[-1], plan.stats['away_ends']
    assert got['ended'] and not got['places'] and got['unmowed_m2'] > 0
    assert plan_footprint(plan).fits_turn(last.x, last.y, last.yaw, last.yaw + math.pi)
    assert any('ended earlier' in w for w in plan.warnings)


def laps(cx, cy, rx, ry, rounds, off=0.04, n=40):
    """A ring recorded driving round an oval so often, off m further out every round."""
    out = []
    for k in range(int(rounds * n)):
        a, more = 2.0 * math.pi * k / n, off * k / n
        out.append((cx + (rx + more) * math.cos(a), cy + (ry + more) * math.sin(a)))
    return out


@pytest.mark.parametrize('rounds', [1.0, 1.5, 2.0, 2.5, 3.0])
@pytest.mark.parametrize('kind', ['obstacle', 'keep_out', 'hard'])
def test_obstacle_gone_round_twice(rounds, kind):
    """An obstacle or area to keep out of recorded driving round it more than once: everything inside its line kept out
    of, with a warning of its own (Vollpruefung 4, pl01 F2)."""
    bed = laps(3, 2.5, 0.7, 0.7, rounds)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, perimeter_passes=1, mop_up=False), edges='hard' if kind == 'hard' else 'recorded')
    plan = plan_coverage(rect(0, 0, 6, 5), [] if kind == 'keep_out' else [bed], cfg,
                         keep_out=[bed] if kind == 'keep_out' else ())
    check_invariants(plan, cfg)
    inside = Point(3, 2.5).buffer(0.65)
    assert not any(inside.contains(Point(p.x, p.y)) for p in plan.poses)
    assert bool([w for w in plan.warnings if 'crosses itself' in w]) == (rounds > 1)


def test_closed_polygon():
    """Everything a line goes round, also twice; as clean_polygon has it, to the bit, where nothing is."""
    from mowbite_planner.geometry import clean_polygon, closed_polygon
    once = clean_polygon(laps(0, 0, 1, 1, 1.0)).area
    for rounds in (1.25, 1.5, 2.0, 3.0):
        assert once <= closed_polygon(laps(0, 0, 1, 1, rounds)).area < once + 0.8
    assert clean_polygon(laps(0, 0, 1, 1, 2.0)).area < 0.2 * once
    for ring in ([(0, 0), (2, 0), (2, 2), (0, 2)], [(0, 0), (2, 2), (2, 0), (0, 2)], [(0, 0), (1, 1)],
                 [(0, 0), (4, 0), (4, 4), (2, 4), (2, -1), (1, -1), (1, 4), (0, 4)]):
        assert closed_polygon(ring).wkb == clean_polygon(ring).wkb


def test_body_fit_tries_grow_with_the_area(monkeypatch):
    """A bigger area has more places where the body sticks out: FIT_TRIES_M tries a metre of the edges of the space the
    body may take where that's more than FIT_TRIES. And where the plan's tries are used up the way to its start still
    gets its own (from where the body turns whatever way it faces, nothing unchecked: mower_logic would turn on the spot
    there)."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0))
    lawn, dock = rect(0, 0, 10, 6), (5, -0.3, 0.0)
    monkeypatch.setattr(leadin, 'way_onto', lambda route, poses, side: [])  # (the safety net's way to the start)
    planned = plan_coverage(lawn, [], dataclasses.replace(cfg, body_fit=False), start=dock, end=dock[:2])
    space = plan_footprint(planned).space
    k = next(k for k in range(len(planned.poses)) if path_length(planned.poses[:k + 1]) > 3.0)
    head = {(p.x, p.y, p.yaw) for p in planned.poses[:k]}  # the body doesn't fit there
    # (nor by the middle of the east edge, where every loop goes by: places on the way for the plan's tries)
    def bad(x, y, yaw):
        return (x, y, yaw) in head or math.hypot(x - 9.9, y - 3.0) < 0.3

    fits_pose, fitting, fit = Footprint.fits_pose, Footprint.fitting, Footprint.fit
    monkeypatch.setattr(Footprint, 'fits_pose', lambda fp, x, y, yaw: not bad(x, y, yaw) and fits_pose(fp, x, y, yaw))
    monkeypatch.setattr(Footprint, 'fitting', lambda fp, poses: next(
        (n for n, p in enumerate(poses) if bad(*p) or not fitting(fp, [p])), len(poses)))
    monkeypatch.setattr(Footprint, 'fit', lambda fp, poses, on_turn=False: [
        f and not bad(p.x, p.y, p.yaw) for f, p in zip(fit(fp, poses, on_turn), poses)])
    used = []
    for tries, per_m in ((0, 0.0), (0, 1.0)):
        monkeypatch.setattr(bodyfit, 'FIT_TRIES', tries)
        monkeypatch.setattr(bodyfit, 'FIT_TRIES_M', per_m)
        config._FITTED.clear()
        plan = plan_coverage(lawn, [], cfg, start=dock, end=dock[:2])
        fitted, p = plan.stats['body_fit'], plan.poses[0]
        assert fitted['unchecked'] == [] and plan.segments[0].kind == TRANSIT and plan.segments[0].maneuver == 'body'
        assert plan_footprint(plan).turning.anywhere.distance(Point(p.x, p.y)) < 1e-6
        used.append(fitted['tries'])
    # (none for the plan: the start's way's alone. FIT_TRIES_M 1: a try a metre of the edges for the plan, more used)
    leads = FIT_ROUND * (FIT_SPOTS + 1)
    assert used[0] <= leads and used[0] < used[1] <= int(space.length) + leads
    config._FITTED.clear()


def recorded_room(cfg, outlines, holes, margins, step=0.05):
    """Where the body keeps the margins off the real edges, worked out here on its own: the body (its corners as the
    settings give them) every step m along each recorded ring the way its points go and turning on the spot at its
    points every 2 degrees, the outlines grown by that and edge_margin in, the holes (obstacles, areas to keep out of)
    less that and each one's margin out."""
    half, front, rear = 0.5 * (cfg.robot_width or 0.0), cfg.robot_front, cfg.robot_rear
    corners = cfg.robot_outline or ((front, half), (-rear, half), (-rear, -half), (front, -half))

    def body(x, y, h):
        c, s = math.cos(h), math.sin(h)
        return Polygon([(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in corners])

    def swept(ring):
        bodies = []
        for i, (a, b) in enumerate(zip(ring, ring[1:] + ring[:1])):
            c = ring[(i + 2) % len(ring)]
            h, turn = math.atan2(b[1] - a[1], b[0] - a[0]), 0.0
            n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
            bodies += [body(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, h) for k in range(n + 1)]
            turn = normalize_angle(math.atan2(c[1] - b[1], c[0] - b[0]) - h)
            m = max(1, int(math.ceil(abs(turn) / math.radians(2))))
            bodies += [body(b[0], b[1], h + turn * k / m) for k in range(1, m)]
        return unary_union(bodies)

    outer = unary_union([Polygon(o).union(swept(list(o))) for o in outlines]).buffer(-cfg.edge_margin, 16)
    return outer.difference(unary_union([Polygon(w).difference(swept(list(w))).buffer(m, 16)
                                         for w, m in zip(holes, margins)]))


def outside_room(plan, room, slack=1e-3, spin=0.0):
    """The poses whose body isn't in room (slack more), turning on the spot every 2 degrees where the heading jumps by
    more than SPIN, both ways round about a half turn (TURN_STEP apart the corners may pass 2 mm further out). spin:
    turning it keeps that much further in, anywhere on the last SPIN_BACK of the way in (the hull of the bodies at both
    ends), on the turns between lanes at the pose (turn_poses)."""
    fp, ok, turning = plan_footprint(plan), prep(room.buffer(slack, 16)), prep(room.buffer(slack + 2e-3 - spin, 16))
    bad, starts, turns = [], set(plan.section_starts), set(turn_poses(plan)) if spin else set()
    on = prep(room.buffer(slack - spin, 16))
    for i, p in enumerate(plan.poses):
        q = plan.poses[i - 1] if i not in starts else None
        if q is None or angle_diff(p.yaw, q.yaw) <= footprint.SPIN:
            if not (on if i in turns else ok).covers(fp.body(p.x, p.y, p.yaw)):
                bad.append(i)
            continue
        turn = normalize_angle(p.yaw - q.yaw)
        for t in (turn, turn - math.copysign(2 * math.pi, turn)) if abs(turn) > math.pi - footprint.TURN_STEP else \
                (turn,):
            n = int(math.ceil(abs(t) / math.radians(2)))
            back = footprint.SPIN_BACK if spin else 0.0
            x, y = p.x - back * math.cos(q.yaw), p.y - back * math.sin(q.yaw)
            if not all(turning.covers(MultiPoint(list(fp.body(p.x, p.y, h).exterior.coords) +
                                                 list(fp.body(x, y, h).exterior.coords)).convex_hull)
                       for h in (q.yaw + t * k / n for k in range(n + 1))):
                bad.append(i)
                break
    return bad


def loops_by_heading(monkeypatch):
    """The outermost loop going round by the heading like the others, not the way the outline was recorded."""
    new_route = planner._new_route

    def route(*args, **kw):
        got, start = new_route(*args, **kw)
        got.recorded = None
        return got, start
    monkeypatch.setattr(planner, '_new_route', route)


def outside_rooms(plan, cfg, outlines, holes, margins, spin=0.0):
    """outside_room against recorded_room(cfg, outlines, holes, margins) (spin)."""
    return outside_room(plan, recorded_room(cfg, outlines, holes, margins), spin=spin)


def turn_poses(plan):
    """The poses on the turns between lanes (the way to them part of a turn), not turning on the spot there."""
    starts, out = set(plan.section_starts), []
    for seg in plan.segments:
        if seg.kind == 'turn':
            out += [i for i in range(seg.start + 1, seg.end + 1) if i not in starts and
                    angle_diff(plan.poses[i].yaw, plan.poses[i - 1].yaw) <= footprint.SPIN]
    return out


U_LAWN = [(0, 0), (14, 0), (14, 10), (10, 10), (10, 3), (4, 3), (4, 10), (0, 10)]


@pytest.mark.parametrize('base', [dict(angle=0.0), dict(MOWER, **NX60I, angle=0.0)])
def test_split_zones(base):
    """split_zones: a part of the lawn better mowed another way gets lanes of its own direction. A U's two wings across
    the lanes: along them a lot fewer lanes and turns, as much mowed, stats['zones'] says which. The rest keeps its
    direction and is mowed first. A plain lawn stays as it is (not turned as a whole), so does one where zones gain
    nothing; not with crosshatch or headland_turns."""
    plain = plan_coverage(U_LAWN, [], PlannerConfig(**base), start=(1, 1, 0.0), end=(1, 1))
    cfg = PlannerConfig(**dict(base, split_zones=True))
    plan = plan_coverage(U_LAWN, [], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg)
    zones = plan.stats['zones']
    assert [round(math.degrees(z['angle'])) for z in zones] == [90, 90] and 'zones' not in plain.stats
    assert all(len(z['outlines']) == 1 and Polygon(z['outlines'][0]).area > 15.0 for z in zones)
    assert plan.stats['lanes'] < 0.65 * plain.stats['lanes'] and sorted(plan.angles) == pytest.approx([0.0] + [math.pi / 2] * 2)
    assert coverage(plan, cfg) > coverage(plain, cfg) - 0.0005 and check_plan(plan)['body_out'] == []
    assert drive_time(plan.poses)['s'] < drive_time(plain.poses)['s']
    # the rest (the lanes at 0) before the zones
    yaws = [round(math.degrees(plan.poses[s.start].yaw)) % 180 for s in straight_lanes(plan)]
    assert yaws.index(90) > max(i for i, y in enumerate(yaws) if y == 0)
    for kw, area, obstacles in ((dict(angle=0.3), rect(0, 0, 10, 6), []), (dict(base), GARDEN, [TREE, BED])):
        same = plan_coverage(area, obstacles, PlannerConfig(**kw))
        split = plan_coverage(area, obstacles, PlannerConfig(**dict(kw, split_zones=True)))
        assert split.poses == same.poses and split.stats['zones'] == []
    for kw in (dict(fill_pattern='crosshatch'), dict(headland_turns=True)):
        same = plan_coverage(U_LAWN, [], PlannerConfig(**dict(base, **kw)))
        assert plan_coverage(U_LAWN, [], PlannerConfig(**dict(base, split_zones=True, **kw))).poses == same.poses


def test_leftovers():
    """mowed (where the blade really went on a mow, report.track_mowed of its track): the plan is only passes over what
    that left, the nearest to the start first, drives between them, the body fitting everywhere. Here a mow that
    missed every 15th lane: most of that gets mowed, about what the plan itself leaves stays (and by the tree and the
    bed what the passes leave keeping the body's swing off them, TRACK_TURN). Nothing left: no plan."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    runs, lanes = [[]], 0
    for s in plan.segments:
        lanes += s.kind == LANE and not s.maneuver
        if s.kind == LANE and not s.maneuver and lanes % 15 == 0:
            runs.append([])
        else:
            runs[-1] += [(p.x, p.y) for p in plan.poses[s.start:s.end + 1]]
    mowed = track_mowed(runs, cfg.mower_width, cfg.blade_ahead, cfg.blade_offset)

    def left(*geoms):
        return sum(p.area for p in polygons(plan.free_space.difference(unary_union(geoms))) if p.area >= 0.02)

    assert left(mowed) > 8.0 and left(mowed) == pytest.approx(left(swept_area(plan, cfg.mower_width)), abs=12.0)
    more = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1), mowed=mowed)
    check_invariants(more, cfg, [TREE, BED])
    stats = more.stats['leftovers']
    assert stats['left_m2'] == pytest.approx(left(mowed), abs=0.01) and stats['passes'] >= lanes // 15
    assert stats['area'] > 0.7 * stats['left_m2'] and check_plan(more)['body_out'] == []
    assert left(mowed, swept_area(more, cfg.mower_width)) < left(swept_area(plan, cfg.mower_width)) + 1.0
    assert {(s.kind, s.maneuver) for s in more.segments} == {(LANE, 'leftover'), (TRANSIT, 'leftover')}
    # (the drives between them on the lawn with the blade on as in any plan, mkay 31.10.)
    assert more.stats['blade_on']['on'] > 0 and any(s.kind == TRANSIT and s.blade for s in more.segments)
    assert more.stats['path_length'] < 0.2 * plan.stats['path_length'] and plan.stats['leftovers'] is None
    assert math.hypot(more.poses[0].x - 1, more.poses[0].y - 1) < 3.0  # (the nearest to the start first)
    with pytest.raises(PlanningError, match='nothing left to mow'):
        plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1), mowed=Polygon(GARDEN).buffer(1.0))
    with pytest.raises(PlanningError, match='body'):
        plan_coverage(GARDEN, [TREE, BED], PlannerConfig(), mowed=mowed)


def blade_runs(plan):
    """The plan's ways with the blade on (all but the drives), as runs for track_mowed."""
    runs = [[]]
    for s in plan.segments:
        if s.kind == TRANSIT:
            runs.append([])
        else:
            runs[-1] += [(p.x, p.y) for p in plan.poses[s.start:s.end + 1]]
    return [r for r in runs if len(r) > 1]


@pytest.mark.parametrize('pattern', ['lanes', 'concentric'])
def test_skip_lanes_leaves_the_fill_alone(pattern):
    """skip_lanes (mkay's "Füllung mähen" off): the loops only, mop_up and what a mow left only outside where the
    lanes would mow (fill_field). Before, mop_up mowed 8.6 m2 of the middle here (16 concentric) and 225 m2 stayed
    for the leftovers. Not set: no such field."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, perimeter_passes=3, lane_overlap_passes=0, fill_pattern=pattern))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg.with_overrides({'skip_lanes': True}), start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, plan.config, [TREE, BED])
    assert plan.lanes == [] and check_plan(plan)['body_out'] == []
    field = planner.fill_field(plan.config, plan.lane_region)
    assert field.area > 200.0 and plan.stats['mop_up']['area'] < 0.5 and plan.stats['mop_up']['left_m2'] < 3.0
    mowed = track_mowed(blade_runs(plan), cfg.mower_width, cfg.blade_ahead, cfg.blade_offset)
    # (of what mop_up leaves, not worth its way from the path's end, a mow left's own path may take a little)
    try:
        more = plan_coverage(GARDEN, [TREE, BED], plan.config, start=(1, 1, 0.0), end=(1, 1), mowed=mowed)
        assert more.stats['leftovers']['area'] < 0.05
    except NothingLeft:
        pass
    assert planner.fill_field(cfg, plan_coverage(GARDEN, [TREE, BED], cfg).lane_region) is None



def test_track_mowed_slope():
    """With up (drive slope) the mower faces up the lanes all along them: backing down, the blade ahead of it is
    behind on the track, up the lane at the lane's start; going up as ever."""
    down, upward = [[(5.0 - 0.1 * i, 0.0) for i in range(31)]], [[(2.0 + 0.1 * i, 0.0) for i in range(31)]]
    assert track_mowed(down, 0.2, 0.3).bounds == pytest.approx((1.6, -0.1, 4.8, 0.1))
    assert track_mowed(down, 0.2, 0.3, up=0.0).bounds == pytest.approx((2.2, -0.1, 5.4, 0.1))
    assert track_mowed(upward, 0.2, 0.3, up=0.0).equals(track_mowed(upward, 0.2, 0.3))
    assert track_mowed(down, 0.2, 0.3, 0.05, up=0.0).bounds == pytest.approx((2.2, -0.05, 5.4, 0.15))  # (left of up)


@pytest.mark.parametrize('run, at, mowed', [
    # OpenMower thins a straight lane out: a point 5.8 m on, a turn right after it or before it
    ([(0, 0), (1, 0), (6.8, 0.05), (6.8, 0.3), (1, 0.3)], (3, 0), True),
    ([(6, 0.3), (7, 0.3), (7, 0), (1.2, 0), (0, 0)], (3, 0), True),
    # not driven: from a run's first point (the last one of the run before), off to the side, too far
    ([(0, 0), (6, 0), (7, 0)], (3, 0), False),
    ([(0, 0), (1, 0), (5, 3), (5, 4)], (3, 1.5), False),
    ([(0, 0), (1, 0), (11.5, 0), (12.5, 0)], (6, 0), False)],
    ids=['before a turn', 'after a turn', 'a run starts', 'to the side', 'too far'])
def test_track_mowed_gaps(run, at, mowed):
    """Points further apart than TRACK_GAP are a gap in the recording, unless the way goes straight on there."""
    got = track_mowed([run], 0.2)
    assert got.contains(Point(at)) == mowed and got.contains(Point(run[0])) and got.contains(Point(run[-1]))


def test_mop_up():
    """mop_up (on by default): what the path leaves unmowed mowed by moves the body fits, one after the other from the
    path's end (complete.py): less left unmowed than off, nothing sticking out, no jump, the lanes and their turns where
    they were. stats['mop_up'] says how many and how much; off, None."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.5))
    plain = plan_coverage(GARDEN, [TREE, BED], dataclasses.replace(cfg, mop_up=False), start=(1, 1, 0.0), end=(1, 1))
    mop = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(mop, mop.config, [TREE, BED])
    report = check_plan(mop)
    assert report['body_out'] == [] and mop.stats['body_fit']['jumps'] == [] and len(mop.section_starts) == 1
    assert mop.stats['mop_up']['pieces'] > 0 and mop.stats['mop_up']['area'] > 0.0 and plain.stats['mop_up'] is None
    assert report['left_m2'] < check_plan(plain)['left_m2']
    kinds = {s.kind for s in mop.segments if s.maneuver == 'mop_up'}
    assert TRANSIT in kinds and kinds - {TRANSIT} and kinds <= {PERIMETER, LANE, TRANSIT}
    # (the margins and spin_margin also against the real edges worked out here on their own)
    assert outside_rooms(mop, cfg, [GARDEN], [TREE, BED], [cfg.obstacle_margin] * 2, spin=0.05) == []
    # (a move put in where OpenMower's path is an outline one is of that kind: no more paths than without)
    assert len(plan_pieces(mop)) == len(plan_pieces(plain))

    def lanes(plan):  # (where they are: a pose's heading is the way the mower leaves it, onto a detour too)
        return [[(p.x, p.y) for p in plan.poses[s.start:s.end + 1]] for s in plan.segments
                if s.kind in (LANE, TURN) and s.maneuver != 'mop_up']

    assert lanes(mop) == lanes(plain)


def arc_steps(poses):
    """How many steps between poses go on an arc: the heading changes and the way between them goes the mean way of the
    two (a chord; a turn on the spot before a straight leg goes the first's way)."""
    def on_arc(a, b):
        turn = normalize_angle(b.yaw - a.yaw)
        way = math.atan2(b.y - a.y, b.x - a.x)
        return 1e-3 < abs(turn) and angle_diff(way, a.yaw + 0.5 * turn) < 1e-6
    return sum(on_arc(a, b) for a, b in zip(poses, poses[1:]) if math.hypot(b.x - a.x, b.y - a.y) > 1e-6)


def test_mop_up_strokes_alone(monkeypatch):
    """mop_up's moves are strokes alone (strokes._alone): on and off along their line or on an arc to where the mower
    turns any way, each also driven the other way along (_turned) and with legs turning on the spot (Move.others), the
    one costing least taken. All of them one after the other from the path's end, nothing put in before it (after them
    the way on to where the body turns at most, ends.away_ends)."""
    from mowbite_planner import complete
    built = []
    real = complete.moves_for

    def spy(*args):
        got = real(*args)
        built.extend(got[0])
        return got
    monkeypatch.setattr(complete, 'moves_for', spy)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.5))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    first = min(k for k, s in enumerate(plan.segments) if s.maneuver == 'mop_up')
    moves = plan.segments[first:-1] + [s for s in plan.segments[-1:] if s.maneuver != 'away']
    assert first > 0 and all(s.maneuver == 'mop_up' for s in moves)
    assert plan.stats['mop_up']['at_end'] == plan.stats['mop_up']['passes'] > 0
    assert any(arc_steps(m.poses) for m in built)
    assert any(arc_steps(plan.poses[s.start:s.end + 1]) for s in plan.segments[first:] if s.kind != TRANSIT)

    def heading(m):  # (the stroke's: in its middle)
        return m.poses[len(m.poses) // 2].yaw
    assert any(angle_diff(heading(o), heading(m)) > math.radians(170) for m in built for o in m.others)
    assert any(len(m.others) == 2 for m in built)


def test_mop_up_worth_its_way(monkeypatch):
    """A mop_up move is taken where it mows complete.PER_M m2 of what's left for each m it takes, the way there
    included: others stay (stays_m2 'cost'); without that rule more are taken, mowing more."""
    from mowbite_planner import complete
    lawn, trees = [(0, 0), (9, 0), (9, 3), (3, 3), (3, 8), (0, 8)], [circle(1.5, 6, 0.3, 12), circle(6, 1.5, 0.25, 12)]
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.5))
    plan = plan_coverage(lawn, trees, cfg, start=(0.5, 0.5, 0.0), end=(0.5, 0.5))
    monkeypatch.setattr(complete, 'PER_M', 0.0)
    every = plan_coverage(lawn, trees, cfg, start=(0.5, 0.5, 0.0), end=(0.5, 0.5))
    mop, more = plan.stats['mop_up'], every.stats['mop_up']
    assert mop['stays_m2'].get('cost', 0.0) > 0.02 and 'cost' not in more['stays_m2']
    assert more['at_end'] > mop['at_end'] > 0 and more['area'] > mop['area'] + 0.02


def test_margins_kept():
    """The body keeps edge_margin off the outline's real edge, obstacle_margin off an obstacle's and an area's to keep
    out of, everywhere (body_tolerance doesn't count): against the real edges worked out here on their own, and along
    the outline's straight edges against the line robot_width / 2 further out. The loops keep the margins themselves
    (and simplify_tolerance), the first one further in, the ones round an obstacle further out."""
    lawn, bed, keep = rect(0, 0, 10, 6), rect(4, 2, 6, 4), rect(7, 4, 11, 9)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.3, edge_margin=0.08, obstacle_margin=0.15))
    plan = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0), end=(1, 1), keep_out=[keep])
    check_invariants(plan, cfg, [bed])
    assert check_plan(plan)['body_out'] == []
    assert outside_rooms(plan, cfg, [lawn], [bed, keep], [cfg.obstacle_margin] * 2) == []
    corners, fp = MultiPoint(lawn).buffer(1.0), plan_footprint(plan)
    line = Polygon(lawn).buffer(0.5 * cfg.robot_width - cfg.edge_margin + 1e-3, join_style=2)
    assert all(line.covers(fp.body(p.x, p.y, p.yaw)) for p in plan.poses if not corners.contains(Point(p.x, p.y)))
    loops = [p for s in plan.segments if s.kind == PERIMETER and s.maneuver != 'mop_up'
             for p in plan.poses[s.start:s.end + 1]]
    # (round the corners of the area to keep out of into the lawn RING_EPS closer at most, levels.body_levels)
    for ring, margin in ((lawn, cfg.edge_margin), (bed, cfg.obstacle_margin), (keep, cfg.obstacle_margin)):
        near = min(Polygon(ring).exterior.distance(Point(p.x, p.y)) for p in loops)
        assert margin + cfg.simplify_tolerance - RING_EPS - 1e-3 <= near <= margin + cfg.simplify_tolerance + 0.01
    free = plan_coverage(lawn, [bed], dataclasses.replace(cfg, edge_margin=0.0, obstacle_margin=0.0), start=(1, 1, 0.0),
                         end=(1, 1), keep_out=[keep])
    assert free.body_space.area > plan.body_space.area + 0.08 * 30 and free.stats['area'] > plan.stats['area']


def test_margin_of_an_obstacle():
    """An obstacle's own margin (an area's to keep out of) beats obstacle_margin: the loops round it go that much
    further out, the body keeps that far off its real edge."""
    a, b, keep = rect(2, 2, 3, 3), rect(6, 2, 7, 3), rect(4, 5, 5, 7)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0))
    plan = plan_coverage(rect(0, 0, 10, 6), [a, b], cfg, start=(1, 1, 0.0), keep_out=[keep], margins=[0.3, None, 0.2])
    check_invariants(plan, cfg, [a, b])
    assert check_plan(plan)['body_out'] == []
    loops = [p for s in plan.segments if s.kind == PERIMETER and s.maneuver != 'mop_up'
             for p in plan.poses[s.start:s.end + 1]]
    near = [min(Polygon(o).exterior.distance(Point(p.x, p.y)) for p in loops) for o in (a, b, keep)]
    assert near == pytest.approx([0.3, cfg.obstacle_margin, 0.2], abs=0.01)
    assert outside_rooms(plan, cfg, [rect(0, 0, 10, 6)], [a, b, keep], [0.3, cfg.obstacle_margin, 0.2]) == []
    for margins, match in (([0.1] * 4, '4 margins'), ([-0.1], 'margin'), (['far'], 'margin'), ([math.nan], 'margin'),
                           ([True], 'margin')):
        with pytest.raises(PlanningError, match=match):
            plan_coverage(rect(0, 0, 10, 6), [a, b], cfg, keep_out=[keep], margins=margins)
    for kw in (dict(edge_margin=-0.1), dict(obstacle_margin=1.5), dict(edge_margin=math.nan), dict(spin_margin=-0.01),
               dict(spin_margin=1.5), dict(spin_margin=True)):
        with pytest.raises(PlanningError, match='margin'):
            PlannerConfig(**kw).validate()


def field_turns(plan, field):
    """The poses of drives in field whose heading changes from the pose before (on an arc, turning on the spot)."""
    return [i for s in plan.segments if s.kind == TRANSIT for i in range(s.start + 1, s.end + 1)
            if angle_diff(plan.poses[i].yaw, plan.poses[i - 1].yaw) > 1e-6
            and field.contains(Point(plan.poses[i].x, plan.poses[i].y))]


def lanes_field(plan, cfg):
    """The lanes' field worked out here on its own: the lanes of the plan's cells 2 turn_radius shorter at either end
    and half a lane spacing wide each side, but for the strips the loops mow (3 cm less all round: a drive along its
    edge may turn there, also where the planner's field cuts a strip's corner off, 2.7 cm in)."""
    strips, trim = [], 2 * cfg.turn_radius
    for a, cells in plan.cells:
        for lane in (lane for cell in cells for lane in cell if lane.x1 - lane.x0 > 2 * trim):
            line = LineString(Lane(lane.row, lane.x0 + trim, lane.x1 - trim, lane.y).ends(a))
            strips.append(line.buffer(0.5 * plan.lane_spacing, cap_style=2))
    reach = cfg.blade_loop_offset + (cfg.passes - 1) * plan.lane_spacing + 0.5 * cfg.mower_width
    return unary_union(strips).intersection(plan.free_space.buffer(-reach)).buffer(-0.03)


def far_turns_in(plan, field, apart):
    """The turns between lanes more than apart from each other that go into field."""
    def far(s):
        a, b = plan.poses[s.start], plan.poses[s.end]
        return abs((b.y - a.y) * math.cos(a.yaw) - (b.x - a.x) * math.sin(a.yaw)) > apart

    return [s for s in plan.segments if s.kind == TURN and far(s)
            and any(field.contains(Point(p.x, p.y)) for p in plan.poses[s.start:s.end + 1])]


def unreported(plan, inside, found):
    """Of the poses inside, those on a drive with no place stats['headland_turns'] reports on it, but for mop_up's
    drives turning on an arc there (not on the spot: they may, complete.Placer._fitting)."""
    places = {tuple(p) for p in found['places']}
    return [i for i in inside for s in plan.segments if s.start < i <= s.end and not any(
        (round(p.x, 2), round(p.y, 2)) in places for p in plan.poses[s.start:s.end + 1])
        and not (s.maneuver == 'mop_up' and not same_position(plan.poses[i - 1], plan.poses[i]))]


def test_headland_turns():
    """headland_turns: in the lanes' field (worked out here on its own) no drive turns, not even on the spot: they go
    along the headland, across the field only straight (there's no way round the tree in the middle), along a lane's
    line where that's not much longer. Nor does a turn between lanes far apart go in there. Without, they do. Where no
    way along the headland fits (lanes rows apart ending staggered along an edge at a slant, no U-turn between them, 2
    places here) a drive does turn in it, stats has each place and a warning says where; stats says how often the
    path crosses the field; as well mowed, nothing sticking out. That with headland_corners 'sharp'; with 'rounded'
    (the default) the drives' corners at the field's edge are arcs, into the field (FIELD_ARC at most) only where none
    fits out of it, those counted on their own, not as turning in it."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.3))
    plain = plan_coverage(GARDEN, [TREE, BED], dataclasses.replace(cfg, mop_up=False), start=(1, 1, 0.0), end=(1, 1))
    clean = dataclasses.replace(cfg, headland_turns=True, headland_corners='sharp')
    plan = plan_coverage(GARDEN, [TREE, BED], clean, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, clean, [TREE, BED])
    before = lanes_field(plain, cfg)
    assert field_turns(plain, before)
    assert 'headland_turns' not in plain.stats
    field = lanes_field(plan, clean)
    found = plan.stats['headland_turns']
    assert unreported(plan, field_turns(plan, field), found) == []
    assert far_turns_in(plan, field, 4 * cfg.turn_radius) == []
    across = [p for s in plan.segments if s.kind == TRANSIT for p in plan.poses[s.start:s.end + 1]
              if field.contains(Point(p.x, p.y))]
    assert across and any(angle_diff(2 * p.yaw, 2 * plan.angle) < 1e-9 for p in across)
    assert found['turns_in_field'] == len(found['places']) <= 2 and found['crossings'] > 0
    assert bool(found['places']) == any("lanes' field" in w for w in plan.warnings)
    report = check_plan(plan)
    assert report['body_out'] == [] and report['left_m2'] <= check_plan(plain)['left_m2'] + 0.05
    with pytest.raises(PlanningError, match='headland_turns'):
        PlannerConfig(headland_turns=1).validate()
    rounded = plan_coverage(GARDEN, [TREE, BED], dataclasses.replace(clean, headland_corners='rounded'),
                            start=(1, 1, 0.0), end=(1, 1))
    check_invariants(rounded, clean, [TREE, BED])
    assert len(transit_corners(rounded)) < 0.8 * len(transit_corners(plan))
    found = rounded.stats['headland_turns']
    inside = unreported(rounded, field_turns(rounded, field), found)
    deepest = max((field.boundary.distance(Point(rounded.poses[i].x, rounded.poses[i].y)) for i in inside),
                  default=0.0)
    assert deepest < FIELD_ARC and found['turns_in_field'] == len(found['places']) <= 2
    assert check_plan(rounded)['body_out'] == []
    # (those arcs counted on their own: one of them for every run of poses here, the field here 3 cm smaller)
    runs = sum(1 for i in inside if i - 1 not in inside)
    assert found['arcs_in_field'] >= runs and found['arc_depth'] <= FIELD_ARC
    assert not inside or deepest + 0.03 - 0.01 < found['arc_depth']
    with pytest.raises(PlanningError, match='headland_corners'):
        PlannerConfig(headland_corners='round').validate()


def test_headland_turns_where_nothing_fits(monkeypatch):
    """Where no drive along the headland (nor across the field) fits, it goes the way it would without: stats and a
    warning say where it turns in the lanes' field."""
    monkeypatch.setattr(_Route, 'headland_way', lambda self, target, heading, head: None)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.3, headland_turns=True))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg, [TREE, BED])
    found = plan.stats['headland_turns']
    assert found['turns_in_field'] == len(found['places']) > 0 and found['crossings'] == 0
    x, y = found['places'][0]
    assert any("turns in the lanes' field" in w and f'({x:.2f}, {y:.2f})' in w for w in plan.warnings)
    assert len(field_turns(plan, lanes_field(plan, cfg))) > 0


def straight(x0, y0, x1, y1):
    return sample_straight(x0, y0, x1, y1, math.atan2(y1 - y0, x1 - x0), 0.1)


def corner_route(space, pieces, **kw):
    """A route through space (the body fitting anywhere) and the poses and segments of pieces [(kind, poses, section
    or none)] put together like a plan's, for _round_corners and _turn_at."""
    transit = TransitPlanner(space, 0.05)
    route = _Route(PlannerConfig(**dict(MOWER, **NX60I, **kw)), transit, transit, None, None, None,
                   Footprint(Polygon(rect(-50, -50, 50, 50)), BODY))
    return (route,) + bodyfit._assemble([PathSegment(piece[0], piece[1], section=piece[2] if piece[2:] else 0)
                                         for piece in pieces])


def arc_radius(poses, centre):
    """The distances from centre of the poses turning (heading between the first one's and the last one's)."""
    return {round(math.hypot(p.x - centre[0], p.y - centre[1]), 6) for p in poses[1:-1]
            if 1e-6 < angle_diff(p.yaw, poses[0].yaw) and 1e-6 < angle_diff(p.yaw, poses[-1].yaw)}


def test_round_corners():
    """A drive's corner (east, then north at (5, 5)): an arc in its place tangent to both ways, of turn_radius, the
    lanes before and after as they were. At a lane's end the lane ends turn_radius earlier for it (as much as a right
    angle of turn_radius takes, no more where it turns further round) where what that leaves of it is mowed elsewhere
    (a loop along the lane, in a section of its own here), else an S from the lane's end onto the drive; a short lane
    keeps min_lane_length. Where the arc
    doesn't fit (an obstacle in the corner) a tighter one, down to SMOOTH_RADII[-1] of turn_radius; where none does
    the corner stays, as it does where a drive along the headland goes with headland_corners 'sharp'."""
    r = 0.25
    lane, north = straight(1, 5, 4, 5), straight(5, 7, 5, 9)
    drive = join(straight(4, 5, 5, 5), straight(5, 5, 5, 7))
    room = Polygon(rect(0, 0, 10, 10))
    route, poses, infos = corner_route(room, [(LANE, lane), (TRANSIT, drive), (LANE, north)])
    out, segs = bodyfit._round_corners(route, poses, infos)
    assert [s.kind for s in segs] == [LANE, TRANSIT, LANE] and segs[0].start == 0 and segs[-1].end == len(out) - 1
    assert all(t.start == s.end for s, t in zip(segs, segs[1:]))
    assert out[:segs[0].end + 1] == lane and out[segs[2].start:] == north
    assert max(angle_diff(q.yaw, p.yaw) for p, q in zip(out, out[1:])) <= MAX_ARC_STEP + 1e-9
    way = out[segs[1].start:segs[1].end + 1]
    assert arc_radius(way, (5 - r, 5 + r)) == {r} and any(math.hypot(p.x - 5 + r, p.y - 5) < 1e-9 for p in way)
    # at a lane's end
    loop = (PERIMETER, straight(6, 5, 3, 5), 1)
    route, poses, infos = corner_route(room, [(LANE, straight(1, 5, 5, 5)), (TRANSIT, straight(5, 5, 5, 7)), loop])
    out, segs = bodyfit._round_corners(route, poses, infos)
    end = out[segs[0].end]
    assert (end.x, end.y, end.yaw) == pytest.approx((5 - r, 5, 0)) and out[:segs[0].end] == poses[:segs[0].end]
    assert arc_radius(out[segs[1].start:segs[1].end + 1], (5 - r, 5 + r)) == {r}
    route, poses, infos = corner_route(room, [(LANE, straight(1, 5, 5, 5)), (TRANSIT, straight(5, 5, 5, 7))])
    out, segs = bodyfit._round_corners(route, poses, infos)
    assert out[:segs[0].end] == poses[:infos[0].end] and (out[segs[0].end].x, out[segs[0].end].y) == (5, 5)
    assert max(angle_diff(q.yaw, p.yaw) for p, q in zip(out, out[1:])) <= MAX_ARC_STEP + 1e-9
    assert any(p.x > 5.01 for p in out[segs[1].start:]) and out[-1] == poses[-1]
    # a short lane keeps min_lane_length of it (not a stub with a drive round it as tight as that)
    route, poses, infos = corner_route(room, [(LANE, straight(4.82, 5, 5, 5)), (TRANSIT, straight(5, 5, 5, 7)), loop])
    out, segs = bodyfit._round_corners(route, poses, infos)
    a, b = out[segs[0].start], out[segs[0].end]
    assert segs[0].kind == LANE and math.hypot(b.x - a.x, b.y - a.y) >= route.cfg.min_lane_length - 1e-9
    way = out[:segs[1].end + 1]
    assert b.x < 5 - 1e-9 and max(angle_diff(q.yaw, p.yaw) for p, q in zip(way, way[1:])) <= MAX_ARC_STEP + 1e-9
    # turning round at a lane's end by 150 degrees: the lane no more than turn_radius shorter
    h = math.radians(150)
    route, poses, infos = corner_route(room, [(LANE, straight(1, 5, 5, 5)),
                                              (TRANSIT, straight(5, 5, 5 + 3 * math.cos(h), 5 + 3 * math.sin(h)))])
    out, segs = bodyfit._round_corners(route, poses, infos)
    kept = [p for p in poses[:infos[0].end] if p.x < 5 - r - 1e-9]
    assert out[segs[0].end].x >= 5 - r - 1e-9 and out[:len(kept)] == kept
    # an obstacle in the corner: the tightest
    for block, radius in ((rect(0, 5.03, 4.97, 10), SMOOTH_RADII[-1] * r), (rect(0, 5.005, 4.995, 10), None)):
        route, poses, infos = corner_route(room.difference(Polygon(block)),
                                           [(LANE, lane), (TRANSIT, drive), (LANE, north)])
        out, segs = bodyfit._round_corners(route, poses, infos)
        if radius is None:
            assert (out, segs) == (poses, infos)
        else:
            assert arc_radius(out[segs[1].start:segs[1].end + 1], (5 - radius, 5 + radius)) == {round(radius, 6)}
    route, poses, infos = corner_route(room, [(LANE, lane), (TRANSIT, drive), (LANE, north)])
    route.sharp.add((5.0, 5.0))
    assert bodyfit._round_corners(route, poses, infos) == (poses, infos)


def test_round_corners_s_and_field(monkeypatch):
    """A drive leaving a loop where it bends (no straight way in to round it from): an S onto the drive's way further
    on, the loop as it was. With headland_turns an arc keeps out of the lanes' field where the corner is out of it;
    where none does, with headland_corners 'rounded' the widest into it that gets no more than FIELD_ARC in (its poses
    in route.rounded: no turn in the field for stats, counted on their own), with 'sharp' the corner stays, as it does
    where any arc would get further in (an arc of r gets 0.293 r - 0.02 in here)."""
    loop = sample_arc(3.0, 4.6, -0.6, 1.0, 0.6, 0.1)
    q = loop[-1]
    route, poses, infos = corner_route(Polygon(rect(0, 0, 10, 10)), [(PERIMETER, loop),
                                                                       (TRANSIT, straight(q.x, q.y, q.x, q.y + 2))])
    out, segs = bodyfit._round_corners(route, poses, infos)
    assert out[:len(loop) - 1] == loop[:-1] and segs[0].end == len(loop) - 1
    assert max(angle_diff(b.yaw, a.yaw) for a, b in zip(out, out[1:])) <= MAX_ARC_STEP + 1e-9
    way = out[segs[1].start:]
    assert abs(way[-1].x - q.x) < 1e-9 and any(p.x > q.x + 0.01 for p in way)  # (out to the right, back onto it)
    field = Polygon(rect(0, 5.02, 4.98, 10))
    lane, drive, north = straight(1, 5, 4, 5), join(straight(4, 5, 5, 5), straight(5, 5, 5, 7)), straight(5, 7, 5, 9)
    for corners, deep, r in (('rounded', FIELD_ARC, 0.25), ('sharp', FIELD_ARC, None), ('rounded', 0.03, 0.125),
                             ('rounded', 0.005, None)):
        monkeypatch.setattr(bodyfit, 'FIELD_ARC', deep)
        route, poses, infos = corner_route(Polygon(rect(0, 0, 10, 10)), [(LANE, lane), (TRANSIT, drive),
                                                                         (LANE, north)], headland_corners=corners)
        route.field, route._field = field, prep(field)
        out, segs = bodyfit._round_corners(route, poses, infos)
        assert (out == poses) == (r is None)
        if r is not None:
            way = out[segs[1].start:segs[1].end + 1]
            assert arc_radius(way, (5 - r, 5 + r)) == {r} and not route.clear([(p.x, p.y) for p in way])
            assert all((p.x, p.y) in route.rounded for p in way if field.contains(Point(p.x, p.y)))
            # (along the way from pose to pose)
            turning, arcs, depth = bodyfit._field_turns(route, out, segs)
            assert turning == [] and arcs == 1 and depth == pytest.approx(0.293 * r - 0.02, abs=2e-3) and depth <= deep


def test_turn_at():
    """Where the path turns on the spot a pose TURN_AHEAD before the point, facing the way it came, the segments moved
    on: the one before ends at the point; also at a kink of more than SPIN (OpenMower's FTC turns there the same way),
    not at one of less. Not where the way in is no longer than twice that."""
    pivot = [Pose2D(5, 5, math.pi / 2)] + straight(5, 5, 5, 7)
    route, poses, infos = corner_route(Polygon(rect(0, 0, 10, 10)), [(LANE, straight(1, 5, 5, 5)), (TURN, pivot)])
    out, segs = bodyfit._turn_at(route, poses, infos)
    k = infos[1].start
    assert out[:k] == poses[:k] and out[k + 1:] == poses[k:] and len(out) == len(poses) + 1
    assert (out[k].x, out[k].y, out[k].yaw) == pytest.approx((5 - TURN_AHEAD, 5, 0))
    assert [(s.start, s.end) for s in segs] == [(0, k + 1), (k + 1, len(out) - 1)]
    short = straight(1, 5, 4.96, 5) + [Pose2D(5, 5, 0.0)]
    route, poses, infos = corner_route(Polygon(rect(0, 0, 10, 10)), [(LANE, short), (TURN, pivot)])
    assert bodyfit._turn_at(route, poses, infos) == (poses, infos)
    for turn, ahead in ((20, True), (12, False)):
        h = math.radians(turn)
        drive = join(straight(1, 5, 5, 5), straight(5, 5, 5 + 2 * math.cos(h), 5 + 2 * math.sin(h)))
        route, poses, infos = corner_route(Polygon(rect(0, 0, 10, 10)), [(TRANSIT, drive)])
        out, _ = bodyfit._turn_at(route, poses, infos)
        assert (len(out) == len(poses) + 1) == ahead
        assert any(p == pytest.approx((5 - TURN_AHEAD, 5, 0.0)) for p in out) == ahead


def transit_corners(plan):
    """The poses of drives (ways round the body too) where the heading jumps by more than CORNER_ANGLE."""
    return [i for s in plan.segments if s.kind == TRANSIT for i in range(s.start + 1, s.end + 1)
            if angle_diff(plan.poses[i].yaw, plan.poses[i - 1].yaw) > CORNER_ANGLE]


def test_drives_rounded(monkeypatch):
    """With the body checked the corners of drives and of the ways round the body are arcs where the body fits on one:
    far fewer of them left, nothing sticking out (also against the real edges worked out here on their own, turning on
    the spot spin_margin further off), as well mowed. Where it still turns on the spot a pose close before the
    point. Without the rounding and that pose (body_fit off: the same loops and lanes otherwise), the loops and lanes
    are the same but for the ends a drive's corner was rounded into, turn_radius at most. (The loops as planned, the
    safety net's ways round their corners: trace.repaired drives those anew; the drives between loops kept drives,
    _ring_ways off.)"""
    monkeypatch.setattr('mowbite_planner.rings.repaired', lambda poses, *args, **kw: (poses, 0, 0))
    monkeypatch.setattr(rounds, '_ring_ways', lambda plan, lawn=None: plan)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.3))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, cfg, [TREE, BED])
    off = plan_coverage(GARDEN, [TREE, BED], dataclasses.replace(cfg, body_fit=False), start=(1, 1, 0.0), end=(1, 1))
    monkeypatch.setattr(planner, '_round_corners', lambda route, poses, infos: (poses, infos))
    for module in (planner, rounds):
        monkeypatch.setattr(module, '_turn_at', lambda route, poses, infos: (poses, infos))
    sharp = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    assert len(transit_corners(plan)) < 0.5 * len(transit_corners(sharp))
    report = check_plan(plan)
    assert report['body_out'] == [] and report['left_m2'] <= check_plan(sharp)['left_m2'] + 0.05
    assert outside_rooms(plan, cfg, [GARDEN], [TREE, BED], [cfg.obstacle_margin] * 2, spin=0.05) == []
    spins = [(plan.poses[i - 1], plan.poses[i]) for i in range(1, len(plan.poses)) if i not in plan.section_starts
             and angle_diff(plan.poses[i].yaw, plan.poses[i - 1].yaw) > footprint.SPIN]
    assert spins and all(math.hypot(p.x - q.x, p.y - q.y) <= 2 * TURN_AHEAD + 1e-9 for q, p in spins)
    before = plan_coverage(GARDEN, [TREE, BED], dataclasses.replace(cfg, body_fit=False), start=(1, 1, 0.0),
                           end=(1, 1))
    drives = [(p.x, p.y) for s in before.segments if s.kind == TRANSIT for p in before.poses[s.start:s.end + 1]]
    near = prep(MultiPoint(drives).buffer(cfg.turn_radius + 1e-6))
    planned = {(p.x, p.y) for p in before.poses}
    ahead = {i - 1 for i in range(1, len(off.poses)) if abs(math.hypot(off.poses[i].x - off.poses[i - 1].x,
                                                                         off.poses[i].y - off.poses[i - 1].y)
                                                              - TURN_AHEAD) < 1e-9}
    for one, other, poses in ((off, planned, before.poses), (before, {(p.x, p.y) for p in off.poses}, off.poses)):
        for s in one.segments:
            for i in range(s.start, s.end + 1):
                p = one.poses[i]
                if s.kind != TRANSIT and (p.x, p.y) not in other and not (one is off and i in ahead):
                    assert near.contains(Point(p.x, p.y)), (p, s.kind)


WINDING = [(0.4 * math.sin(0.125 * i), 0.25 * i) for i in range(49)]
WINDING = WINDING + [(x + 0.65 + 0.15 * math.sin(1.3 * y), y) for x, y in WINDING][::-1]


def test_narrow_parts_loops():
    """A winding path 0.5 to 0.8 m wide: narrower than the U-turns need, loops go on in there instead of lanes, the
    pieces they come apart into driven on the way round: shorter, as well mowed (but for what the body doesn't get to
    at the bends and the ends with the margin kept, turning there like on the spot, turning round before an end, and at
    the start, getting there from where it turns whatever way it faces, the same either way), hardly any drives
    between. (Two loops along the edges: three from the body fill it either way, see
    test_loops_turn_round_in_dead_ends.)"""
    path = WINDING
    # (turning without spin_margin: with it the body hardly turns round in there, either way)
    kw = dict(MOWER, **NX60I, angle=math.pi / 2, perimeter_passes=2, spin_margin=0.0)
    lanes = plan_coverage(path, [], PlannerConfig(**kw))
    cfg = PlannerConfig(**dict(kw, narrow_parts='loops'))
    loops = plan_coverage(path, [], cfg)
    check_invariants(loops, cfg)
    # (the lanes' plan mows a little more on its drives, their corners rounded; with the loops from the body it's
    # mostly loops too, turning round in the dead ends the same way: a little longer)
    assert coverage(loops, cfg) > max(0.885, coverage(lanes, cfg) - 0.01)
    assert loops.stats['path_length'] < 0.95 * lanes.stats['path_length']
    drives = [s for s in loops.segments if s.kind == TRANSIT and s.maneuver not in ('body', 'mop_up')]  # (not the
    # ways in place, nor mop_up's)
    assert sum(path_length(loops.poses[s.start:s.end + 1]) for s in drives) < 2.0 and loops.stats['lanes'] == 0
    # a wide area keeps its lanes
    wide = plan_coverage(rect(0, 0, 10, 6), [], cfg)
    assert wide.stats['lanes'] > 10
    with pytest.raises(PlanningError, match='narrow_parts'):
        PlannerConfig(narrow_parts='strips').validate()


def test_loops_turn_round_in_dead_ends():
    """The winding path with three loops along the edges: they fill it (no lanes), each turning round at its ends where
    the body can't follow it round: in along one side as deep as it turns on the spot, round there, out along the other
    (trace.HAIR_TURN; mkay 31.10.), not left to the safety net (it left 4 and 9 m of the loops out at the ends): it
    does next to nothing (1.2 m of the outermost loop keeping the margins like the others, mkay 10.11.), all but the
    tips mowed. Not at a bend of a wider part (test_loop_further_in_round_a_bend). Without arrives the path's end gets a
    way to where the body turns round (bodyfit, own_ends), more of the loops left out there, more mowed all the same."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=math.pi / 2, perimeter_passes=3, spin_margin=0.0))
    own = plan_coverage(WINDING, [], cfg)
    assert check_plan(own)['body_out'] == [] and coverage(own, cfg) > 0.94
    plan = plan_coverage(WINDING, [], cfg, arrives=lambda pose, came: True)
    check_invariants(plan, cfg)
    assert plan.stats['lanes'] == 0 and check_plan(plan)['body_out'] == []
    assert plan.stats['body_fit']['origins']['rings']['m'] < 1.5 and coverage(plan, cfg) > 0.92
    spins = [plan.poses[i] for i in range(1, len(plan.poses)) if i not in plan.section_starts and
             angle_diff(plan.poses[i].yaw, plan.poses[i - 1].yaw) > footprint.SPIN]
    assert any(p.y < 1.5 for p in spins) and any(p.y > 10.5 for p in spins)


def test_passes_worked_out():
    """perimeter_passes -1: as many loops as the lanes' turns need, the strip along the edges they leave mowed."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, perimeter_passes=-1))
    # a U-turn of 0.25 reaches 0.62 past the lane end, 0.15 past the edge may be the body's (robot_width / 2,
    # edge_margin less); lanes 0.13 apart turn into the next by a bulb, its loop's middle 0.39 further ahead
    assert cfg.passes == 8
    assert PlannerConfig(**dict(MOWER, **NX60I, perimeter_passes=-1, turn_types=('u_turn', 'detour'))).passes == 5
    assert PlannerConfig(**dict(MOWER, **NX60I, perimeter_passes=-1, turn_radius=0.5)).passes == 12
    assert PlannerConfig(**dict(MOWER, perimeter_passes=-1)).passes == 6  # no body: the turn's radius, the bulb
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    # (left: the corners, the outer loop turns round them further in, spin_margin further off the edges, at a kink too,
    # and starting away from the corner by the dock, see rings.START_CLEAR)
    assert plan.stats['perimeter_loops'] >= 8 and check_plan(plan)['left_m2'] < 1.6
    with pytest.raises(PlanningError, match='perimeter_passes'):
        PlannerConfig(perimeter_passes=-2).validate()


def test_swept_area_ways_the_blade_apart():
    """Loops exactly the blade's width apart: swept_area keeps the holes between them (GEOS buffered a way along such
    loops into its outline alone, real-mkay/0@mkay planned 0.14 m apart)."""
    def rounded(a, b, r):
        return [(x + r * math.cos(math.radians(a0 + 90 * i / 8)), y + r * math.sin(math.radians(a0 + 90 * i / 8)))
                for x, y, a0 in ((a - r, b - r, 0), (r - a, b - r, 90), (r - a, r - b, 180), (a - r, r - b, 270))
                for i in range(9)]
    width = 0.3
    rings = [rounded(3 - k * width, 2 - k * width, max(0.05, 0.6 - k * width)) for k in range(5)]
    way = affinity.rotate(LineString([p for ring in rings for p in ring + ring[:1]]), 0.37, origin=(0, 0),
                          use_radians=True)
    way = affinity.translate(way, 10.123, -20.456)
    pts = list(way.coords)
    poses = [Pose2D(x, y, math.atan2(q[1] - y, q[0] - x)) for (x, y), q in zip(pts, pts[1:] + pts[-1:])]
    plan = types.SimpleNamespace(poses=poses, section_starts=[0], config=None)
    swept = swept_area(plan, width)
    assert swept.area <= swept_area(plan, width + 1e-4).area
    assert swept.area == pytest.approx(way.buffer(0.5 * width + 1e-4, 4).area, abs=0.01)


@pytest.mark.parametrize('ahead, off', [(0.0, 0.0), (0.17, 0.03)])
def test_left_more(ahead, off):
    """What the blade leaves more on changed runs of poses, worked out where they differ: as from all of both, moved,
    left out, one more run, the other way round, and none where they're the same."""
    cfg = PlannerConfig(mower_width=0.18, blade_ahead=ahead, blade_offset=off)
    free = Polygon([(0, 0), (4, 0), (4, 2), (2.5, 2), (2.5, 1.2), (0, 1.2)], [[(1, .5), (1.3, .5), (1.3, .8), (1, .8)]])
    lines = [[Pose2D(0.1 * i, 0.1 + 0.16 * k, 0.0) for i in range(40)] for k in range(8)]
    bent = [Pose2D(p.x, p.y + 0.06 * math.sin(p.x * 3), 0.18 * math.cos(p.x * 3)) for p in lines[3]]
    olds = [[line for line in lines if line is not lines[5]], [[p for line in lines for p in line]]]
    news = [lines, lines[:3] + [bent] + lines[4:], lines[1:], [lines[0][:15] + lines[0][22:]] + lines[1:],
            [[Pose2D(p.x, p.y, math.pi) for p in reversed(lines[0])]] + lines[1:], [lines[2]]]

    def left(runs):
        return free.difference(blade(cfg, *runs)).area
    for old in olds:
        assert left_more(cfg, old, old, free) == 0.0
        for new in news:
            assert left_more(cfg, old, new, free) == pytest.approx(left(new) - left(old), abs=0.001)
            assert left_more(cfg, new, old, free) == pytest.approx(left(old) - left(new), abs=0.001)


def test_beside(monkeypatch):
    """In threads with processes to plan in: every answer in its place, an error handed on, none without them."""
    names = lambda items: pool.beside(lambda i: (i * i, threading.current_thread().name), items)  # noqa: E731
    assert {name for _, name in names(range(9))} == {threading.current_thread().name}
    monkeypatch.setattr(pool, '_WORKERS', 3)
    got = names(range(40))
    assert [i for i, _ in got] == [i * i for i in range(40)]
    assert threading.current_thread().name not in {name for _, name in got}
    assert pool.beside(str, []) == [] and pool.beside(str, [7]) == ['7']
    with pytest.raises(ZeroDivisionError):
        pool.beside(lambda i: 1 / i, [1, 0, 2])


def test_lane_spacing_auto(monkeypatch):
    """lane_spacing_mode auto: the widest spacing that leaves nothing unmowed with the blade TRACK narrower each side
    (the mower off its way), or the widest asked where that has fewer places in spin_margin or leaves LEFT_GAIN less
    with the whole blade; the same every time, off again with fixed; stats['chosen'] says what it planned with. What
    the plan leaves isn't worked out where the next spacing's loops and lanes leave no less."""
    # (what's left is at the corners the outer loop turns round further in, see
    # test_body_turns_and_lane_ends_stay_inside)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, lane_spacing_mode='auto', edge_margin=0.0))
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, plan.config)
    chosen = plan.stats['chosen']
    assert chosen['mode'] == 'auto' and chosen['perimeter_passes'] == 4 and check_plan(plan)['left_m2'] < 1.15
    widest = dataclasses.replace(cfg, lane_spacing_mode='fixed', overlap=0.15)
    wide = plan_coverage(GARDEN, [TREE, BED], widest, start=(1, 1, 0.0), end=(1, 1))
    places = [spacing.turn_places(p, plan_footprint(p)) for p in (plan, wide)]
    if chosen['lane_spacing'] == pytest.approx(0.85 * 0.18):
        assert plan.poses == wide.poses
    else:
        # (none wider than the blade TRACK narrower each side covers: 0.14 of 0.18, not 0.85 of it)
        assert chosen['lane_spacing'] <= 0.18 - 2 * TRACK + 1e-9 and places[0] <= places[1]
    swept = []
    monkeypatch.setattr(planner, 'swept_area', lambda *args: swept.append(args) or swept_area(*args))
    again = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0), end=(1, 1))
    # (what they leave worked out with the blade TRACK narrower, and as wide as it is to compare two)
    assert [(p.x, p.y) for p in again.poses] == [(p.x, p.y) for p in plan.poses]
    assert {round(args[1], 6) for args in swept} <= {round(0.18 - 2 * TRACK, 6), 0.18}
    # (without the body too: the widest's planned alongside, no places in spin_margin to count)
    bare = plan_coverage(rect(0, 0, 6, 4), [], PlannerConfig(**dict(MOWER, lane_spacing_mode='auto')))
    assert bare.stats['chosen']['mode'] == 'auto' and bare.config.body is False
    fixed = plan_coverage(GARDEN, [TREE, BED], PlannerConfig(**dict(MOWER, **NX60I)), start=(1, 1, 0.0), end=(1, 1))
    assert fixed.stats['chosen'] == {'lane_spacing': 0.13, 'perimeter_passes': 4, 'mode': 'fixed'}
    # a range of one spacing plans that one
    one = PlannerConfig(**dict(MOWER, lane_spacing_mode='auto', lane_spacing_min=0.12, lane_spacing_max=0.12))
    assert plan_coverage(rect(0, 0, 6, 4), [], one).stats['chosen']['lane_spacing'] == pytest.approx(0.12)
    for kw, match in ((dict(lane_spacing_mode='free'), 'lane_spacing_mode'),
                      (dict(lane_spacing_min=0.15, lane_spacing_max=0.1), 'lane_spacing_min'),
                      (dict(lane_spacing_max=0.5), 'lane_spacing_max')):
        with pytest.raises(PlanningError, match=match):
            PlannerConfig(**dict(MOWER, **kw)).validate()


def test_omega():
    for deg in (60, 90, 150, -120, 180):
        loop = omega(Pose2D(1.0, 2.0, 0.3), math.radians(deg), 0.25, 0.05)
        assert (loop[0].x, loop[0].y, loop[-1].x, loop[-1].y) == (1.0, 2.0, 1.0, 2.0)
        assert loop[-1].yaw == pytest.approx(normalize_angle(0.3 + math.radians(deg)))
        assert all(angle_diff(a.yaw, b.yaw) <= math.radians(10.0) + 1e-9 for a, b in zip(loop, loop[1:]))
        assert all(math.hypot(b.x - a.x, b.y - a.y) <= 0.05 + 1e-6 for a, b in zip(loop, loop[1:]))


def test_mowed_near_lane_ends():
    """mowed() skips the poses whose box is far from the lines asked about: the same as looking at every pose, also
    where they come back near them."""
    space = TransitPlanner(Polygon(rect(-1, -1, 31, 11)), 0.05)
    cfg = PlannerConfig(**MOWER)
    route = _Route(cfg, space, space, None, None, None)
    for k in range(6):
        line = [(0.1 * i, 5 + 4 * math.sin(0.2 * i + k)) for i in range(300)]
        route.add(LANE, [Pose2D(x, y, 0.0) for x, y in (line if k % 2 else line[::-1])])
    ends = [(10, 4, 12, 4.5), (20, 2, 20.3, 1)]
    m = 0.5 * cfg.mower_width + cfg.blade_ahead + cfg.waypoint_spacing
    boxes = [(min(x0, x1) - m, min(y0, y1) - m, max(x0, x1) + m, max(y0, y1) + m) for x0, y0, x1, y1 in ends]
    runs = []
    for seg in route.segments:
        run = []
        for p in seg.poses + [None]:
            if p is not None and any(x0 <= p.x <= x1 and y0 <= p.y <= y1 for x0, y0, x1, y1 in boxes):
                run.append(p)
            elif len(run) > 1:
                runs.append(run)
                run = []
            else:
                run = []
    assert len(runs) > 8 and route.mowed(ends, route.segments).wkb == unary_union([route.blade(r) for r in runs]).wkb


def test_drawn_obstacle_stays_for_the_body():
    """With edges recorded the body may be where it was driving round an obstacle, into it along its line. One smaller
    than the body is wide can't have been driven round (the body would have been over all of it): it's drawn (a post, a
    trunk), its line is its real edge, the body keeps the margin off all of it (no lane runs its front over it). A
    bigger one keeps the middle the band leaves."""
    lawn, post, bed = rect(0, 0, 6, 4), circle(2.0, 2.0, 0.12, 16), circle(4.5, 2.0, 0.6, 32)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, perimeter_passes=2, edges='recorded'))
    plan = plan_coverage(lawn, [post, bed], cfg, start=(1, 1, 0.0))
    space = plan.body_space
    assert not space.intersects(Polygon(post).buffer(cfg.obstacle_margin - 0.005))
    assert not space.contains(Point(4.5, 2.0)) and space.contains(Point(4.5 + 0.55, 2.0))
    assert check_plan(plan)['body_out'] == []


def test_body_space_kept(monkeypatch):
    """The body space of the last plans is taken as it is for the same area again (another angle), by every thread:
    the plan is the same as with it worked out afresh, and gets a copy of it. Another margin works it out again. Each
    thread has its own Footprint (shapely's prepared geometries aren't for two threads at once): plans in two at the
    same time are the same."""
    lawn, bed = rect(0, 0, 6, 4), rect(2.5, 1.5, 3.5, 2.5)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, perimeter_passes=2))
    first = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0))
    kept = config._BODY_SPACE.last
    cfg = dataclasses.replace(cfg, angle=0.5)
    again = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0))
    assert config._BODY_SPACE.last is kept and again.body_space is not first.body_space
    del config._BODY_SPACE.last
    config._BODY_SPACES.clear()
    config._FITTED.clear()
    fresh = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0))
    assert config._BODY_SPACE.last is not kept
    assert fresh.poses == again.poses and fresh.body_space.equals(first.body_space)
    other = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0), margins=[0.2])
    assert not other.body_space.equals(fresh.body_space)
    # (another spin_margin: the same space, another Footprint)
    kept, spaces = config._BODY_SPACE.last, len(config._BODY_SPACES)
    plan_coverage(lawn, [bed], dataclasses.replace(cfg, spin_margin=0.0), start=(1, 1, 0.0), margins=[0.2])
    assert config._BODY_SPACE.last[2].spin_margin == 0.0 and kept[2].spin_margin == cfg.spin_margin == 0.05
    assert config._BODY_SPACE.last[1].equals(kept[1]) and len(config._BODY_SPACES) == spaces
    done, worked_out = [], []
    driven = space._driven
    monkeypatch.setattr(space, '_driven', lambda *args: worked_out.append(args) or driven(*args))

    def plan():
        done.append((plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0)).poses, config._BODY_SPACE.last))

    threads = [threading.Thread(target=plan) for _ in range(2)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert [poses for poses, _ in done] == [fresh.poses] * 2 and not worked_out
    assert len({id(own) for _, own in done} | {id(config._BODY_SPACE.last)}) == 3
    # (another outline of the body: another space)
    rounded = plan_coverage(lawn, [bed], dataclasses.replace(cfg, robot_outline=ROUNDED), start=(1, 1, 0.0))
    assert not rounded.body_space.equals(fresh.body_space) and config._BODY_SPACE.last[2].corners == tuple(ROUNDED)


def test_body_fit_kept(monkeypatch):
    """Where _fit_body got to is kept every FIT_KEEP poses: a plan at another angle goes on from where its path (the
    loops) was still the same, the same plan as worked out afresh. Other settings of it start afresh."""
    monkeypatch.setattr(bodyfit, 'FIT_KEEP', 50)
    monkeypatch.setattr(leadin, 'way_onto', lambda route, poses, side: [])  # (the loops from the start on)
    lawn, bed = rect(0, 0, 6, 4), rect(2.5, 1.5, 3.5, 2.5)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.0, perimeter_passes=2))
    config._FITTED.clear()
    plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0))
    (key, (_, _, _, first)), = config._FITTED.items()
    cfg = dataclasses.replace(cfg, angle=0.8)  # (its loops another way than at 0 where _fit_body keeps)
    again = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0))
    kept = config._FITTED[key][3]
    assert list(config._FITTED) == [key] and len(first) > 5 and kept[0] is first[0] and kept[-1] is not first[-1]
    config._FITTED.clear()
    fresh = plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0))
    assert (fresh.poses, fresh.segments, fresh.stats['body_fit']) == (again.poses, again.segments,
                                                                     again.stats['body_fit'])
    monkeypatch.setattr(bodyfit, 'FIT_DRIVE', 0.3)
    plan_coverage(lawn, [bed], cfg, start=(1, 1, 0.0))
    plan_coverage(lawn, [bed], dataclasses.replace(cfg, spin_margin=0.0), start=(1, 1, 0.0))
    plan_coverage(lawn, [bed], dataclasses.replace(cfg, headland_corners='sharp'), start=(1, 1, 0.0))
    assert len(config._FITTED) == 4
    before = set(config._FITTED)
    plan_coverage(lawn, [bed], dataclasses.replace(cfg, robot_outline=ROUNDED), start=(1, 1, 0.0))
    assert set(config._FITTED) - before


def test_body_fit_kept_drive_on(monkeypatch):
    """Driving on reads the poses up to the section's end, the lanes too: a plan at another angle doesn't go on from
    where one before got to past a place it tried to drive on at (on a loop, nothing found: the path jumps there), it
    tries there again."""
    monkeypatch.setattr(bodyfit, 'FIT_KEEP', 50)
    monkeypatch.setattr(bodyfit, 'FIT_PLACE', (0, 0))  # (no other way tried, driving on finds none)
    monkeypatch.setattr(bodyfit, 'FIT_ROUND', 1)  # (a try left for driving on: none with none left)
    tried: List[List[tuple]] = []
    drive_to = _Route.drive_to

    def spy(self, target, heading, head=None, space=None, start=None):
        if start is not None and space is self.transit:  # (driving on)
            tried[-1].append(start[0])
            return None
        return drive_to(self, target, heading, head, space, start)

    monkeypatch.setattr(_Route, 'drive_to', spy)
    config._FITTED.clear()
    for angle in (0.0, 0.5):
        tried.append([])
        plan = plan_coverage(GARDEN, [TREE, BED], PlannerConfig(**dict(MOWER, **NX60I, angle=angle)),
                             start=(1, 1, 0.0), end=(1, 1))
        assert plan.stats['body_fit']['jumps']
    assert tried[0] and tried[0][0] in tried[1]
    config._FITTED.clear()


def test_arriving_the_other_way_turns_into_it():
    """A drive that would arrive facing the other way: a U-turn into it from beside it, no turn on the spot."""
    space = TransitPlanner(Polygon(rect(0, 0, 10, 6)), 0.05)
    route = _Route(PlannerConfig(**FORWARD), space, space, (8.0, 3.0), math.pi, None)
    route.started = True
    poses = route.drive_to((2.0, 3.0), 0.0)
    assert (poses[-1].x, poses[-1].y) == pytest.approx((2.0, 3.0)) and _spins(poses, math.pi, 0.0) == 0
    assert all(space.is_free([(p.x, p.y)]) for p in poses)


def test_check_plan_left_outlines():
    """check_plan's left: the outlines of the pieces left unmowed (for the app to draw), as many as left_pieces says (up
    to LEFT_SHOWN), biggest first, each a closed ring about as big as given, together no more than left_m2."""
    plan = plan_coverage(GARDEN, [TREE, BED], PlannerConfig(**dict(MOWER, **NX60I, angle=0.3)), start=(1, 1, 0.0))
    report = check_plan(plan)
    left = report['left']
    assert left and len(left) == min(report['left_pieces'], LEFT_SHOWN)
    assert [p['m2'] for p in left] == sorted((p['m2'] for p in left), reverse=True)
    for piece in left:
        ring = piece['outline']
        assert ring[0] == ring[-1] and len(ring) >= 4
        assert Polygon(ring).area == pytest.approx(piece['m2'], abs=0.01 + 0.1 * piece['m2'])
    assert sum(p['m2'] for p in left) <= report['left_m2'] + 1e-6


def test_turning_on_the_spot_no_pirouettes():
    """With turn_on_spot a drive whose arcs would turn it round a whole turn without crossing its own way (to just
    behind it, arriving facing the way it left: a pirouette) turns on the spot where it leaves and arrives instead."""
    space = TransitPlanner(Polygon(rect(0, 0, 10, 6)), 0.05)
    cfg = PlannerConfig(**dict(FORWARD, turn_on_spot=True))
    arcs = connect((5.0, 3.0), 0.0, (3.0, 3.0), 0.0, cfg.turn_radius, cfg.waypoint_spacing, space.is_free,
                   space.careful_path)
    assert _arcs(arcs) > 1.5 * math.pi and LineString([(p.x, p.y) for p in arcs]).is_simple
    route = _Route(cfg, space, space, (5.0, 3.0), 0.0, None)
    route.started = True
    poses = route.drive_to((3.0, 3.0), 0.0)
    assert (poses[-1].x, poses[-1].y) == pytest.approx((3.0, 3.0)) and _arcs(poses) < 1e-6
    assert _spins(poses, 0.0, 0.0) == 2


def test_smooth_spins():
    """Without turn_on_spot turns on the spot by more than SPIN_LIMIT become an omega where there's room, never
    backing up."""
    def spins(plan):
        return sum(1 for a, b in zip(plan.poses, plan.poses[1:]) if angle_diff(a.yaw, b.yaw) > SPIN_LIMIT)

    plain = plan_coverage(GARDEN, [TREE, BED], PlannerConfig(**dict(FORWARD, turn_on_spot=True)), start=(1, 1, 0.0))
    cfg = PlannerConfig(**FORWARD)
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0))
    check_invariants(plan, cfg, [TREE, BED])
    assert spins(plan) < spins(plain) / 2 and plan.stats['path_length'] > plain.stats['path_length']
    assert not any(s.reverse for s in plan.segments)


def test_turn_on_spot():
    """turn_on_spot: between lanes on the spot only where that's worth it (here U-turns fit everywhere), no bulbs,
    drives arriving on the spot rather than crossing their own way, the body fitting; as well mowed."""
    def loops(plan):
        # pieces of turns and drives crossing a later piece of their own
        found = 0
        for s in plan.segments:
            if s.kind in (TURN, TRANSIT):
                pts = [(p.x, p.y) for p in plan.poses[s.start:s.end + 1]]
                lines = [LineString(pts[k:k + 2]) for k in range(len(pts) - 1)]
                found += sum(1 for k, a in enumerate(lines) if any(a.crosses(b) for b in lines[k + 2:]))
        return found

    # (without spin_margin: with it no turn on the spot between the lanes fits by the edges here)
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.3, spin_margin=0.0))
    spot = dataclasses.replace(cfg, turn_on_spot=True)
    plan = plan_coverage(GARDEN, [TREE, BED], spot, start=(1, 1, 0.0), end=(1, 1))
    check_invariants(plan, spot, [TREE, BED])
    assert loops(plan) == 0 and plan.stats['turns_bulb'] == 0
    report = check_plan(plan)
    assert report['body_out'] == [] and len(plan.section_starts) == 1
    # (as well mowed by the lanes and turns: mop_up's moves then go where what's left is, as far as they're worth it)
    plain, plan = (plan_coverage(GARDEN, [TREE, BED], dataclasses.replace(c, mop_up=False), start=(1, 1, 0.0),
                                 end=(1, 1)) for c in (cfg, spot))
    assert check_plan(plan)['left_m2'] <= check_plan(plain)['left_m2'] + 0.2
    with pytest.raises(PlanningError, match='turn_on_spot'):
        PlannerConfig(turn_on_spot=1).validate()


def test_one_turn_radius():
    """No turn, drive or loop out tighter than turn_radius (min_turn_radius is it): turning on the spot instead, but
    for a U-turn between lanes where none of it fits, which is rounded as wide as fits (lanes ending earlier for it).
    min_turn_radius, smooth_spins and recorded_margin of before are left out of the settings."""
    def arcs(plan):
        # radii of the runs of turning poses that turn 45 degrees at least (not counting turns on the spot)
        out, i, P = [], 1, plan.poses
        while i < len(P):
            if 1e-3 < angle_diff(P[i - 1].yaw, P[i].yaw) <= math.radians(30):
                j, turn, length = i, 0.0, 0.0
                while j < len(P) and 1e-3 < angle_diff(P[j - 1].yaw, P[j].yaw) <= math.radians(30):
                    turn += abs(normalize_angle(P[j].yaw - P[j - 1].yaw))
                    length += math.hypot(P[j].x - P[j - 1].x, P[j].y - P[j - 1].y)
                    j += 1
                if turn > math.radians(45):
                    out.append(length / turn)
                i = j
            else:
                i += 1
        return out

    cfg = PlannerConfig(**dict(FORWARD, turn_radius=0.2))
    assert cfg.min_turn_radius == 0.2
    plan = plan_coverage(GARDEN, [TREE, BED], cfg, start=(1, 1, 0.0))
    check_invariants(plan, cfg, [TREE, BED])
    # the loops' corners keep their rounding, so count only what the turns and loops out make
    turns = [s for s in plan.segments if s.kind == TURN]  # (a drive's corner may get a tighter arc, _round_corners)
    tight = [s for s in turns if any(r <= 0.2 - 0.02 for r in arcs(
        dataclasses.replace(plan, poses=plan.poses[s.start:s.end + 1])))]
    assert turns and all(s.maneuver == 'u_turn' for s in tight)
    assert cfg.with_overrides({'min_turn_radius': 0.4, 'smooth_spins': False, 'allow_reverse': True,
                               'waypoint_spacing': 0.5, 'recorded_margin': 0.0}) == cfg


def test_angle_increment():
    """angle_steps of angle_increment turn the lanes like angle_offset does, bouncing back in angle_min..angle_max;
    the counts are whole numbers."""
    base = dict(MOWER, angle=0.3)
    steps = plan_coverage(rect(0, 0, 8, 5), [], PlannerConfig(**dict(base, angle_increment=0.1, angle_steps=3)))
    offset = plan_coverage(rect(0, 0, 8, 5), [], PlannerConfig(**dict(base, angle_offset=0.3)))
    assert steps.angle == pytest.approx(offset.angle) == pytest.approx(0.6)
    bounced = plan_coverage(rect(0, 0, 8, 5), [], PlannerConfig(**dict(base, angle_increment=0.1, angle_steps=5,
                                                                         angle_min=0.2, angle_max=0.6)))
    assert bounced.angle == pytest.approx(0.4)  # 0.8 is 0.2 past 0.6: back to 0.4
    for kw in (dict(angle_increment_every=0), dict(angle_steps=-1), dict(angle_steps=1.5)):
        with pytest.raises(PlanningError, match='whole number'):
            PlannerConfig(**kw).validate()


def test_rounded_where_min_turn_radius_doesnt_fit():
    """Lanes 0.27 m apart with a least radius of 0.3: a U-turn as wide as fits (half the way across) before turning
    on the spot, which comes only where that doesn't fit either (spin False: none then); without pivots allowed
    nothing."""
    exit_pose, entry = Pose2D(0.0, 0.0, 0.0), (0.0, 0.27)
    free = lambda pts: True  # noqa: E731
    for spin in (True, False):
        turn = plan_turn(exit_pose, entry, 0.3, 0.05, free, None, ('u_turn', 'pivot'), least=0.3, spin=spin)
        assert turn.name == 'u_turn'
        assert max(p.x for p in turn.pieces[0].poses) == pytest.approx(0.135, abs=0.01)
    room = lambda pts: all(x <= 0.05 for x, _ in pts)  # noqa: E731 - a wall 5 cm ahead
    assert plan_turn(exit_pose, entry, 0.3, 0.05, room, None, ('u_turn', 'pivot'), least=0.3).name == 'pivot'
    assert plan_turn(exit_pose, entry, 0.3, 0.05, room, None, ('u_turn', 'pivot'), least=0.3, spin=False) is None
    assert plan_turn(exit_pose, entry, 0.3, 0.05, free, None, ('u_turn',), least=0.3) is None


def test_no_full_circle_for_straight_on():
    """A target straight ahead (up to rounding) is no arc at all, not one all the way round (a pirouette where the way
    carries on straight: 0 rounded to just under it was 2 pi); dubins from a pose to one further along its line the
    same: straight on."""
    rng = random.Random(5)
    for _ in range(2000):
        h, x, y, d = rng.uniform(-math.pi, math.pi), rng.uniform(-20, 20), rng.uniform(-20, 20), rng.uniform(0.6, 30)
        poses = arc_towards((x, y), h, (x + d * math.cos(h), y + d * math.sin(h)), 0.25, 0.05)
        assert poses is None or sum(abs(angle_diff(q.yaw, p.yaw)) for p, q in zip(poses, poses[1:])) < 1e-6
        a = Pose2D(x, y, h)
        for m in dubins(a, Pose2D(x + d * math.cos(h), y + d * math.sin(h), h), 0.25, 0.05, loops=False):
            ps = m.pieces[0].poses
            assert sum(abs(angle_diff(q.yaw, p.yaw)) for p, q in zip(ps, ps[1:])) < 1e-6


def test_dubins():
    """Dubins' ways end on the entry facing its way, no arc tighter than the radius. Between lanes square to the edge
    the shortest is the U-turn, where the next lane starts further on a U-turn at a slant, shorter than carrying on
    straight first; loops only with loops. With turning the same ways but those turning further."""
    exit_pose = Pose2D(0.0, 0.0, 0.0)
    ways = dubins(exit_pose, Pose2D(0.0, 0.6, math.pi), 0.25, 0.05)
    assert ways[0].name == 'u_turn' and path_length(ways[0].pieces[0].poses) == pytest.approx(0.25 * math.pi + 0.1,
                                                                                               abs=1e-3)
    slant = dubins(exit_pose, Pose2D(0.5, 0.8, math.pi), 0.25, 0.05, loops=False)
    assert [m.name for m in slant] == ['u_turn']
    poses = slant[0].pieces[0].poses
    assert any(p.yaw == pytest.approx(math.atan2(0.3, 0.5)) for p in poses)  # the diagonal
    assert path_length(poses) < path_length(u_turn(0.8, 0.5, 0.25, 0.05).pieces[0].poses) - 0.1
    rng = random.Random(3)
    for _ in range(200):
        a = Pose2D(rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-math.pi, math.pi))
        b = Pose2D(rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-math.pi, math.pi))
        ways = dubins(a, b, 0.25, 0.05)
        assert len(ways) >= 2
        for m in ways:
            ps = m.pieces[0].poses
            assert ps[0] == a and ps[-1] == b
            for p, q in zip(ps, ps[1:]):
                d = math.hypot(q.x - p.x, q.y - p.y)
                assert 1e-7 < d <= 0.05 + 1e-6 and angle_diff(p.yaw, q.yaw) <= 2.0 * math.asin(d / 0.5) + 1e-6
        turning = rng.uniform(0.5, 3.0 * math.pi)
        few = [m.pieces[0].poses for m in dubins(a, b, 0.25, 0.05, turning=turning)]
        assert few == [m.pieces[0].poses for m in ways if m.pieces[0].poses in few]
        for ps in (m.pieces[0].poses for m in ways):
            turned = sum(angle_diff(p.yaw, q.yaw) for p, q in zip(ps, ps[1:]))
            assert turned <= turning + 1e-3 if ps in few else turned > turning - 1e-3


def test_no_loops_between_lanes():
    """The turns between lanes never go round all the way (no loop into the next lane, no omega in place of turning on
    the spot there); with turn_on_spot no bulbs either, turning on the spot where nothing else fits."""
    cfg = PlannerConfig(**dict(MOWER, **NX60I, angle=0.3, spin_margin=0.0))
    for c in (cfg, dataclasses.replace(cfg, turn_on_spot=True)):
        plan = plan_coverage(GARDEN, [TREE, BED], c, start=(1, 1, 0.0), end=(1, 1))
        check_invariants(plan, c, [TREE, BED])
        lanes = [s for s in plan.segments if s.kind == LANE and s.source.startswith('lane')]
        for s in lanes:  # (round each lane from the turn or drive into it to the one out of it)
            k = plan.segments.index(s)
            a = plan.segments[k - 1].start if k else s.start
            b = plan.segments[k + 1].end if k + 1 < len(plan.segments) else s.end
            assert counted(plan.poses[a:b + 1]).loops == 0
        assert plan.stats['turns_bulb'] == 0 or not c.turn_on_spot


def test_drive_into_lane_where_mowed():
    """With min_turn_radius a drive arriving the other way round where a lane starts at the wall ends on a way into
    the lane instead of turning on the spot, the lane starting a little further on, only where the loops along the
    wall mow what that leaves of it; the lane goes on from where the drive ends, forwards."""
    space = TransitPlanner(Polygon(rect(0, 0, 10, 4)))
    cfg = PlannerConfig(**dict(FORWARD))

    def route(loops):
        r = _Route(cfg, space, space, (3.0, 2.3), math.pi, None)
        for x in loops:
            r.add(PERIMETER, sample_straight(x, 0.5, x, 3.5, math.pi / 2, 0.05))
        r.pos, r.heading = (3.0, 2.3), math.pi
        return r

    poses = route(()).drive_to((0.05, 2.0), 0.0, (8.0, 2.0))
    assert _spins(poses, math.pi, 0.0) == 1 and (poses[-1].x, poses[-1].y) == pytest.approx((0.05, 2.0))
    poses = route((0.05, 0.18, 0.31)).drive_to((0.05, 2.0), 0.0, (8.0, 2.0))
    assert _spins(poses, math.pi, 0.0) == 0 and poses[-1].y == 2.0 and 0.1 < poses[-1].x <= 0.55
    assert all(space.is_free([(p.x, p.y)]) for p in poses)
    r = route((0.05, 0.18, 0.31))
    _drive_way(r, LaneKit(r, Polygon(rect(0, 0, 10, 4))),
               Way([(Lane(0, 0.05, 8.0, 2.0), Run((0.05, 2.0), (8.0, 2.0), 0.0))], [], Cost()), {})
    drive, lane = r.segments[-2:]
    assert drive.kind == TRANSIT and lane.kind == LANE and same_position(drive.poses[-1], lane.poses[0])
    assert lane.poses[0].x > 0.1 and all(p.x < q.x for p, q in zip(lane.poses, lane.poses[1:]))
    assert r.lanes[-1][0] == pytest.approx((lane.poses[0].x, lane.poses[0].y))


def test_lanes_left_out_counted_by_why():
    """A lane the blade's offset leaves no room for counts as shortened along an edge, not as one the body would stick
    out of (no body here)."""
    cfg = PlannerConfig(blade_offset=0.12, perimeter_passes=0)
    plan = plan_coverage(rect(0, 0, 10, 6), [], cfg)
    assert any('lanes along an edge shortened' in w for w in plan.warnings)
    assert not any('where the body would stick out at their ends' in w for w in plan.warnings)


def test_next_cell_beside_turned_into_earlier():
    """The next cell's first lane right beside the lane just mowed and the other way round, at a wall where no turn
    fits: the lane just mowed ends a little earlier for a U-turn into it, no turning on the spot."""
    space = TransitPlanner(Polygon(rect(0, 0, 9.23, 4)))  # a wall 3 cm past the lane's end
    cfg = PlannerConfig(**dict(FORWARD, turn_types=('u_turn', 'pivot')))
    r = _Route(cfg, space, space, (1.0, 1.0), 0.0, None)
    r.add(PERIMETER, sample_straight(9.2, 0.2, 9.2, 3.0, math.pi / 2, 0.05))  # along the wall
    lanes = LaneKit(r, Polygon(rect(0, 0, 9.23, 4)))
    lane = Run((1.0, 1.0), (9.2, 1.0), 0.0)
    _drive_way(r, lanes, Way([(Lane(0, 1.0, 9.2, 1.0), lane)], [], Cost()), {})
    _drive_way(r, lanes, Way([(Lane(1, 1.0, 9.2, 1.6), Run((9.2, 1.6), (1.0, 1.6), math.pi))], [], Cost()), {})
    before, turn, after = r.segments[-3:]
    assert before.kind == LANE and turn.kind == TURN and turn.maneuver == 'u_turn' and after.kind == LANE
    assert before.poses[-1].x < 9.2 - 0.05 and after.poses[0].x < 9.2 - 0.05
    assert counted(r.segments[-2].poses).spins == 0


def test_lanes_entered_without_loops():
    """Where the lanes end at a slant and obstacles split them into cells, the turns into a lane never turn on the spot
    where it starts, and nothing gets into a lane round a loop (a drive turns on the spot there only where no way into
    it keeps the body off the walls)."""
    shape = [(0, 0), (8, 0), (8, 6), (0, 8)]
    cfg = PlannerConfig(**dict(MOWER, **NX60I, edges='recorded', perimeter_passes=3,
                               lane_overlap_passes=2, overlap=1 - 0.153 / 0.18, narrow_parts='loops', angle=0.6,
                               obstacle_margin=0.05))
    plan = plan_coverage(shape, [circle(3, 3, 0.8, 16), circle(6, 4.5, 0.6, 12)], cfg, start=(1, 1, 0.0))
    check_invariants(plan, cfg)
    poses = plan.poses
    after = {s.start: k for k, s in enumerate(plan.segments) if s.kind == LANE and k and
             plan.segments[k - 1].kind in (TURN, TRANSIT) and s.source.startswith('lane')}
    for i, k in after.items():
        before = plan.segments[k - 1]
        assert before.kind != TURN or angle_diff(poses[i - 1].yaw, poses[i].yaw) <= SPIN_LIMIT
        assert counted(poses[max(before.start, i - 30):i + 5]).loops == 0
    # (and the corners of the walls the body doesn't get into without backing up: the loops leave them out, and the
    # turns keep spin_margin further off the walls; the outer loop starting away from the corner by the dock)
    report = check_plan(plan)
    assert report['left_m2'] < 1.45 and report['body_out'] == []


# drives off the edges --------------------------------------------------------------------------------------


def test_careful_path_keeps_off_the_edge():
    space = Polygon(rect(0, 0, 12, 6))
    a, b = (1.0, 0.05), (11.0, 0.05)  # along the bottom edge
    plain = TransitPlanner(space)
    assert plain.careful_path(a, b) == [a, b]  # no edge_distance: the shortest way
    careful = TransitPlanner(space, edge_distance=0.4, edge_cost=2.0)
    way = careful.careful_path(a, b)
    assert way[0] == a and way[-1] == b and len(way) == 4
    assert careful.edge_length(way) == pytest.approx(0.7, abs=0.01)  # only getting in and out
    assert careful.edge_length([a, b]) == pytest.approx(10.0)
    assert careful.cost(way) < careful.cost([a, b])
    assert prep(space.buffer(1e-6)).covers(LineString(way))
    # where keeping off costs more than it's worth, the shortest way
    cheap = TransitPlanner(space, edge_distance=0.4, edge_cost=0.01)
    assert cheap.careful_path(a, b) == [a, b]
    # across the middle nothing changes, nor where the shrunk space has no way (a passage narrower than 0.8 m)
    assert careful.careful_path((2.0, 3.0), (10.0, 3.0)) == [(2.0, 3.0), (10.0, 3.0)]
    neck = Polygon([(0, 0), (5, 0), (5, 2.7), (7, 2.7), (7, 0), (12, 0), (12, 6), (7, 6), (7, 3.3), (5, 3.3),
                    (5, 6), (0, 6)])
    narrow = TransitPlanner(neck, edge_distance=0.4, edge_cost=2.0)
    assert narrow.careful_path((1.0, 3.0), (11.0, 3.0)) == narrow.path((1.0, 3.0), (11.0, 3.0))


def test_off_edge_no_way_along_the_edge():
    # two lawns joined by a passage round a half circle: the shortest way bends at every corner of its inner edge
    def space(width):
        line = [(4.5, 4.0), (7.0, 4.0)] + [(7.0 + 4.0 * math.sin(math.pi * i / 32), 4.0 * math.cos(math.pi * i / 32))
                                           for i in range(1, 32)] + [(7.0, -4.0), (4.5, -4.0)]
        return unary_union([Polygon(rect(0, 2, 5, 7)), Polygon(rect(0, -7, 5, -2)),
                            LineString(line).buffer(0.5 * width, cap_style=2, join_style=1)])

    def off(way, room):  # (m the way's bends keep off the edge)
        return min(room.boundary.distance(LineString(leg)) for leg in zip(way[1:-2], way[2:-1]))

    a, b = (2.0, 4.0), (2.0, -4.0)
    room = space(0.5)
    plain, kept = TransitPlanner(room, 0.15), TransitPlanner(room, 0.15, off_edge=0.005)
    along, way = plain.careful_path(a, b), kept.careful_path(a, b)
    assert off(along, room) < 1e-9  # (as ever: a winding way's a lot longer than straight there, the shortest one)
    # off_edge: a way of the corners that keep a distance, no longer than what going round the bends that far out adds
    assert off(way, room) > 0.02 and LineString(way).length < 1.03 * LineString(along).length
    assert prep(room.buffer(1e-6)).covers(LineString(way))
    # the same where the way that keeps its distance isn't much longer than straight there
    assert kept.careful_path(a, (3.0, 6.0)) == plain.careful_path(a, (3.0, 6.0))
    assert kept.careful_path((4.0, 4.0), (8.0, 3.9)) == plain.careful_path((4.0, 4.0), (8.0, 3.9))
    # a way that keeps a distance but is a lot longer (round the other side of a bed, the short one by its edge): not
    # taken, the one of the corners off_edge in
    bed = Polygon(rect(0, 0, 12, 6)).difference(Polygon(rect(3, 0.35, 9, 5.0)))
    short = TransitPlanner(bed, 0.15, off_edge=0.005).careful_path((2.0, 0.2), (10.0, 0.2))
    assert LineString(short).length < 9.0 and all(y < 0.4 for _, y in short)
    # a passage too narrow for a distance: the corners off_edge in, no way along the very edge
    room = space(0.08)
    tight = TransitPlanner(room, 0.15, off_edge=0.005).careful_path(a, b)
    assert off(tight, room) == pytest.approx(0.005, abs=1e-3)
    assert prep(room.buffer(1e-6)).covers(LineString(tight))
    # the planner it makes for edge_distance takes it along
    wide = TransitPlanner(space(0.5), 0.15, edge_distance=0.4, edge_cost=2.0, off_edge=0.005)
    wide.careful_path(a, b)
    assert wide._inner._off_edge == 0.005
    # forget(): the ways kept gone, the same ones again
    kept.forget()
    assert not kept._ways and kept.careful_path(a, b) == way


def test_transits_keep_off_the_edges():
    """transit_edge_distance: the drives keep off the edges between where they start and end (those at lanes' ends by
    the edge themselves)."""
    many = [circle(5 + 6 * i, 5 + 5 * j, 0.6, 12) for i in range(3) for j in range(2)]
    boundary = rect(0, 0, 20, 14)
    near = {}
    for d in (0.0, 0.4):
        cfg = PlannerConfig(**dict(FORWARD, transit_edge_distance=d, transit_clearance=0.05))
        plan = plan_coverage(boundary, many, cfg, start=(1, 1, 0.0), end=(1, 1))
        check_invariants(plan, cfg, many)
        assert coverage(plan, cfg) > 0.9999
        band = TransitPlanner(plan.robot_space, edge_distance=0.4, edge_cost=1.0)
        band.careful_path((1, 1), (2, 2))
        ways = [LineString([(p.x, p.y) for p in plan.poses[s.start:s.end + 1]]) for s in plan.segments
                if s.kind == TRANSIT and s.end > s.start]
        near[d] = sum(band.edge_length(list(substring(w, 0.6, w.length - 0.6).coords)) for w in ways if w.length > 1.2)
    assert near[0.4] < 0.85 * near[0.0]


def test_edge_settings_out_of_range():
    for kw in (dict(transit_edge_distance=-1), dict(transit_edge_cost=math.inf)):
        with pytest.raises(PlanningError, match=list(kw)[0]):
            PlannerConfig(**kw).validate()


# lanes bending around obstacles ----------------------------------------------------------------------------

TREES = [circle(5 + 6 * i, 5 + 5 * j, 0.4, 12) for i in range(4) for j in range(3)]


def test_lane_pieces():
    lane = Lane(0, 0.0, 10.0, 1.0, ((3.0, 4.0, ((3.0, 1.0), (3.5, 1.4), (4.0, 1.0))), (6.0, 6.5, ((6.0, 1.0),
                                                                                                  (6.5, 1.0)))))
    assert lane.pieces() == [(0.0, 3.0), (4.0, 6.0), (6.5, 10.0)]
    assert Lane(0, 1.0, 2.0, 0.0).pieces() == [(1.0, 2.0)]


# route order -----------------------------------------------------------------------------------------------


def brute_force(start, link, end):
    import itertools
    n = len(start)
    best = math.inf
    for order in itertools.permutations(range(n)):
        for ways in itertools.product(*[range(len(start[i])) for i in order]):
            c = start[order[0]][ways[0]] + end[order[-1]][ways[-1]] + sum(
                link(order[k], ways[k], order[k + 1], ways[k + 1]) for k in range(n - 1))
            best = min(best, c)
    return best


def order_cost(found, start, link, end):
    return start[found[0][0]][found[0][1]] + end[found[-1][0]][found[-1][1]] + sum(
        link(i, a, j, b) for (i, a), (j, b) in zip(found, found[1:]))


@pytest.mark.parametrize('seed', range(8))
def test_best_order_finds_the_shortest(seed):
    # items with two ends each (done one way or the other), on a plane
    rnd = random.Random(seed)
    n = 6
    ends = [((rnd.uniform(0, 10), rnd.uniform(0, 10)), (rnd.uniform(0, 10), rnd.uniform(0, 10))) for _ in range(n)]
    ways = [[e, e[::-1]] for e in ends]  # (in, out)
    dist = lambda p, q: math.hypot(p[0] - q[0], p[1] - q[1])  # noqa: E731
    start = [[dist((0, 0), w[0]) for w in ws] for ws in ways]
    end = [[dist((10, 10), w[1]) for w in ws] for ws in ways]
    link = lambda i, a, j, b: dist(ways[i][a][1], ways[j][b][0])  # noqa: E731
    found = best_order(start, link, end)
    assert sorted(i for i, _ in found) == list(range(n))
    greedy = best_order(start, link, end, budget=1)
    cost = order_cost(found, start, link, end)
    assert cost <= order_cost(greedy, start, link, end) + 1e-9
    assert cost <= 1.05 * brute_force(start, link, end) + 1e-9
    assert best_order(start, link, end) == found  # always the same


def test_best_order_small_cases():
    assert best_order([], None, []) == []
    assert best_order([[1.0, 0.5]], None, [[0.0, 2.0]]) == [(0, 0)]


def test_optimized_order_drives_less():
    many = [circle(5 + 6 * i, 5 + 5 * j, 0.6, 12) for i in range(4) for j in range(3)]
    plans = {}
    for b, obs in ((GARDEN, [TREE, BED]), (rect(0, 0, 30, 20), many)):
        for order in ('nearest', 'optimized'):
            cfg = PlannerConfig(**dict(FORWARD, route_order=order))
            plan = plan_coverage(b, obs, cfg, start=(1, 1, 0.0), end=(1, 1))
            check_invariants(plan, cfg, obs)
            assert coverage(plan, cfg) > 0.9999
            plans[len(obs), order] = plan
        assert plans[len(obs), 'optimized'].stats['transit_length'] < \
            0.9 * plans[len(obs), 'nearest'].stats['transit_length']
        # it still ends as close to the dock as the nearest-first order
        gap = {o: math.hypot(plans[len(obs), o].poses[-1].x - 1, plans[len(obs), o].poses[-1].y - 1)
               for o in ('nearest', 'optimized')}
        assert gap['optimized'] <= gap['nearest'] + 0.2
    with pytest.raises(PlanningError, match='route_order'):
        PlannerConfig(route_order='tsp').validate()


# turn types ------------------------------------------------------------------------------------------------


def test_turn_types_in_order_of_preference():
    exit_pose = Pose2D(0.0, 0.0, 0.0)
    entry = (0.0, 0.187)
    # plenty of room for both: the first one listed
    assert plan_turn(exit_pose, entry, 0.25, 0.05, headland(5.0)).name == 'bulb'
    assert plan_turn(exit_pose, entry, 0.25, 0.05, headland(5.0), types=('pivot', 'bulb')).name == 'bulb'
    # a larger radius wins over the order: a smaller bulb before turning on the spot, whatever the list says
    m = plan_turn(exit_pose, entry, 0.25, 0.05, headland(0.26), types=('bulb', 'pivot'))
    assert m.name == 'bulb' and m.radius < 0.25
    # nothing allowed fits
    assert plan_turn(exit_pose, entry, 0.25, 0.05, headland(0.01), types=('bulb',)) is None
    assert PlannerConfig().allowed_turns == ('u_turn', 'bulb', 'detour', 'pivot')
    assert PlannerConfig(turn_on_spot=True).allowed_turns == ('u_turn', 'detour', 'pivot')


@pytest.mark.parametrize('kw, used', [
    (dict(turn_types=('bulb', 'pivot'), perimeter_passes=4), 'bulb'),
    (dict(turn_types=('pivot',)), 'pivot'),
    (dict(perimeter_passes=4), 'bulb'),
])
def test_turn_types_of_a_plan(kw, used):
    cfg = PlannerConfig(**kw)
    plan = plan_coverage(rect(0, 0, 12, 8), [], cfg)
    check_invariants(plan, cfg)
    turns = {k[len('turns_'):]: v for k, v in plan.stats.items() if k.startswith('turns_') and v}
    assert turns == {used: plan.stats['lanes'] - 1}


# lane angle ------------------------------------------------------------------------------------------------


@pytest.mark.parametrize('args, expected', [
    ((0.9,), 0.9),  # no range
    ((0.3, 0.2, 0.5), 0.3),
    # bounces back at the ends, min = max holds it
    ((0.6, 0.2, 0.5), 0.4),
    ((0.9, 0.2, 0.5), 0.3),
    ((-0.2269, 0.2, 0.5), 0.3731),
    ((2.0, 1.0, 1.0), 1.0),
    # however the angle is written
    ((-350 * DEG, 0.0, 50 * DEG), 10 * DEG),
    ((-5 * DEG, 0.0, 50 * DEG), 5 * DEG),
    # lanes already in the range stay, 0 and 180 degrees are the same lanes
    ((200 * DEG, 0.0, 50 * DEG), 20 * DEG),
    ((-160 * DEG, 0.0, 50 * DEG), 20 * DEG),
    ((100 * DEG, 0.0, 50 * DEG), 0.0),
    # half a turn or more allows every direction
    ((2.0, 0.0, math.pi), 2.0),
    ((2.0, -170 * DEG, 170 * DEG), 2.0),
    # max < min is a range across +-180 degrees
    ((-175 * DEG, 170 * DEG, -170 * DEG), 185 * DEG),
    ((160 * DEG, 170 * DEG, -170 * DEG), 180 * DEG),
])
def test_angle_in_range(args, expected):
    assert angle_in_range(*args) == pytest.approx(expected, abs=1e-9)


def test_angle_in_range_like_the_mower():
    def mower(angle, lo, hi):
        # OpenMower's version (MowingBehavior.cpp)
        d = hi - lo
        if d >= math.pi:
            return angle
        width = math.fmod(d, math.pi)
        if width < 0:
            width += math.pi
        if width == 0:
            return lo
        mid = lo + width / 2
        angle = mid + math.remainder(angle - mid, math.pi)
        t = math.fmod(angle - lo, 2 * width)
        if t < 0:
            t += 2 * width
        return lo + (t if t <= width else 2 * width - t)

    rnd = random.Random(1)
    for _ in range(2000):
        lo, hi = rnd.uniform(-math.pi, math.pi), rnd.uniform(-math.pi, math.pi)
        a = rnd.uniform(-4 * math.pi, 4 * math.pi)
        assert abs(math.sin((angle_in_range(a, lo, hi) - mower(a, lo, hi)) / 2)) < 1e-9


def in_range(a, lo, hi):
    """Lanes at a lie in the range lo..hi (lanes have no front)."""
    return any(lo - 1e-9 <= a + k * math.pi <= hi + 1e-9 for k in range(-3, 4))


ANGLE_SHAPES = {
    'rectangle': rect(0, 0, 10, 6),
    'garden': GARDEN,
    'triangle': [(0, 0), (10, 0), (3, 7)],
    'L': [(0, 0), (12, 0), (12, 3), (3, 3), (3, 10), (0, 10)],
}


@pytest.mark.parametrize('name', sorted(ANGLE_SHAPES))
def test_optimal_angle(name):
    boundary = ANGLE_SHAPES[name]
    edge = plan_coverage(boundary, [], PlannerConfig())
    cfg = PlannerConfig(angle_strategy='optimal')
    plan = plan_coverage(boundary, [], cfg)
    check_invariants(plan, cfg)
    assert plan.stats['lanes'] <= edge.stats['lanes']
    assert coverage(plan, cfg) > 0.99
    # within a range of angles
    lo, hi = 20 * DEG, 40 * DEG
    ranged = plan_coverage(boundary, [], PlannerConfig(angle_strategy='optimal', angle_min=lo, angle_max=hi))
    assert in_range(ranged.angle, lo, hi)


@pytest.mark.parametrize('strategy', ['longest_edge', 'min_width', 'optimal'])
@pytest.mark.parametrize('lo, hi', [(20, 40), (100, 130), (150, -160)])
def test_angle_range(strategy, lo, hi):
    cfg = PlannerConfig(angle_strategy=strategy, angle_min=lo * DEG, angle_max=hi * DEG)
    plan = plan_coverage(rect(0, 0, 10, 6), [], cfg)
    assert in_range(plan.angle, lo * DEG, (hi + 360 if hi < lo else hi) * DEG)
    if strategy == 'longest_edge':
        # the longest edge runs at 0 degrees: 20 below 20 bounces back to 40, 180 (the same lanes) 50 past 130
        # bounces back and forth to 120, 180 lies in 150..-160
        assert plan.angle == pytest.approx({20: 40, 100: 120, 150: 0}[lo] * DEG)


# settings --------------------------------------------------------------------------------------------------


def test_with_overrides():
    base = PlannerConfig(angle=0.3)
    cfg = base.with_overrides({'mower_width': 1, 'perimeter_passes': 3, 'turn_types': 'bulb, pivot',
                               'angle': None, 'overlap': None, 'fill_pattern': 'concentric'})
    assert cfg.mower_width == 1.0 and isinstance(cfg.mower_width, float)
    assert cfg.perimeter_passes == 3 and isinstance(cfg.perimeter_passes, int)
    assert cfg.turn_types == ('bulb', 'pivot')
    assert cfg.angle is None  # None means automatic here
    assert cfg.overlap == base.overlap  # here None keeps it
    assert cfg.fill_pattern == 'concentric'
    assert base.mower_width == 0.22 and base.angle == 0.3  # a copy
    assert base.with_overrides({'turn_types': ['k_turn', 'bulb']}).turn_types == ('bulb',)  # (no setting any more)
    other = base.with_overrides({'perimeter_offset': 0, 'angle_min': -1, 'angle_max': 1, 'allow_reverse': True})
    assert isinstance(other.perimeter_offset, float) and isinstance(other.angle_min, float)
    assert not hasattr(other, 'allow_reverse')  # (gone, a stored one of before is left out)
    assert base.with_overrides({}) == base
    with pytest.raises(PlanningError, match='blade_speed, colour'):
        base.with_overrides({'colour': 'green', 'blade_speed': 3000, 'overlap': 0.1})
    cfg.validate()


@pytest.mark.parametrize('kw, end', [
    (dict(fill_pattern='crosshatch'), None),
    (dict(fill_pattern='concentric'), None),
    (dict(perimeter_order='last', perimeter_direction='cw'), (-0.3, 3.0)),
    (dict(angle_strategy='optimal', angle_min=0.1, angle_max=0.5), None),
    (dict(turn_types=('bulb', 'pivot'), lane_order='skip'), (6.0, -0.5)),
    (dict(MOWER, **NX60I), (1.0, 1.0)),
    (dict(MOWER, robot_outline=ROUNDED), (1.0, 1.0)),
])
def test_deterministic_new_settings(kw, end):
    cfg = PlannerConfig(**kw)
    a = plan_coverage(GARDEN, [TREE, BED], cfg, end=end)
    b = plan_coverage(list(GARDEN), [list(TREE), list(BED)], PlannerConfig(**kw), end=end)
    assert a.poses == b.poses and a.segments == b.segments and a.stats.get('body_fit') == b.stats.get('body_fit')


def test_timings():
    plan = plan_coverage(GARDEN, [TREE, BED], PlannerConfig())
    timings = plan.stats['timings']
    assert set(timings) == {'area', 'perimeter', 'remaining', 'lanes', 'route'}
    assert all(isinstance(t, float) and t >= 0.0 for t in timings.values())
    assert sum(timings.values()) <= plan.stats['planning_time'] + 1e-3


# what a review found ---------------------------------------------------------------------------------------


def uncut(plan, cfg, where=None):
    """What the blade doesn't get to of the free space (or of a part of it), with the pieces at least 1 cm
    wide that don't touch the edge (islands, the edge's own corners are up to perimeter_corner_radius)."""
    left = plan.free_space.difference(swept_area(plan, cfg.mower_width))
    if where is not None:
        left = left.intersection(where)
    edge = plan.free_space.boundary.buffer(0.02)
    return left.area, [p for p in getattr(left, 'geoms', [left])
                       if not p.buffer(-0.005).is_empty and not p.intersects(edge)]


@pytest.mark.parametrize('first_corner', [0, 1])
def test_a_pocket_at_the_start_doesnt_lose_the_lawn(first_corner):
    # a tree close to the fence cuts off a corner, the outline starts there: both parts are mowed, as
    # sections of their own
    boundary = rect(0, 0, 12, 8)
    boundary = boundary[first_corner:] + boundary[:first_corner]
    cfg = PlannerConfig()
    plan = plan_coverage(boundary, [circle(0.95, 0.95, 0.8)], cfg)
    check_invariants(plan, cfg)
    assert len(plan.section_starts) == 2 and plan.stats['sections'] == 2
    assert plan.stats['lanes'] > 30 and coverage(plan, cfg) > 0.99


@pytest.mark.parametrize('width', [0.85, 0.9, 0.95, 1.0])
def test_narrow_strips_are_mowed_in_the_middle(width):
    # wider than the loops reach, too narrow for lanes: a loop of its own in the middle
    cfg = PlannerConfig()
    for boundary in (rect(0, 0, 10, width), [(0, 0), (10, 0), (10, width), (3, width), (3, 6), (0, 6)]):
        plan = plan_coverage(boundary, [], cfg)
        check_invariants(plan, cfg)
        assert plan.warnings == NO_BODY
        assert uncut(plan, cfg)[1] == []


@pytest.mark.parametrize('width', [0.97, 1.0, 1.03, 1.06])
def test_a_sliver_of_lane_region_doesnt_hide_a_strip(width):
    # a strip where the lane region is a few cm wide: its pieces are too short for lanes, so they don't count
    # as mowing what's next to them
    t = Polygon(rect(0, 0, 12, 6)).union(Polygon(rect(6 - width / 2, 5.5, 6 + width / 2, 11)))
    cfg = PlannerConfig()
    plan = plan_coverage(list(t.exterior.coords)[:-1], [], cfg)
    check_invariants(plan, cfg)
    assert uncut(plan, cfg)[1] == []
    assert uncut(plan, cfg, Polygon(rect(5, 6.5, 7, 10)))[0] < 1e-4


@pytest.mark.parametrize('kw', [{}, dict(perimeter_passes=4, perimeter_corner_radius=0.4),
                                dict(perimeter_passes=3, mower_width=0.3)])
def test_rounded_loops_leave_no_tuft_between_them(kw):
    cfg = PlannerConfig(**kw)
    plan = plan_coverage(rect(0, 0, 10, 6), [], cfg)
    check_invariants(plan, cfg)
    assert uncut(plan, cfg)[1] == []


def test_end_point_with_the_perimeter_first():
    for end in [(22.0, 8.0), (0.0, 0.0)]:
        plan = plan_coverage(GARDEN, [TREE, BED], PlannerConfig(), end=end)
        last = plan.poses[-1]
        assert math.hypot(last.x - end[0], last.y - end[1]) < 1.5


def test_many_loops_and_settings_that_arent_planned():
    plan = plan_coverage(rect(0, 0, 10, 6), [], PlannerConfig(perimeter_passes=255))
    assert plan.stats['lanes'] == 0 and plan.stats['loops'] > 10  # loops until nothing is left
    for kw in (dict(perimeter_passes=256), dict(perimeter_passes=2.5), dict(perimeter_passes=True),
               dict(lane_overlap_passes=-1), dict(turn_types=()), dict(perimeter_passes=float('nan'))):
        with pytest.raises(PlanningError):
            plan_coverage(rect(0, 0, 5, 5), [], PlannerConfig(**kw))
    with pytest.raises(PlanningError, match='turn_types'):
        PlannerConfig().with_overrides({'turn_types': 5})
    # a lane spacing in mm, a pose every mm: refused before planning
    with pytest.raises(PlanningError, match='poses'):
        plan_coverage(rect(0, 0, 40, 30), [], PlannerConfig(mower_width=0.002, waypoint_spacing=0.001))


def test_jagged_outline_that_simplifies_into_itself():
    # a recorded outline with a point every 2 cm and a lot of noise
    rnd = random.Random(3)
    boundary = [(5 + (4 + rnd.uniform(-0.03, 0.03)) * math.cos(a), 5 + (4 + rnd.uniform(-0.03, 0.03)) * math.sin(a))
                for a in (2 * math.pi * i / 1250 for i in range(1250))]
    cfg = PlannerConfig(simplify_tolerance=0.05)
    plan = plan_coverage(boundary, [], cfg)
    check_invariants(plan, cfg)


def test_transit_across_parts_and_through_a_narrow_passage():
    # two rooms joined by a door 6 cm wide in robot space, narrower than twice the clearance
    space = Polygon(rect(0, 0, 10, 4)).difference(Polygon(rect(4.9, -1, 5.1, 1.97))).difference(
        Polygon(rect(4.9, 2.03, 5.1, 5)))
    tp = TransitPlanner(space, clearance=0.05)
    path = tp.path((4.0, 1.0), (6.0, 1.0))
    assert path is not None and LineString(path).length < 3.0  # through the door
    # where the shrunk space has a way, but a lot longer: a gap of 6 cm next to a long wall
    space = Polygon(rect(0, 0, 10, 10)).difference(Polygon(rect(4.9, 0.06, 5.1, 9)))
    tp = TransitPlanner(space, clearance=0.05)
    path = tp.path((4.0, 1.0), (6.0, 1.0))
    assert path is not None and LineString(path).length < 3.0  # not round the wall
    # a part of the space with no way to it is known at once
    two = Polygon(rect(0, 0, 4, 4)).union(Polygon(rect(6, 0, 10, 4)))
    tp = TransitPlanner(two, clearance=0.05)
    assert tp.path((1, 1), (9, 1)) is None
    assert tp.part((1, 1)) != tp.part((9, 1)) and tp.part((5, 1)) is None
    assert tp._graphs is None  # no graph needed for that


def test_transit_keeps_its_clearance_where_there_is_room():
    """careful_path() (the drives) keeps the clearance off a corner where that's not a lot longer, path() (detours,
    bent lanes) NARROW_CLEARANCE; through a passage narrower than twice the clearance careful_path() still goes."""
    block = Polygon(rect(4, 0, 6, 2.5))
    tp = TransitPlanner(Polygon(rect(0, 0, 10, 5)).difference(block), clearance=0.15)
    short, careful = tp.path((1, 1), (9, 1)), tp.careful_path((1, 1), (9, 1))
    assert 0.04 < LineString(short).distance(block) < 0.06
    assert 0.14 < LineString(careful).distance(block) < 0.16
    assert LineString(careful).length < LineString(short).length + 0.3
    space = Polygon(rect(0, 0, 10, 4)).difference(Polygon(rect(4.9, -1, 5.1, 1.9))).difference(
        Polygon(rect(4.9, 2.1, 5.1, 5)))
    way = TransitPlanner(space, clearance=0.15).careful_path((4.0, 1.0), (6.0, 1.0))
    assert way is not None and LineString(way).length < 3.0  # through the door 20 cm wide


def test_transit_corners_all_at_once(monkeypatch):
    """Which corners a corner sees, worked out for all of them at once (shapely 2): the same ways as one at a time."""
    obstacles = [circle(2 + 3 * i, 2 + 3 * j, 0.5, 24) for i in range(4) for j in range(3)]
    space = Polygon(rect(0, 0, 13, 10)).difference(unary_union([Polygon(o) for o in obstacles])).buffer(-0.11, 9)
    ends = [((0.5, 0.5 + 0.9 * k), (12.5, 9.5 - 0.9 * k)) for k in range(10)]
    tp = TransitPlanner(space, clearance=0.05)
    at_once = [tp.path(a, b) for a, b in ends]
    monkeypatch.setattr(transit, 'covers', None)
    tp = TransitPlanner(space, clearance=0.05)
    assert [tp.path(a, b) for a, b in ends] == at_once and sum(len(way) > 2 for way in at_once) > 5


def test_transit_with_many_round_obstacles_is_quick():
    obstacles = [circle(2 + 3 * i, 2 + 3 * j, 0.5, 24) for i in range(8) for j in range(6)]
    space = Polygon(rect(0, 0, 25, 19)).difference(unary_union([Polygon(o) for o in obstacles])).buffer(-0.11, 9)
    tp = TransitPlanner(space, clearance=0.05)
    t0 = time.perf_counter()
    for k in range(20):
        assert tp.path((0.5, 0.5 + 0.9 * k), (24.5, 18.5 - 0.9 * k)) is not None
    assert time.perf_counter() - t0 < 5.0


@pytest.mark.parametrize('kw, width', [({}, 0.46), ({}, 0.5), ({}, 0.55), (dict(perimeter_passes=3), 0.85),
                                       (dict(perimeter_passes=3), 0.9), (dict(fill_pattern='concentric'), 0.5),
                                       (dict(fill_pattern='concentric'), 0.8)])
def test_strips_where_the_loops_stop_early_are_mowed_in_the_middle(kw, width):
    # a strip off the lawn too narrow for all the loops: a loop in its middle after the last one that fits
    t = Polygon(rect(0, 0, 6, 4)).union(Polygon(rect(2.5, 3.9, 2.5 + width, 8)))
    cfg = PlannerConfig(**kw)
    plan = plan_coverage(list(t.exterior.coords)[:-1], [], cfg)
    check_invariants(plan, cfg)
    assert uncut(plan, cfg)[1] == []


def test_end_point_with_a_narrow_strip_or_a_single_cell():
    # the strip too narrow for lanes is mowed before the lanes, they end at the end point; one cell does too
    strip = Polygon(rect(0, 0, 8, 6)).union(Polygon(rect(-4, 3, 0.5, 3.9)))
    for boundary in (list(strip.exterior.coords)[:-1], rect(0, 0, 8, 6)):
        for end in [(7.8, 0.2), (7.8, 5.8), (0.2, 0.2)]:
            for start in (None, (7.8, 5.8, math.pi)):
                last = plan_coverage(boundary, [], PlannerConfig(), start=start, end=end).poses[-1]
                assert math.hypot(last.x - end[0], last.y - end[1]) < 0.5


@pytest.mark.parametrize('kw', [dict(perimeter_order='last'), dict(fill_pattern='concentric')])
def test_end_point_in_one_of_parts_joined_by_a_path(kw):
    # two walls across the lawn, a path along the top joins the three parts. Going out the outermost loop
    # closest to the end point comes last, going in (concentric) the innermost one
    walls = [rect(4.8, -1, 5.2, 6.5), rect(9.8, -1, 10.2, 6.5)]
    cfg = PlannerConfig(**kw)
    plan = plan_coverage(rect(0, 0, 15, 6), walls, cfg, drivable=[rect(1, 5, 14, 9)], end=(0.3, 1.0))
    check_invariants(plan, cfg, walls)
    last = plan.poses[-1]
    assert last.x < 4.8
    if cfg.perimeter_order == 'last':
        assert math.hypot(last.x - 0.3, last.y - 1.0) == pytest.approx(0.3 - cfg.first_loop_offset, abs=0.02)


def test_blade_checked_along_the_way_back(monkeypatch):
    """Turning on the spot anywhere along a way back the blade's checked BLADE_ALONG apart: a corner of an area not to
    mow between the way's two ends is found (it wasn't with the two ends only)."""
    blade = footprint.Blade(Polygon(rect(0.1495, 0.0995, 0.1505, 0.1005)), 0.11, 0.2, 0.0)
    assert not blade.off_turning(0.0, 0.0, 0.0, 0.0, 0.1, 0.0)
    assert blade.depth(0.0, 0.0, 0.0, 0.0, 0.1, 0.0)[0] > 0.005
    monkeypatch.setattr(footprint, 'BLADE_ALONG', 1.0)
    assert blade.off_turning(0.0, 0.0, 0.0, 0.0, 0.1, 0.0)
    assert blade.depth(0.0, 0.0, 0.0, 0.0, 0.1, 0.0) == (0.0, None)


def test_small_lawn_keeps_its_lanes():
    """A lawn too small for a loop further in than the edge's (RING_AREA) keeps the lanes' region: lanes mow it, not the
    completion stage's bits of loops (3 x 1.4 m with the NX60i's body)."""
    plan = plan_coverage(rect(0, 0, 3, 1.4), [], PlannerConfig(**NX60I))
    kinds = [s.kind for s in plan.segments]
    assert kinds.count(LANE) >= 4 and kinds.count(PERIMETER) <= 5


def test_slivers_smaller_than_the_blade_are_no_parts():
    # beds drawn 5 cm apart, the ends of the gap closed: with OpenMower's perimeter_offset 0 the gap (1 dm2)
    # would be a section of its own
    beds = [rect(2, 1, 3.05, 1.25), rect(3.1, 1, 4, 1.25), rect(3, 0.9, 3.15, 1.02), rect(3, 1.23, 3.15, 1.35)]
    cfg = PlannerConfig(perimeter_offset=0.0)
    plan = plan_coverage(rect(0, 0, 6, 4), beds, cfg)
    check_invariants(plan, cfg, beds)
    assert plan.section_starts == [0] and plan.warnings == NO_BODY
    assert len(getattr(plan.free_space, 'geoms', [plan.free_space])) == 1


def recorded(points, rnd, step=0.02, noise=0.01):
    """An outline as a mower records it: a point every `step`, each a little off."""
    out = []
    for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1]):
        k = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        for j in range(k):
            out.append((x0 + (x1 - x0) * j / k + rnd.uniform(-noise, noise),
                        y0 + (y1 - y0) * j / k + rnd.uniform(-noise, noise)))
    return out


def test_optimal_angle_of_a_recorded_outline_is_quick():
    boundary = recorded(GARDEN, random.Random(1))
    edge = plan_coverage(boundary, [], PlannerConfig())
    # 90 angles, counted on the rings as they are (read once)
    plan = plan_coverage(boundary, [], PlannerConfig(angle_strategy='optimal', angle_step=2 * DEG))
    assert plan.stats['lanes'] <= edge.stats['lanes']
    assert plan.stats['planning_time'] < 8 * edge.stats['planning_time']


def test_settings_and_points_out_of_range():
    with pytest.raises(PlanningError, match='mower_width'):
        PlannerConfig().with_overrides({'mower_width': 10 ** 400})  # too big for a float
    for kw in (dict(mower_width=True), dict(angle=10 ** 400), dict(turn_radius=10.5)):
        with pytest.raises(PlanningError, match=list(kw)[0]):
            PlannerConfig(**kw).validate()
    PlannerConfig(turn_radius=10).validate()
    square = rect(0, 0, 5, 5)
    for kw in (dict(boundary=rect(1e15, 1e15, 1e15 + 10, 1e15 + 6)), dict(boundary=[(0, 0), (2e7, 0), (0, 1)]),
               dict(obstacles=[[(1, 1), (2, 1), (math.nan, 2)]]), dict(drivable=[rect(0, 0, 1e300, 5)]),
               dict(start=(math.inf, 0)), dict(end=(0, math.nan)), dict(end=(-2e7, 0))):
        with pytest.raises(PlanningError, match='map origin'):
            plan_coverage(**{'boundary': square, **kw})
    # a UTM frame is fine
    plan_coverage([(x + 5e5, y + 5.5e6) for x, y in square])


def test_optimal_angle_counts_on_the_outline_as_it_is():
    # on the outline simplified, an edge recorded along the lanes looked straight: 180 degrees won with 18
    # cells, 5 degrees has 7
    rnd = random.Random(0)
    boundary, obstacles = recorded(GARDEN, rnd), [recorded(TREE, rnd), recorded(BED, rnd)]
    cfg = PlannerConfig(angle_strategy='optimal')
    plan = plan_coverage(boundary, obstacles, cfg)
    check_invariants(plan, cfg, obstacles)

    def cost(a):
        return _lane_cost(plan.lane_region, a, cfg.lane_spacing, cfg.min_lane_length, plan.remaining,
                          plan.robot_space, 0.5 * cfg.mower_width)

    # the angles optimal tries: the longest edge's and every 5 degrees
    fallback = round(math.fmod(longest_edge_angle(plan.area), math.pi) % math.pi, 9)
    assert cost(plan.angle) == min(cost(a) for a in [fallback] + [round(i * math.pi / 36, 9) for i in range(36)])
    assert plan.stats['cells'] < 10


def test_narrow_loops_only_where_the_lanes_leave_something():
    # the lanes reach on into a strip along them: where they mow what the loops leave of a narrow strip, no
    # loop goes down its middle
    cfg = PlannerConfig(perimeter_passes=6, perimeter_corner_radius=0.5, mower_width=0.5, overlap=0.1)
    plan = plan_coverage(GARDEN, [TREE, BED], cfg)
    check_invariants(plan, cfg, [TREE, BED])
    assert coverage(plan, cfg) > 0.998  # as much as with a loop down every narrow strip
    sweeps = [LineString([(p.x, p.y) for p in plan.poses[s.start:s.end + 1]]).buffer(0.5 * cfg.mower_width, 4)
              for s in plan.segments]
    rings = [i for i, s in enumerate(plan.segments) if s.maneuver == 'ring']
    for i in rings:
        alone = sweeps[i].difference(unary_union(sweeps[:i] + sweeps[i + 1:]))
        assert alone.intersection(plan.free_space).area > 1e-3
    # without the outline loops they're not dropped: what the lanes leave there no loop mows
    skipped = plan_coverage(GARDEN, [TREE, BED], cfg.with_overrides({'skip_outline_loops': True}))
    assert sum(s.maneuver == 'ring' for s in skipped.segments) > len(rings)


def test_middle_loops_of_many_levels_are_quick():
    # where a part ends between two loops, the loop halfway in is the outer loop's level shrunk by half a step,
    # not the area shrunk again: quicker than the levels themselves (no perimeter loops, whose strips the
    # remaining area takes off too)
    boundary = recorded([(0, 0), (12, 0), (12, 4), (5, 4), (5, 9), (0, 9)], random.Random(1))
    plan = plan_coverage(boundary, [], PlannerConfig(fill_pattern='concentric', perimeter_passes=0))
    timings = plan.stats['timings']
    assert timings['remaining'] < 0.6 * timings['perimeter']


@pytest.mark.parametrize('boundary, obstacles, kw, end', [
    (rect(0, 0, 8, 6), [], dict(perimeter_order='last', perimeter_passes=0), (7.8, 0.2)),
    (rect(0, 0, 8, 6), [], dict(perimeter_order='last', skip_outline_loops=True), (7.8, 0.2)),
    (rect(0, 0, 8, 6), [], dict(skip_lanes=True), (7.8, 0.2)),
    (GARDEN, [TREE, BED], dict(skip_lanes=True), (19.5, 3.75)),
    (GARDEN, [TREE, BED], dict(skip_lanes=True), (0.5, 15.5)),
    (rect(0, 0, 10, 0.9), [], {}, (9.9, 0.45)),
])
def test_end_point_with_whatever_comes_last(boundary, obstacles, kw, end):
    # the lanes with the loops last but none to mow, the loops without lanes (around the obstacle closest to
    # it, or the obstacles first and the innermost loop last), the loop down a lawn too narrow for lanes
    cfg = PlannerConfig(**kw)
    plan = plan_coverage(boundary, obstacles, cfg, end=end)
    check_invariants(plan, cfg, obstacles)
    last = plan.poses[-1]
    assert math.hypot(last.x - end[0], last.y - end[1]) < 0.5


def test_loop_strips_geos_cant_take_away_at_once():
    # GEOS 3.8 (shapely 1.7, ROS Noetic) fails on taking these loops' strips away from the area all at once
    boundary = [(19.868508, 12.652152), (15.045281, 14.226269), (9.227178, 17.914089), (6.886211, 15.714762),
                (3.9026, 17.253419), (3.542747, 12.94652), (3.318829, 7.659646), (2.081996, 5.661724),
                (11.277457, 1.67257), (11.797843, 1.107177), (15.756713, 3.077641), (19.89437, 8.348051)]
    tree = [(9.486004, 4.508636), (9.385437, 5.014221), (9.099046, 5.442835), (8.670431, 5.729226),
            (8.164846, 5.829793), (7.659261, 5.729226), (7.230647, 5.442835), (6.944256, 5.014221),
            (6.843689, 4.508636), (6.944256, 4.003051), (7.230647, 3.574436), (7.659261, 3.288045),
            (8.164846, 3.187478), (8.670431, 3.288045), (9.099046, 3.574436), (9.385437, 4.003051)]
    bed = [(11.720456, 15.208434), (12.227706, 14.986751), (12.380466, 14.377558), (14.634271, 13.585999),
           (13.952782, 14.298917)]
    obstacles = [rect(17.512173, 11.430021, 19.96184, 12.944767), tree, bed]
    cfg = PlannerConfig(mower_width=0.18, overlap=0.0, perimeter_passes=4)
    plan = plan_coverage(boundary, obstacles, cfg)
    check_invariants(plan, cfg, obstacles)
    assert coverage(plan, cfg) > 0.99


def test_no_body_check_is_a_warning():
    """Without the mower's size, or with only a part of it, the body isn't checked: every plan says so first."""
    lawn = rect(0, 0, 6, 4)
    assert plan_coverage(lawn, [], PlannerConfig()).warnings == NO_BODY
    assert plan_coverage(lawn, [], PlannerConfig(robot_front=0.43, robot_rear=0.14)).warnings == [
        'no body check: robot_front, robot_rear set but not robot_width (it takes all three, or robot_outline)']
    for body in (NX60I, {'robot_outline': BODY}):
        cfg = PlannerConfig(**body)
        assert cfg.no_body is None
        assert not any('no body check' in w for w in plan_coverage(lawn, [], cfg).warnings)


def test_settings_at_their_limits():
    """Settings at the limits validate() gives them plan, without a crash: no loops and narrow_parts loops with a part
    too narrow for lanes, a body that ends at base_link (robot_rear or robot_front 0), turn_radius 0 with the body
    checked (no rounded way of no radius: every pose faces the way it drives on). Sizes in mm and no waypoint_spacing
    with the body checked are refused."""
    hourglass = [(0, 0), (4, 1.75), (8, 0), (8, 4), (4, 2.25), (0, 4)]
    cfg = PlannerConfig(perimeter_passes=0, narrow_parts='loops')
    check_invariants(plan_coverage(hourglass, [], cfg), cfg)
    for more in ({'robot_rear': 0.0}, {'robot_front': 0.0}, {'turn_radius': 0.0}):
        cfg = PlannerConfig(**dict(MOWER, **dict(NX60I, **more)))
        plan = plan_coverage(rect(0, 0, 10, 6), [], cfg, start=(1, 1, 0.0), end=(1, 1))
        assert check_plan(plan)['body_out'] == []
        jumps = {s - 1 for s in plan.section_starts[1:]}
        assert not [i for i, (a, b) in enumerate(zip(plan.poses, plan.poses[1:]))
                    if i not in jumps and math.hypot(b.x - a.x, b.y - a.y) > 1e-6 and
                    angle_diff(math.atan2(b.y - a.y, b.x - a.x), a.yaw) > 6.5 * DEG], more
    for bad in (dict(NX60I, robot_width=400.0), dict(NX60I, robot_front=430.0), dict(NX60I, waypoint_spacing=0.0),
                {'robot_outline': [(430, 200), (-140, 200), (-140, -200), (430, -200)]}):
        with pytest.raises(PlanningError):
            PlannerConfig(**bad).validate()


def test_mowing_passes_stay_on_the_lawn():
    """The passes over what a mow left (and mop_up's) stay in the mowing area, a drivable area next to it (another
    lawn, a navigation area) is for the ways between them only."""
    lawn = [(0, 0), (14, 0), (14, 10), (10, 10), (10, 3), (4, 3), (4, 10), (0, 10)]
    cfg = PlannerConfig(**dict(MOWER, **NX60I))
    # (a mow that left a strip across the left arm, up to its edge at the opening the drivable area lies in)
    mowed = Polygon(rect(-1, -1, 15, 11)).difference(Polygon(rect(1.9, 7.8, 4.5, 8.2)))
    plan = plan_coverage(lawn, [], cfg, start=(1, 1, 0.0), end=(1, 1), drivable=[rect(3.5, 2.5, 10.5, 11)],
                         mowed=mowed)
    inside = prep(plan.robot_space.buffer(2e-3))
    passes = [s for s in plan.segments if s.kind == LANE]
    assert passes and all(inside.covers(Point(p.x, p.y)) for s in passes for p in plan.poses[s.start:s.end + 1])


def test_island_loops_without_outline_loops():
    """Loops round the islands but none along the outline (perimeter_passes 0, obstacle_passes 1): an island gets its
    loop where there's room round it, none where it lies so close to the edge that the loop would go back along the
    island itself."""
    cfg = PlannerConfig(perimeter_passes=0, obstacle_passes=1)
    for bed, looped in ((rect(3, 2, 5, 3.5), True), (rect(3, 0.13, 5, 1.63), False)):
        plan = plan_coverage(rect(0, 0, 8, 6), [bed], cfg, start=(1, 1, 0.0))
        check_invariants(plan, cfg, [bed])
        assert any(s.kind == PERIMETER for s in plan.segments) is looped


@pytest.mark.parametrize('body', [{}, NX60I])
def test_obstacles_without_an_area_told(body):
    """Obstacles with fewer than 3 points or all on one line have no area: left out (planned as without them), the
    warnings say so where they lie in the area."""
    lawn = rect(0, 0, 6, 4)
    cfg = PlannerConfig(mower_width=0.3, **body)
    plain = plan_coverage(lawn, [], cfg)
    got = plan_coverage(lawn, [[(1, 1), (2, 2)], [(3, 1), (3, 2), (3, 3)], [(4, 2)], [], [(10, 10), (11, 11)]], cfg)
    assert got.poses == plain.poses and got.segments == plain.segments
    assert [w for w in got.warnings if w not in plain.warnings] == [
        '3 obstacles left out, no area (fewer than 3 points, or all on one line), the first at (1.00, 1.00)']
    assert len(got.warnings) == len(plain.warnings) + 1
    assert plan_coverage(lawn, [[(10, 10), (11, 11)]], cfg).warnings == plain.warnings  # (none in the area)


def test_blade_inside_loops_kept_spliced(monkeypatch):
    """concentric with blade_offset: the loops driven with the blade on their inner side (Loops.blade_in) are so
    with narrow_parts loops too, where the loops further in are spliced into the ones further out (each a copy, the
    mark by its id was lost: driven the wrong way round, the blade 2 offsets off its strip)."""
    from mowbite_planner import rings as rings_module
    area = list(unary_union([Polygon(rect(0, 0, 5, 4)), Polygon(rect(5, 1.6, 8, 2.4))]).exterior.coords)[:-1]
    flip = rings_module.Loops._flip

    def counted(self, ring, *args):
        marked.append(self.blade_in.get(id(ring)) is ring)
        return flip(self, ring, *args)
    monkeypatch.setattr(rings_module.Loops, '_flip', counted)
    got = {}
    for narrow in ('lanes', 'loops'):
        marked = []
        plan_coverage(area, [], PlannerConfig(mower_width=0.18, fill_pattern='concentric', narrow_parts=narrow,
                                              blade_offset=0.2))
        got[narrow] = sum(marked)
    assert got['lanes'] > 0 and got['loops'] == got['lanes']


def test_rest_grid_in_bands(monkeypatch):
    """strokes.Rest.of: the points of a thin piece round a large area come in bands of rows, the same points in the
    same order as one grid over its bounds (that took 197 MB for an 80 x 60 m edge)."""
    import numpy
    import shapely
    from mowbite_planner import strokes
    ring = Polygon(rect(0, 0, 80, 60)).difference(Polygon(rect(0.1, 0.1, 79.9, 59.9)))
    sizes = []
    meshgrid = strokes.numpy.meshgrid

    def counted(*args, **kw):
        got = meshgrid(*args, **kw)
        sizes.append(got[0].size)
        return got
    monkeypatch.setattr(strokes.numpy, 'meshgrid', counted)
    rest = strokes.Rest.of(ring, 0.0, 0.09)
    monkeypatch.setattr(strokes.numpy, 'meshgrid', meshgrid)
    g = math.sqrt(rest.cell)
    x0, y0, x1, y1 = ring.bounds
    gx, gy = (a.ravel() for a in meshgrid(numpy.arange(math.floor(x0 / g) * g + 0.5 * g, x1, g),
                                          numpy.arange(math.floor(y0 / g) * g + 0.5 * g, y1, g)))
    inside = shapely.contains_xy(ring, gx, gy)
    assert numpy.array_equal(rest.pts, numpy.stack([gx[inside], gy[inside]], 1))
    assert max(sizes) <= strokes.GRID_BAND
