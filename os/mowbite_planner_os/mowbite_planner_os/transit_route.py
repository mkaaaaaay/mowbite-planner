"""A drive of its own from one pose to another through the drivable areas (the node's ~/plan_transit), for a robot that
drives the plans itself: from where it is to a plan's first pose, between its sections and areas, to the dock.

The way goes like a coverage plan's drives between its lanes and areas (mowbite_planner.drive's Drive: a short way
through the free space, leaving and arriving on arcs, the bends rounded, turning on the spot only where no arc fits or
with turn_on_spot), the body checked all along as on a plan (mowbite_planner.space's body space and Footprint). It
keeps a drive's distance from the edges where a way does, and is never one along the very edge (TransitPlanner's
off_edge: the body touches the edge there); into a stretch the body just fits it's lined up with the stretch before it
(plan_transit's lined_up). A start or goal by the edge (the dock) may lie a little outside: the stretch from there
straight to where the body fits isn't checked, there's no turning on the spot on it. A start or goal closer to an edge
than its margins (the mower right by a line it recorded) gets a way out where the body stays where it was while the
edges were recorded (leave_edge), every pose checked.
"""

import dataclasses
import math
import threading
from typing import Any, Dict, List, Optional, Sequence, Tuple

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import nearest_points
from shapely.prepared import prep

from mowbite_planner.config import DRAWN_HARD, RECORDED_SLACK, XY, PlannerConfig, PlanningError
from mowbite_planner.drive import Drive
from mowbite_planner.footprint import BLADE_SLACK, SPIN, Blade, Footprint
from mowbite_planner.geometry import QUAD_SEGS, clean_polygon, closed_polygon, inset, joined, polygonal, polygons, union
from mowbite_planner.maneuvers import (closest_on_polyline, dubins, join, path_length, same_position, sample_arc,
                                       sample_straight)
from mowbite_planner.mathutil import Pose2D, angle_diff, normalize_angle
from mowbite_planner.planner import _turning
from mowbite_planner.progress import Stopped, check
from mowbite_planner.space import _body_space, _check_coordinates, _narrow, drawn_ring, margins_of, recorded_space
from mowbite_planner.transit import TransitPlanner

from .easing import eased

# m, the centre keeps this far off an obstacle drawn on a transit: two corners touching are no way through (the search
# lets a mm pass)
DRAWN_TOUCH = 0.005
# m, how deep the centre gets into an obstacle driven round at most on a transit, though the body was there: MowBite OS'
# safety filter stops the mower more than 0.10 m in, the rest is for what it drives off its way
CENTRE_DEEP = 0.05
# m, how far the start or the goal may lie outside of where the body fits by default
MAX_OUTSIDE = 0.5
# m the body may reach into a temporary obstacle at the goal and on the stretch to it outside of where it fits, that
# max_outside lets through unchecked against the areas' edges (as MowBite OS lets a way into the ring round its
# docking station, kStationTolerance); from the start no deeper in than there
SEEN_GOAL = 0.03
# m the blade (blade_off) may go on over an area it's to keep off as deep as it's over it at the start or the goal
# (START_DEPTH at most), from its disc there: the mower a bit off the loop along that area's line it mows
BLADE_NEAR = 0.5
# temporary_obstacles (seen by the robot, kept out of for a while: hard lines, no margin of their own, the robot's
# clearance in them): this many at most, of this many points at most, each within this many m of its centre
TEMPORARY_MAX, TEMPORARY_POINTS, TEMPORARY_REACH = 16, 64, 3.0
# m a temporary obstacle to pass (temporary_passing, one for each of them) may lie past its temporary obstacle's line
PASS_IN = 1e-3
# cut_plan: after a piece the next ones tried at most, no way getting to them, before the rest is left out
CUT_TRIES = 4
# cut_plan: m along a piece after poses left out where a way to it is tried, one after the other
CUT_ENTRIES = (0.0, 0.2, 0.4, 0.7, 1.0, 1.5, 2.5, 4.0)
# cut_plan: the ways tried at most (from and to which of CUT_ENTRIES) after poses left out, before the next piece
CUT_PAIRS = 12
# (m, rad): onto the line through the goal from that far beside it, or off the start's that far, on an S of two arcs
# turning by that much each way (as wide as that takes, none tighter than turn_radius)
MERGES = ((0.3, math.radians(25.0)), (0.3, math.radians(15.0)), (0.5, math.radians(25.0)))
# where no arc gets to the goal or away from the start: arriving or leaving facing this many other ways at most,
# turning on the spot there
SPIN_TRIES = 4
# m, a way through where none keeps a drive's distance from the edge (a strip the body just fits) keeps this far off it:
# on the very edge the body touches it, and is out of it or not as the numbers come out
TIGHT = 0.01
# places a way is led by at most, lined up before a bend the body sticks out at (see plan_transit's lined_up)
VIAS = 6
# m, how deep the body may stick out of where it was while the edges were recorded (the recording room, see leave_edge)
# at a start or goal closer to an edge than its margins: further, the mower and the map don't go together
START_DEPTH = 0.05
# m, how much deeper the body may be in an obstacle than where it was while recording it at a start (slid into it) for
# the way out of there to turn on the spot (no deeper in anywhere, leave_edge's inside); further, straight on only
START_INTO = 0.15
# m2 of the body in an obstacle past that at a start for it to count (_plan_transit's stuck)
STUCK = 1e-6
# m, how much deeper the body may be in an obstacle than where it was while recording it at a start for any way out of
# there (straight on); further the mower and the map don't go together
START_DEEP = 0.3
# m along the line it stands by at most the way out of such a start goes first, where turning there sticks out
ALONG = 3.0
# the headings the way out of such a start tries turning to on the spot, this far apart
OUT_STEP = math.radians(15.0)
# rad, none of those turns is smaller: MowBite OS' follower turns on the spot at the start from 15 deg (corner_angle)
# off its way on only, less it steers off driving, unchecked (some more for the heading's noise)
LEAST_TURN = math.radians(20.0)
# where no way leaves the start (a corner of the recorded loop): turning away on the spot (OUT_STEP apart), then
# straight on to where an arc of turn_radius by AWAY_ARC (rad) fits as ever, at most so many ways on from there tried
AWAY_ARC = math.radians(45.0)
AWAY_TRIES = 6
# the ways tried at most to where one eased onto the goal's loop starts, or from where one eased off the start's ends:
# the furthest off the edge first (30 cm or more: a way gets there nearly always, 20 cm: every second time)
EASE_TRIES = 4
# m, none from or to a place closer than this to one no way got to
EASE_APART = 0.5
# m further out of the drivable areas than at the start the body may get there: MowBite OS' follower refuses a turn on
# the spot by more
AWAY_OUT = 0.05
# m the body may stick out of where it was while the edges were recorded there, past the areas' edges only, unless it
# sticks out further at the start (mkay 01.12.)
AWAY_DEPTH = 0.02
# where turning away doesn't help either: on along the poses the robot mows next (drive_on, as far as it may), m of them
# at most, at most so many, so far apart at most (and the first from the start), its start's offset from them gone
# after ON_BLEND m, ways on from there looked for ON_STEP apart, at most ON_TRIES of them (the limits are said in
# PlanTransit.srv: changed there too)
ON_MAX = 3.0
ON_POSES = 1000
ON_GAP = 0.25
ON_BLEND = 0.6
ON_STEP = 0.1
ON_TRIES = 6
# m the body may stick out of the drivable areas at most driving on, unless it sticks out further at the start (mkay
# 01.12.)
ON_OUT = 0.27
# m, an arc tighter than this is checked turning on the spot at each of its poses too: MowBite OS' follower drives one
# tighter than its min_arc_radius (0.3 on the Tron and the NX60i) so, unchecked
ON_ARC = 0.3
# rad, the headings between which a turn on the spot is checked by the hull of the body at both (_sweeps): a corner's
# arc gets out of it by a fraction of a mm only
SWEEP_STEP = math.radians(3.0)
# m past the areas' edges leave_edge checks only its headings (the room's edge is jagged there, a recorded corner's made
# of headings too), never into an obstacle
SWEEP_OUT = 0.02
# why leave_edge has no way where nothing sticks out too far
NO_WAY_OUT = 'no way out fits'
# the last request's areas, obstacles and settings with their space, body and planners: this thread's next one with the
# same takes them (a plan's sections, the ways home: the same map again and again)
_ROOM = threading.local()
# what ~/plan_transit's code says where it gives no way: a PlanningError's word (plan_transit's: BAD_REQUEST,
# START_OUTSIDE, GOAL_OUTSIDE), NO_WAY for one without, INTERNAL for any other error; NOT_READY and SEARCH_LIMIT are
# the node's
CODES = ('NOT_READY', 'NO_WAY', 'START_OUTSIDE', 'GOAL_OUTSIDE', 'BAD_REQUEST', 'SEARCH_LIMIT', 'INTERNAL')
# ~/cut_plan's (see the .srv)
CUT_CODES = ('NOT_READY', 'BAD_REQUEST', 'SEARCH_LIMIT', 'INTERNAL')


# (m straight on, ((radius, turn), ...) arcs): a way onto the goal or off the start, see plan_transit's drive
Bend = Tuple[float, Tuple[Tuple[float, float], ...]]
# a place on the way and the way it faces there
Via = Tuple[XY, float]


@dataclasses.dataclass
class Transit:
    poses: List[Pose2D]  # base_link, facing the next pose (the last one the way it arrives), forwards only
    length: float  # m
    spins: List[int]  # the poses where it turns on the spot (0: at the start, from the start's heading)
    start_outside: float  # m from the start on where the body isn't checked (the start lay outside)
    goal_outside: float  # m before the goal where it isn't (the goal lies outside)
    warnings: List[str]
    drive_on: float = 0.0  # m driven on first along plan_transit's drive_on (see _driven_on)


def _margins(obstacles, margins: Sequence[Optional[float]], cfg: PlannerConfig) -> List[float]:
    """Each obstacle's margin: its own (margins), else obstacle_margin."""
    try:
        return margins_of([], obstacles, [], [], [], margins, cfg)
    except PlanningError as e:
        e.word = 'BAD_REQUEST'
        raise


def temporary_polygons(temporary: Sequence[Sequence[Sequence[float]]]) -> List[Polygon]:
    """temporary_obstacles as polygons, PlanningError (BAD_REQUEST) where there are too many, one is too big or broken
    (TEMPORARY_MAX, TEMPORARY_POINTS, TEMPORARY_REACH)."""
    if len(temporary) > TEMPORARY_MAX:
        raise PlanningError(f'{len(temporary)} temporary obstacles, {TEMPORARY_MAX} at most', word='BAD_REQUEST')
    out = []
    for t in temporary:
        try:
            _check_coordinates('a temporary obstacle', t)
        except PlanningError as e:
            e.word = 'BAD_REQUEST'
            raise
        if not 3 <= len(t) <= TEMPORARY_POINTS:
            raise PlanningError(f'a temporary obstacle needs 3 to {TEMPORARY_POINTS} points, got {len(t)}',
                                word='BAD_REQUEST')
        poly = closed_polygon(t)
        if poly.is_empty:
            raise PlanningError('a temporary obstacle has no area', word='BAD_REQUEST')
        c = poly.centroid
        if max(math.hypot(p[0] - c.x, p[1] - c.y) for p in t) > TEMPORARY_REACH:
            raise PlanningError(f'a temporary obstacle reaches more than {TEMPORARY_REACH} m from its centre',
                                word='BAD_REQUEST')
        out.append(poly)
    return out


def passing_polygons(temporary: Sequence[Sequence[Sequence[float]]],
                     passing: Sequence[Sequence[Sequence[float]]]) -> Tuple[List[Polygon], List[Polygon]]:
    """(temporary_polygons of temporary, of passing), PlanningError (BAD_REQUEST) where passing isn't one for each of
    temporary in its order lying in it (PASS_IN past its line at most), or none."""
    polys, inner = temporary_polygons(temporary), temporary_polygons(passing)
    if inner and len(inner) != len(polys):
        raise PlanningError(f'{len(inner)} temporary obstacles to pass, {len(polys)} temporary obstacles: one for each '
                            'or none', word='BAD_REQUEST')
    for k, (outer, one) in enumerate(zip(polys, inner) if inner else ()):
        if not outer.buffer(PASS_IN).covers(one):
            raise PlanningError(f'temporary obstacle to pass {k} is not in temporary obstacle {k}', word='BAD_REQUEST')
    return polys, inner


def drawn_union(obstacles, bodies) -> Any:
    """The obstacles drawn (bodies), not driven round."""
    return union([closed_polygon(o) for o in obstacles if drawn_ring(bodies, o)])


def _anywhere(a: Sequence[float], b: Sequence[float]) -> bool:
    """off_drawn's without any obstacle to keep out of."""
    return True


def _deep_in(obstacles, bodies, deep: float = CENTRE_DEEP) -> List[Any]:
    """The obstacles driven round, each deep m inside its line (none of one that's nowhere deeper)."""
    return [p for o in obstacles if not drawn_ring(bodies, o)
            for p in polygons(closed_polygon(o).buffer(-deep, QUAD_SEGS))]


def _drawn(obstacles, bodies, cfg: PlannerConfig, kept: Dict[Any, Any]) -> Tuple[Any, List[Any], List[Any]]:
    """What off_drawn takes, once for a map (kept: _room's): drawn_union, what the centre never goes through however
    deep it is in them: the parts narrower than the body (space._narrow), and where two touch (DRAWN_TOUCH off each);
    and _deep_in."""
    if 'drawn' not in kept:
        drawn, side = drawn_union(obstacles, bodies), max((abs(y) for _, y in cfg.body_outline), default=0.0)
        thin = [p.buffer(-1e-3, QUAD_SEGS) for o in obstacles if drawn_ring(bodies, o)
                for p in polygons(_narrow(closed_polygon(o), side))] if side else []
        parts = [p.buffer(DRAWN_TOUCH, QUAD_SEGS) for p in polygons(drawn)]
        thin += [p for i, a in enumerate(parts) for b in parts[i + 1:] if a.intersects(b)
                 for p in polygons(a.intersection(b))]
        kept['drawn'] = drawn, [p for p in thin if not p.is_empty], _deep_in(obstacles, bodies, CENTRE_DEEP + 1e-3)
    return kept['drawn']


def off_drawn(at: Sequence[float], drawn: Tuple[Any, List[Any], List[Any]]):
    """Whether the centre goes straight from a to b (x, y first) no deeper into the obstacles drawn (_drawn) than it is
    in them at at, nor through a narrow part of one (by its root neither, that deep in there) or where two touch: on the
    way off an edge the body may be in them as far as its band, where two of them meet all along the seam. Into one
    driven round CENTRE_DEEP at most, or as deep as it is in it at at."""
    whole, thin, deep_in = drawn
    if whole.is_empty and not deep_in:
        return _anywhere
    p = Point(at[0], at[1])
    round_ = [d.buffer(-d.boundary.distance(p) - 1e-3, QUAD_SEGS) if d.contains(p) else d for d in deep_in]
    deep = whole.boundary.distance(p) if whole.contains(p) else 0.0
    off = [t.buffer(deep, QUAD_SEGS) if t.distance(p) > deep else t for t in thin if t.distance(p) > 0.0]
    kept = prep(union([whole.buffer(-deep - 1e-3, QUAD_SEGS)] + off + round_))
    return lambda a, b: not kept.intersects(LineString([a[:2], b[:2]]) if a[:2] != b[:2] else Point(a[:2]))


def centre_space(drivable: Sequence[Sequence[Sequence[float]]], obstacles: Sequence[Sequence[Sequence[float]]],
                 cfg: PlannerConfig, bodies=(), margins: Sequence[Optional[float]] = (),
                 temporary: Sequence[Sequence[Sequence[float]]] = (),
                 blade: Optional[Blade] = None) -> Tuple[Any, Optional[Footprint]]:
    """Where the mower's centre may go on a transit (cfg as plan_transit takes it): with the body set where it fits
    sideways driving straight, not in an obstacle drawn, CENTRE_DEEP into one driven round at most (and its Footprint
    there, see plan_transit), without it half the mower_width off the obstacles (and None). margins: each obstacle's
    own (None: obstacle_margin); temporary: temporary obstacles, hard lines with no margin (taken off the map's body
    space as it's kept). blade: kept off its areas (blade_kept), checked with the body. Raises PlanningError where
    that's nowhere."""
    areas = joined([clean_polygon(d) for d in drivable])
    if areas.is_empty:
        raise PlanningError('no drivable areas', word='BAD_REQUEST')
    footprint: Optional[Footprint] = None
    if cfg.body:
        body_space, footprint = _body_space(list(drivable), list(obstacles), _margins(obstacles, margins, cfg),
                                            cfg, bodies=bodies)
        if temporary:
            body_space = polygonal(body_space.difference(union(temporary_polygons(temporary))))
            footprint = Footprint(body_space, footprint.corners, footprint.spin_margin)
        if blade is not None:
            footprint = Footprint(body_space, footprint.corners, footprint.spin_margin, blade=blade)
        space = polygonal(inset(body_space, footprint.half).intersection(areas))
        # (never in an obstacle drawn, also where the body may reach into it, the nose at a corner inwards; nor through
        # where two of them only touch; into one driven round CENTRE_DEEP at most)
        off = union([drawn_union(obstacles, bodies).buffer(DRAWN_TOUCH, QUAD_SEGS)] + _deep_in(obstacles, bodies))
        if space.intersection(off).area > 1e-9:
            space = polygonal(space.difference(off))
    else:
        blocked = union([closed_polygon(o) for o in obstacles] + temporary_polygons(temporary))
        keep = max(cfg.centre_offset, 0.5 * cfg.mower_width)
        space = polygonal(areas.difference(blocked.buffer(keep, QUAD_SEGS))) if not blocked.is_empty else areas
    if blade is not None:  # (driving along them: a loop along their line stays in)
        space = polygonal(space.difference(blade.away.buffer(blade.half + abs(blade.left) - TIGHT, QUAD_SEGS)))
    if space.is_empty:
        raise PlanningError('the body fits nowhere in the drivable areas')
    return space, footprint


def _room(drivable: Sequence[Sequence[Sequence[float]]], obstacles: Sequence[Sequence[Sequence[float]]],
          cfg: PlannerConfig, bodies=(), margins: Sequence[Optional[float]] = (),
          temporary: Sequence[Sequence[Sequence[float]]] = (),
          blade: Optional[Blade] = None) -> Tuple[Any, Optional[Footprint], Dict[Any, Any]]:
    """centre_space() and the planners made in that space so far ({what it's made with: one}, their graphs as far as
    they got, the ways they kept forgotten; and the recording room under 'recorded' once worked out), the last
    request's where this one's areas, obstacles and settings are the same (_ROOM)."""
    key = ([[(float(p[0]), float(p[1])) for p in ring] for ring in drivable],
           [[(float(p[0]), float(p[1])) for p in ring] for ring in obstacles], cfg,
           tuple(None if m is None else float(m) for m in margins)) + ((tuple(bodies),) if bodies else ()) + \
        ((('temporary', tuple(tuple((float(p[0]), float(p[1])) for p in t) for t in temporary)),) if temporary else ()) + \
        ((('blade', blade.key),) if blade is not None else ())
    last = getattr(_ROOM, 'last', None)
    if last is None or last[0] != key:
        space, footprint = centre_space(drivable, obstacles, cfg, bodies, margins, temporary, blade)
        last = _ROOM.last = ((key[0], key[1], dataclasses.replace(cfg)) + key[3:], space, footprint, {})
    for tp in last[3].values():
        if isinstance(tp, TransitPlanner):
            tp.forget()
    return last[1], last[2], last[3]


def recording_room(drivable: Sequence[Sequence[Sequence[float]]], obstacles: Sequence[Sequence[Sequence[float]]],
                   cfg: PlannerConfig, bodies=(), temporary: Sequence[Sequence[Sequence[float]]] = ()) -> Any:
    """Where the body was while the edges were recorded (space._body_space with no margins, RECORDED_SLACK past the
    real edges: on the line the body touches its edge; none past an obstacle that's a hard line, nobody drove there):
    the room of a way out of a start or goal closer to an edge than its margins (leave_edge)."""
    loose = dataclasses.replace(cfg, edge_margin=-RECORDED_SLACK)
    slack = [0.0 if cfg.edges == 'hard' or drawn_ring(bodies, o) == DRAWN_HARD else -RECORDED_SLACK for o in obstacles]
    room = _body_space(list(drivable), list(obstacles), slack, loose, bodies=bodies)[0]
    return polygonal(room.difference(union(temporary_polygons(temporary)))) if temporary else room


def _recorded_rooms(drivable, obstacles, cfg: PlannerConfig, bodies, temporary,
                    kept: Dict[Any, Any]) -> Tuple[Any, Any, Any, Any]:
    """Once for a map (kept: _room's): where the body was while the edges were recorded (recording_room; with the
    obstacles, without), the obstacles and temporary ones, the obstacles but the temporary ones."""
    if 'recorded' not in kept:
        seen = temporary_polygons(temporary)
        mapped = union([closed_polygon(o) for o in obstacles])
        kept['recorded'] = (
            recording_room(drivable, obstacles, cfg, bodies, temporary),
            recording_room(drivable, [], cfg, bodies),
            union([mapped] + seen), polygonal(mapped.difference(union(seen))) if seen else mapped)
    return kept['recorded']


def loose_room(edges: Any, room: Any, off: Any, deep: float) -> Any:
    """room (recording_room's, edges: the one without obstacles) and deep m more past the areas' edges only: there off
    (the obstacles and the temporary ones) is left out, so nothing of them is in it."""
    if deep <= 0:
        return room
    return polygonal(union([room, edges.buffer(deep + 1e-4, QUAD_SEGS).difference(union([edges, off]))]))


def _said(why: str) -> str:
    """why (plan_transit's by_the_edge's) after the start or goal it's of."""
    return (' ' if why.startswith('lies') else ': ') + why


def _depth(room: Any, body: Polygon) -> float:
    """m the body sticks out of room at most (0: in it)."""
    out = body.difference(room)
    if out.is_empty or out.area < 1e-8:
        return 0.0
    return max(room.distance(Point(q)) for g in polygons(out) for q in g.exterior.coords)


def _seen_depth(seen: Any, body: Polygon) -> float:
    """m the body reaches into seen (the temporary obstacles) at most, to the mm (0: not in them)."""
    if seen.is_empty or not body.intersects(seen):
        return 0.0
    lo, hi = 0.0, 0.5 * max(body.bounds[2] - body.bounds[0], body.bounds[3] - body.bounds[1])
    while hi - lo > 1e-3:
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if body.intersects(seen.buffer(-mid, QUAD_SEGS)) else (lo, mid)
    return lo


def _barred(obstacles, cfg: PlannerConfig, bodies, kept: Dict[Any, Any]) -> Any:
    """Once for a map (kept: _room's): where the body may not be for the real edges of the obstacles drawn, no margins
    (one drawn as the centre track: but where the body goes along its line, its narrow parts whole). None recorded and
    no area's edge, hard ones neither: a goal by the dock may lie past it, and one hard area makes edges hard for the
    whole way (node.strictest)."""
    if 'barred' not in kept:
        drawn = [o for o in obstacles if drawn_ring(bodies, o) and not closed_polygon(o).is_empty]
        kept['barred'] = Polygon()
        if drawn:
            x0, y0, x1, y1 = union([closed_polygon(o) for o in drawn]).bounds
            around = [(x0 - 5.0, y0 - 5.0), (x1 + 5.0, y0 - 5.0), (x1 + 5.0, y1 + 5.0), (x0 - 5.0, y1 + 5.0)]
            space = _body_space([around], drawn, [0.0] * len(drawn), dataclasses.replace(cfg, edge_margin=0.0),
                                bodies=bodies)[0]
            kept['barred'] = polygonal(Polygon(around).difference(space))
    return kept['barred']


def _barred_depth(barred: Any, body: Polygon) -> float:
    """m the body reaches into barred (_barred) or, where that's thin (a wall), it into the body, at most."""
    if barred.is_empty or not body.intersects(barred):
        return 0.0
    return max(_seen_depth(barred, body), _seen_depth(body, polygonal(barred.intersection(body.envelope))))


def blade_kept(blade_off: Sequence[Sequence[Sequence[float]]], drivable, start: Sequence[float], goal: Sequence[float],
               cfg: PlannerConfig) -> Optional[Blade]:
    """The blade as it's kept off blade_off (plan_transit's), None where there's nothing: off all of them but where the
    drivable areas are. Where it's over one at the start or the goal already, START_DEPTH at most (else PlanningError),
    it may stay that deep BLADE_NEAR round there."""
    lawn = joined([clean_polygon(d) for d in drivable])
    away = polygonal(union([closed_polygon(r) for r in blade_off]).difference(lawn))
    whole = Blade.of(away, cfg)
    if whole is None:
        return None
    for what, at in (('start', start), ('goal', goal)):
        if len(at) < 3 or at[2] is None:
            continue
        deep, there = whole.depth(float(at[0]), float(at[1]), float(at[2]))
        if there is None:
            continue
        if deep > START_DEPTH:
            raise PlanningError(f'the blade reaches {deep:.2f} m over an area it keeps off at the {what} already')
        away = polygonal(away.difference(whole.away.boundary.buffer(deep + BLADE_SLACK + 1e-3, QUAD_SEGS).intersection(
            Point(there).buffer(whole.half + BLADE_NEAR, QUAD_SEGS))))
    return Blade.of(away, cfg)


def _blade_out(blade: Blade, start: Sequence[float], poses: Sequence[Pose2D]) -> Optional[Pose2D]:
    """The first of poses (a way from start) the blade is over its areas at, turning on the spot there too."""
    last = normalize_angle(float(start[2]))
    for p, off in zip(poses, blade.off([(p.x, p.y, p.yaw) for p in poses])):
        if not off or angle_diff(p.yaw, last) > SPIN and not blade.off_turning(p.x, p.y, last, p.yaw):
            return p
        last = p.yaw
    return None


def _backwards(poses: Sequence[Pose2D], last: float) -> List[Pose2D]:
    """poses the other way round, each facing the way it's left (the next one; on the spot: its own turned round),
    the last one last (its heading where they began)."""
    back = list(reversed(poses))
    out = []
    for p, q in zip(back, back[1:]):
        same = math.hypot(q.x - p.x, q.y - p.y) < 1e-6
        out.append(Pose2D(p.x, p.y, normalize_angle(p.yaw + math.pi) if same else math.atan2(q.y - p.y, q.x - p.x)))
    return out + [Pose2D(back[-1].x, back[-1].y, last)] if back else []


def _headings(yaw: float) -> List[float]:
    """The headings to try turning to on the spot from yaw, the closest first: yaw itself, LEAST_TURN either way, the
    others OUT_STEP apart."""
    turns = [0.0, LEAST_TURN, -LEAST_TURN] + [
        t for k in range(1, int(round(math.pi / OUT_STEP)) + 1) for t in (k * OUT_STEP, -k * OUT_STEP)
        if k * OUT_STEP > LEAST_TURN and t > -math.pi + 1e-9]
    return [normalize_angle(yaw + t) for t in turns]


def _sweeps(room: Footprint, x: float, y: float, yaw0: float, yaw1: float) -> bool:
    """Whether all the body turns over on the spot from yaw0 to yaw1, the shorter way, is in room (Footprint.fits_turn
    without a spin_margin only looks at poses, a thin obstacle fits between two); both ways round within OUT_STEP of a
    half turn (the mower may take either)."""
    if room.blade is not None and not room.blade.off_turning(x, y, yaw0, yaw1):
        return False
    turn = normalize_angle(yaw1 - yaw0)
    for t in [turn] + [turn - math.copysign(2.0 * math.pi, turn)] * (abs(turn) > math.pi - OUT_STEP + 1e-9):
        n = max(1, int(math.ceil(abs(t) / SWEEP_STEP)))
        at = [room.body(x, y, yaw0 + t * k / n) for k in range(n + 1)]
        if not all(room.space.covers(union([a, b]).convex_hull) for a, b in zip(at, at[1:])):
            return False
    return True


def _into(space: Any, inside: Any, deep: float) -> Any:
    """space and deep m more into inside (the obstacles), nowhere else."""
    return polygonal(union([space, space.buffer(deep + 1e-4, QUAD_SEGS).intersection(inside)]))


def leave_edge(at: Pose2D, room: Any, fits: Footprint, clear, rings: Sequence[Sequence[XY]], max_outside: float,
               step: float, edges: Any = None, off: Any = None, inside: Any = None,
               centre=_anywhere) -> Tuple[Optional[List[Pose2D]], str]:
    """(the poses from at to where the body fits as ever, clear: the last one, ''), or (None, why not): for a start
    closer to an edge than its margins, the body staying where it was while the edges were recorded (room; past the
    areas' edges at most as deep out of it as at at, START_DEPTH at most, never into an obstacle or a temporary one:
    edges, off: see loose_room, room has none of them without), turning on the spot without spin_margin. On the spot
    turning (OUT_STEP apart, the closest to its heading first) then straight on, max_outside m at most (as far as
    the body fits as ever from where it first does); where none of those fits, first along the line of rings closest
    to at (the way at faces along it, as far beside it as at), ALONG m at most, from each of its points so. fits:
    the body's Footprint of the ways (room no matter, its corners). inside (the obstacles, a start's): where the body
    is in one further than room has, it may be that deep in the ones it's in all along (_into), no deeper; turning only
    where that's START_INTO at most, else straight on only, START_DEEP at most. centre: where the centre may go
    straight from one point to another (off_drawn)."""
    body, edges = fits.body(at.x, at.y, at.yaw), room if edges is None else edges
    deep = _depth(edges, body)
    if deep > START_DEPTH:
        return None, f'the body is {_depth(room, body):.2f} m inside an obstacle or past an edge of the map'
    space = loose_room(edges, room, Polygon() if off is None else off, deep)
    into = 0.0
    if inside is not None and not inside.is_empty and not Footprint(space, fits.corners).fits_pose(at.x, at.y, at.yaw):
        into = _depth(space, body)
        if into > START_DEEP:
            return None, f'the body is {into:.2f} m inside an obstacle, further than {START_DEEP} m'
        inside = union([g for g in polygons(inside) if g.intersects(body)])  # (the ones it's in, no others)
        space = _into(space, inside, into)
    turning = into <= START_INTO
    loose = Footprint(space, fits.corners, blade=fits.blade)
    if not loose.fits_pose(at.x, at.y, at.yaw):
        into = _depth(loose.space, body)  # (0 where the obstacle is narrower than the body there: no number then)
        much = f'{into:.2f} m ' if into >= 0.01 else ''
        return None, f'the body is {much}inside an obstacle or past an edge of the map'

    over = None if off is None else loose_room(edges, room, off, deep + SWEEP_OUT)
    if into > 0:
        over = _into(loose.space if over is None else over, inside, into + SWEEP_OUT)
    swept = loose if over is None else Footprint(over, fits.corners, blade=fits.blade)

    def turned(x: float, y: float, yaw0: float, yaw1: float) -> bool:
        return loose.fits_turn(x, y, yaw0, yaw1) and _sweeps(swept, x, y, yaw0, yaw1)

    def straight(x: float, y: float, yaw: float) -> Optional[List[Pose2D]]:
        turns = _headings(yaw) if turning else [yaw]
        for h in turns:
            check()  # (a planning stopped from outside ends here, progress.stoppable)
            if angle_diff(h, yaw) > 1e-9 and not turned(x, y, yaw, h):
                continue
            last = None  # (the furthest place it fits as ever, max_outside at most: room to go on from there)
            for k in range(int(max_outside / step + 1e-9) + 1):
                q = (x + k * step * math.cos(h), y + k * step * math.sin(h))
                if not loose.fits_pose(q[0], q[1], h) or not centre((x, y), q):
                    break
                if clear(q, h):
                    last = k, q
                elif last is not None:
                    break
            if last is not None:
                k, q = last
                on = sample_straight(x, y, q[0], q[1], h, step) if k else [Pose2D(x, y, h)]
                return ([Pose2D(x, y, yaw)] if angle_diff(h, yaw) > 1e-9 else []) + on
        return None

    got = straight(at.x, at.y, at.yaw)
    if got is not None:
        return got, ''
    if not turning:
        return None, f'the body is {into:.2f} m inside an obstacle, straight on it doesn\'t get out'
    # along the line closest to at: from the stretch closest to it on, the way at faces along it
    best = None
    for ring in rings:
        n = len(ring)
        for i in range(n):
            a, b = ring[i], ring[(i + 1) % n]
            d = LineString([a, b]).distance(Point(at.x, at.y)) if a != b else math.inf
            if best is None or d < best[0]:
                best = (d, ring, i)
    if best is None:
        return None, NO_WAY_OUT
    _, ring, i = best
    n = len(ring)
    a, b = ring[i], ring[(i + 1) % n]
    along = math.atan2(b[1] - a[1], b[0] - a[0])
    ahead = math.cos(along - at.yaw) >= 0.0
    order = [ring[(i + 1 + k) % n] for k in range(n)] if ahead else [ring[(i - k) % n] for k in range(n)]
    if not ahead:
        along += math.pi
    side = (at.x - a[0]) * math.sin(along) - (at.y - a[1]) * math.cos(along)  # (m to the right of the line, its way)
    poses, went, here = [Pose2D(at.x, at.y, at.yaw)], 0.0, Pose2D(at.x, at.y, at.yaw)
    for p, q in zip(order, order[1:]):
        check()
        if math.hypot(q[0] - p[0], q[1] - p[1]) < 1e-6:
            continue
        h = math.atan2(q[1] - p[1], q[0] - p[0])
        to = (p[0] + side * math.sin(h), p[1] - side * math.cos(h))
        far = math.hypot(to[0] - here.x, to[1] - here.y)
        if far < 1e-6:
            continue
        went += far
        if went > ALONG:
            break
        d = math.atan2(to[1] - here.y, to[0] - here.x)
        leg = sample_straight(here.x, here.y, to[0], to[1], d, step)
        if not (centre((here.x, here.y), to) and turned(here.x, here.y, here.yaw, d) and loose.all_fit(leg) and
                turned(to[0], to[1], d, h)):
            return None, f'no way out fits ({went:.2f} m along the line it stands by the body would stick out)'
        poses = join(poses, leg)
        here = Pose2D(to[0], to[1], h)
        got = straight(here.x, here.y, here.yaw)
        if got is not None:
            return join(poses, got), ''
    return None, NO_WAY_OUT


def _asked(start: Sequence[float], goal: Sequence[float], drivable: Sequence[Sequence[Sequence[float]]],
           obstacles: Sequence[Sequence[Sequence[float]]], cfg: PlannerConfig, goal_straight: float,
           max_outside: float) -> Optional[float]:
    """The goal's heading (None: any) of a request that can be planned, else PlanningError (plan_transit's: the
    request's own mistake)."""
    cfg.validate()
    if len(start) < 3 or len(goal) < 2:
        raise PlanningError('the start needs x, y and yaw, the goal x and y')
    _check_coordinates('the start or goal', [start, goal])
    heading = goal[2] if len(goal) >= 3 and goal[2] is not None else None
    for what, v in (('the start yaw', start[2]), ('the goal yaw', heading), ('goal_straight', goal_straight),
                    ('max_outside', max_outside)):
        if v is not None and not math.isfinite(v):
            raise PlanningError(f'{what} must be a number, got {v!r}')
    if goal_straight < 0 or max_outside < 0:
        raise PlanningError('goal_straight and max_outside must be >= 0')
    if goal_straight > 0 and heading is None:
        raise PlanningError('goal_straight needs a goal yaw')
    for d in drivable:
        _check_coordinates('a drivable area', d)
    for o in obstacles:
        _check_coordinates('an obstacle', o)
    if not cfg.waypoint_spacing > 0:
        raise PlanningError('a transit needs waypoint_spacing > 0')
    return heading


class _NoWayOff(PlanningError):
    """No way leaves the start, though the body fits there, or is at most START_DEPTH out of where it was while the
    edges were recorded."""


def _sticks_out(areas: Any, body: Polygon) -> float:
    """m body is out of areas at most (its corners and points 5 cm apart along its sides looked at)."""
    ring = body.exterior
    n = max(1, int(math.ceil(ring.length / 0.05)))
    return max([areas.distance(Point(q)) for q in ring.coords] +
               [areas.distance(ring.interpolate(k / n, normalized=True)) for k in range(n)])


def _away_room(start: Sequence[float], drivable, obstacles, cfg: PlannerConfig, fits: Footprint, bodies, margins,
               temporary, kept: Dict[Any, Any], keep: float = 0.0, on: bool = False) -> Optional[Footprint]:
    """The body's Footprint in the room to turn away in at start (_turns_off), None where it isn't in it there: where
    the body was while the edges were recorded (recorded_space, all of the obstacles' margins kept off), less the
    temporary obstacles and keep m round them; past the areas' edges AWAY_DEPTH out of there, or as deep as at the
    start (START_DEPTH at most), at most AWAY_OUT further out of the areas than there (on: to drive on in, ON_OUT out of
    them at most, or as far as there), and not at all past the line of one drawn (with edges hard any)."""
    if 'away' not in kept:
        margin_of, rings = _margins(obstacles, margins, cfg), list(drivable)
        areas = joined([clean_polygon(d) for d in rings])
        kept['away'] = (
            recorded_space(rings, [], [], cfg, bodies), recorded_space(rings, list(obstacles), margin_of, cfg, bodies),
            union([closed_polygon(o).buffer(max(0.0, m), QUAD_SEGS) for o, m in zip(obstacles, margin_of)]),
            areas,
            union([clean_polygon(d).boundary.buffer(1.0, QUAD_SEGS) for d in rings
                   if cfg.edges == 'hard' or drawn_ring(bodies, d)]).difference(areas))
    edges, room, blocked, areas, hard = kept['away']
    seen = union(temporary_polygons(temporary)).buffer(keep, QUAD_SEGS)
    x, y, yaw = float(start[0]), float(start[1]), normalize_angle(float(start[2]))
    body = fits.body(x, y, yaw)
    deep = _depth(edges, body)
    if deep > START_DEPTH:
        return None
    deep = max(deep, AWAY_DEPTH)
    # (past the edges only, nothing off the obstacles)
    room = union([room, edges.buffer(deep + 1e-4, QUAD_SEGS).difference(union([edges, blocked]))])
    there = _sticks_out(areas, body)
    most = max(ON_OUT, there + 2e-3) if on else there + AWAY_OUT - 2e-3  # (a buffer's arcs are within a mm)
    by = Footprint(polygonal(room.difference(union([seen, hard])).intersection(areas.buffer(most, QUAD_SEGS))),
                   fits.corners, blade=fits.blade)
    return by if by.fits_pose(x, y, yaw) else None


def _turns_off(start: Sequence[float], room: Footprint, fits: Footprint, space: Any, radius: float, far: float,
               step: float, centre=_anywhere):
    """The ways off a start no way leaves (see AWAY_ARC), the least turn first: on the spot, then straight on, far m at
    most, the body in room and the centre where it may go (off_drawn) all along, each to the first place it fits as ever
    (fits, the centre in space) and an arc of radius away does too."""
    x, y, yaw = float(start[0]), float(start[1]), normalize_angle(float(start[2]))
    given = 0
    for h in _headings(yaw)[1:]:
        check()  # (a planning stopped from outside ends here, progress.stoppable)
        if not _sweeps(room, x, y, yaw, h):
            continue
        for k in range(int(far / step + 1e-9) + 1):
            q = (x + k * step * math.cos(h), y + k * step * math.sin(h))
            if not room.space.covers(union([room.body(x, y, h), room.body(q[0], q[1], h)]).convex_hull) or \
                    not centre((x, y), q):
                break
            if space.covers(Point(q)) and fits.fits_pose(q[0], q[1], h) and any(
                    fits.all_fit(sample_arc(q[0], q[1], h, radius, side * AWAY_ARC, step)) for side in (1.0, -1.0)):
                yield [Pose2D(x, y, yaw)] + (sample_straight(x, y, q[0], q[1], h, step) if k else [Pose2D(x, y, h)])
                given += 1
                break
        if given >= AWAY_TRIES:
            return


def _leaving(start: Sequence[float], goal: Sequence[float], drivable: Sequence[Sequence[Sequence[float]]],
             obstacles: Sequence[Sequence[Sequence[float]]], config: Optional[PlannerConfig], goal_straight: float,
             max_outside: float, bodies, margins: Sequence[Optional[float]],
             temporary: Sequence[Sequence[Sequence[float]]], turn_off: bool, blade: Optional[Blade] = None) -> Transit:
    """_plan_transit, and with turn_off, where no way leaves the start (_NoWayOff, by a corner of the recorded loop):
    first turned away on the spot (_turns_off in _away_room), then on from there as ever, said. The first error where
    that has no way either, or where the time for it is up (Stopped)."""
    def way(at) -> Transit:
        return _plan_transit(at, goal, drivable, obstacles, config, goal_straight, max_outside, bodies, margins,
                             temporary, blade)
    try:
        return way(start)
    except _NoWayOff as e:
        if not turn_off:
            raise
        first = e
    got = _off_start(start, drivable, obstacles, config, max_outside, bodies, margins, temporary, (), way, blade)
    if got is None:
        raise first
    return got


def _off_start(start: Sequence[float], drivable, obstacles, config: Optional[PlannerConfig], max_outside: float, bodies,
               margins, temporary, passing, way, blade: Optional[Blade] = None) -> Optional[Transit]:
    """The way turned away first on the spot (_turns_off in _away_room), then on from there as ever (way(from)), said;
    None where there's none or the time for it is up (Stopped). passing: the body out of these and spin_margin off them
    till it's out of the temporary obstacles (as _turned_away has it), instead of out of those all along."""
    try:
        cfg = _turning(config or PlannerConfig())
        space, fits, kept = _room(drivable, obstacles, cfg, bodies, margins, temporary, blade)
        room = None if fits is None else _away_room(start, drivable, obstacles, cfg, fits, bodies, margins,
                                                    passing or temporary, kept, cfg.spin_margin if passing else 0.0)
        if room is None:
            return None
        yaw = normalize_angle(float(start[2]))
        for off in _turns_off(start, room, fits, space, cfg.turn_radius, max_outside, cfg.waypoint_spacing,
                              off_drawn(start, _drawn(obstacles, bodies, cfg, kept))):
            q = off[-1]
            try:
                rest = way((q.x, q.y, q.yaw))
            except PlanningError as e:
                if e.word not in ('', 'NO_WAY', 'START_OUTSIDE'):
                    raise
                continue
            poses = join(off, rest.poses)
            # (turning at the start at once into the way on where that begins there)
            if rest.start_outside > 0 or angle_diff(poses[0].yaw, yaw) < LEAST_TURN - 1e-6 or \
                    not _sweeps(room, float(start[0]), float(start[1]), yaw, poses[0].yaw):
                continue
            spins = [i for i in range(1, len(poses)) if angle_diff(poses[i].yaw, poses[i - 1].yaw) > SPIN]
            if angle_diff(poses[0].yaw, yaw) > SPIN:
                spins.insert(0, 0)
            return Transit(poses, path_length(poses), spins, 0.0, rest.goal_outside, [
                f'no way leaves the start, turned away by {math.degrees(angle_diff(q.yaw, yaw)):.0f} deg first, the '
                'body where it was while the edges were recorded' + (
                    ', out of the temporary obstacles to pass' if passing else ''), *rest.warnings])
    except Stopped:
        pass
    return None


def checked_on(drive_on: Sequence[Sequence[float]]) -> List[Pose2D]:
    """plan_transit's drive_on ((x, y, yaw) each) as poses, PlanningError (BAD_REQUEST) where there are too many or one
    isn't a number."""
    if len(drive_on) > ON_POSES:
        raise PlanningError(f'{len(drive_on)} poses to drive on along, {ON_POSES} at most', word='BAD_REQUEST')
    if not all(math.isfinite(v) for p in drive_on for v in p[:3]):
        raise PlanningError('a pose to drive on along must be numbers', word='BAD_REQUEST')
    return [Pose2D(float(p[0]), float(p[1]), normalize_angle(float(p[2]))) for p in drive_on]


def _along(start: Pose2D, on: Sequence[Pose2D]) -> List[Pose2D]:
    """The way on from start along on, forwards, ON_MAX m at most: start's offset from it gone evenly after ON_BLEND m,
    each pose facing the next. It ends before the first pose that's more than ON_GAP on, or not ahead (within SPIN of
    the way there and of the heading before: a turn on the spot too); empty where that's the first one already (or it
    faces another way than start)."""
    if not on:
        return []
    c, s = math.cos(on[0].yaw), math.sin(on[0].yaw)
    side = (start.y - on[0].y) * c - (start.x - on[0].x) * s  # (m start is to the left of the line at on[0])
    ahead = (on[0].x - start.x) * math.cos(start.yaw) + (on[0].y - start.y) * math.sin(start.yaw)
    if ahead < 0 or abs(side) > ON_GAP or math.hypot(on[0].x - start.x, on[0].y - start.y) > ON_GAP:
        return []
    out, far, prev = [start], 0.0, start
    last = Pose2D(start.x + side * s, start.y - side * c, start.yaw)  # (beside start, on the line)
    for p in on:
        gap = math.hypot(p.x - last.x, p.y - last.y)
        if gap > ON_GAP or angle_diff(p.yaw, last.yaw) > SPIN:
            break
        if gap < 1e-3:
            last = p
            continue
        if angle_diff(math.atan2(p.y - last.y, p.x - last.x), last.yaw) > SPIN:
            break
        far += gap
        off = side * max(0.0, 1.0 - far / ON_BLEND)
        q = (p.x - off * math.sin(p.yaw), p.y + off * math.cos(p.yaw))
        to = math.atan2(q[1] - prev.y, q[0] - prev.x)
        if far > ON_MAX or angle_diff(to, prev.yaw) > SPIN:
            break
        if len(out) > 1:
            out[-1] = Pose2D(prev.x, prev.y, to)
        prev, last = Pose2D(q[0], q[1], p.yaw), p
        out.append(prev)
    n = next((i for i in range(1, len(out)) if angle_diff(out[i].yaw, out[i - 1].yaw) > SPIN), len(out))
    del out[n:]
    while len(out) > 1 and path_length(out) > ON_MAX:
        out.pop()
    return out if len(out) > 1 else []


def _fits_along(room: Footprint, a: Pose2D, b: Pose2D) -> bool:
    """Whether the body from pose a to b, the next one, is in room: all of it in between (the hull of both), on an arc
    tighter than ON_ARC turning on the spot at either too."""
    if not room.space.covers(union([room.body(a.x, a.y, a.yaw), room.body(b.x, b.y, b.yaw)]).convex_hull):
        return False
    turn = angle_diff(a.yaw, b.yaw)
    return turn < 1e-3 or math.hypot(b.x - a.x, b.y - a.y) / turn >= ON_ARC or \
        _sweeps(room, a.x, a.y, a.yaw, b.yaw) and _sweeps(room, b.x, b.y, a.yaw, b.yaw)


def _ways_on(start: Pose2D, on: Sequence[Pose2D], room: Footprint, fits: Footprint, space: Any, areas: Any,
             radius: float, far: float, step: float, centre=_anywhere):
    """The ways on from start along on (_along) in room, the centre no further out of areas than at start and where it
    may go (off_drawn), (the way, its last pose along on, m to there): to each place, ON_STEP apart, it fits as ever
    (fits, the centre in space) and an arc of radius away does too, or turned away there in room, AWAY_OUT further out
    of areas at most (the first of _turns_off)."""
    out = areas.distance(Point(start.x, start.y)) + 1e-6
    poses, length, looked = _along(start, on), 0.0, 0.0
    for i in range(1, len(poses)):
        check()  # (a planning stopped from outside ends here, progress.stoppable)
        q = poses[i]
        if areas.distance(Point(q.x, q.y)) > out or not _fits_along(room, poses[i - 1], q) or \
                not centre((poses[i - 1].x, poses[i - 1].y), (q.x, q.y)):
            return
        length += math.hypot(q.x - poses[i - 1].x, q.y - poses[i - 1].y)
        if length - looked < ON_STEP - 1e-6:
            continue
        looked = length
        if space.covers(Point(q.x, q.y)) and fits.fits_pose(q.x, q.y, q.yaw) and any(
                fits.all_fit(sample_arc(q.x, q.y, q.yaw, radius, side * AWAY_ARC, step)) for side in (1.0, -1.0)):
            yield poses[:i + 1], i, length
        else:
            # (a corner of the path, not checked when driven: no further out than turning away at a start either)
            there = _sticks_out(areas, room.body(q.x, q.y, poses[i - 1].yaw))
            by = Footprint(polygonal(room.space.intersection(areas.buffer(there + AWAY_OUT - 2e-3, QUAD_SEGS))),
                           room.corners, blade=room.blade)
            for off in _turns_off((q.x, q.y, poses[i - 1].yaw), by, fits, space, radius, far, step, centre):
                yield join(poses[:i + 1], off), i, length
                break


def _driven_on(start: Sequence[float], drivable, obstacles, config: Optional[PlannerConfig], max_outside: float, bodies,
               margins, temporary, on: Sequence[Pose2D], way, blade: Optional[Blade] = None) -> Optional[Transit]:
    """The way first along on (_ways_on) in _away_room's room to drive on in, then on from there as ever (way(from)),
    said (Transit.drive_on: m); None where there's none or the time for it is up (Stopped)."""
    try:
        cfg = _turning(config or PlannerConfig())
        space, fits, kept = _room(drivable, obstacles, cfg, bodies, margins, temporary, blade)
        at = Pose2D(float(start[0]), float(start[1]), normalize_angle(float(start[2])))
        room = None if fits is None else _away_room(start, drivable, obstacles, cfg, fits, bodies, margins, temporary,
                                                    kept, on=True)
        if room is None:
            return None
        found = _ways_on(at, on, room, fits, space, kept['away'][3], cfg.turn_radius, max_outside, cfg.waypoint_spacing,
                         off_drawn(start, _drawn(obstacles, bodies, cfg, kept)))
        for _, (first, last, length) in zip(range(ON_TRIES), found):
            q = first[-1]
            try:
                rest = way((q.x, q.y, q.yaw))
            except PlanningError as e:
                if e.word not in ('', 'NO_WAY', 'START_OUTSIDE'):
                    raise
                continue
            poses = join(first, rest.poses)
            # (all of the turn there, into the way on at once where that begins there)
            if rest.start_outside > 0 or not _sweeps(room, poses[last].x, poses[last].y, poses[last - 1].yaw,
                                                     poses[last].yaw) or \
                    len(first) > last + 1 and angle_diff(poses[last].yaw, poses[last - 1].yaw) < LEAST_TURN - 0.02:
                continue
            spins = [k for k in range(1, len(poses)) if angle_diff(poses[k].yaw, poses[k - 1].yaw) > SPIN]
            return Transit(poses, path_length(poses), spins, 0.0, rest.goal_outside, [
                f'no way leaves the start, driven on {length:.2f} m along the poses to mow first', *rest.warnings],
                length)
    except Stopped:
        pass
    return None


def _turned_away(start: Sequence[float], passing: Any, fits: Footprint, space: Any, max_outside: float,
                 step: float, centre=_anywhere):
    """The ways out of a start boxed in by temporary obstacles (see plan_transit's passing), one after the other:
    turning on the spot there (OUT_STEP apart, the closest to its heading first, SPIN_TRIES at most), then straight on,
    max_outside m at most, the body out of passing's room all along (a Footprint), to the first place it fits (fits,
    the centre in space)."""
    x, y, yaw = float(start[0]), float(start[1]), normalize_angle(float(start[2]))
    turns = _headings(yaw)
    given = 0
    for h in turns:
        check()  # (a planning stopped from outside ends here, progress.stoppable)
        # (all it sweeps over, also where spin_margin 0 has fits_turn check its poses 10 deg apart only)
        if angle_diff(h, yaw) > 1e-9 and not (passing.fits_turn(x, y, yaw, h) and _sweeps(passing, x, y, yaw, h)):
            continue
        for k in range(int(max_outside / step + 1e-9) + 1):
            q = (x + k * step * math.cos(h), y + k * step * math.sin(h))
            if not passing.fits_pose(q[0], q[1], h) or not centre((x, y), q):
                break
            if space.covers(Point(q)) and fits.fits_pose(q[0], q[1], h):
                on = sample_straight(x, y, q[0], q[1], h, step) if k else [Pose2D(x, y, h)]
                yield ([Pose2D(x, y, yaw)] if angle_diff(h, yaw) > 1e-9 else []) + on
                given += 1
                break
        if given >= SPIN_TRIES:
            return


def _getting_off(start: Sequence[float], goal: Sequence[float], drivable: Sequence[Sequence[Sequence[float]]],
                 obstacles: Sequence[Sequence[Sequence[float]]], config: Optional[PlannerConfig],
                 goal_straight: float, max_outside: float, bodies, margins: Sequence[Optional[float]],
                 temporary: Sequence[Sequence[Sequence[float]]], passing: Sequence[Sequence[Sequence[float]]],
                 turn_off: bool, blade: Optional[Blade] = None) -> Transit:
    """_plan_transit (see there; with turn_off turned away first where no way leaves the start, see _leaving), and
    where no way leaves the start with the temporary obstacles, the body boxed in there by them (turning round on the
    spot either way sticks into one): passing, one for each of temporary, smaller (the robot's clearance driving past
    them), the way out of there turning on the spot and straight on with the body out of these instead (_turned_away),
    then on from where it's out of the temporary obstacles, said."""
    if not passing:
        return _leaving(start, goal, drivable, obstacles, config, goal_straight, max_outside, bodies, margins,
                        temporary, turn_off, blade)
    passing_polygons(temporary, passing)
    try:
        return _leaving(start, goal, drivable, obstacles, config, goal_straight, max_outside, bodies, margins,
                        temporary, turn_off, blade)
    except PlanningError as e:
        if e.word not in ('', 'NO_WAY', 'START_OUTSIDE'):
            raise
        first = e
    cfg = _turning(config or PlannerConfig())
    space, fits, kept = _room(drivable, obstacles, cfg, bodies, margins, temporary, blade)
    x, y, yaw = float(start[0]), float(start[1]), normalize_angle(float(start[2]))
    if fits is None or fits.fits_turn(x, y, yaw, yaw + 0.99 * math.pi) or \
            fits.fits_turn(x, y, yaw, yaw - 0.99 * math.pi):
        raise first
    _, by = centre_space(drivable, obstacles, cfg, bodies, margins, passing, blade)  # (once: the kept room stays)
    step = cfg.waypoint_spacing
    centre = off_drawn(start, _drawn(obstacles, bodies, cfg, kept))
    for out in _turned_away(start, by, fits, space, max_outside, step, centre):
        q = out[-1]
        try:
            rest = _plan_transit((q.x, q.y, q.yaw), goal, drivable, obstacles, config, goal_straight, max_outside,
                                 bodies, margins, temporary, blade)
        except PlanningError as e:
            if e.word not in ('', 'NO_WAY', 'START_OUTSIDE'):
                raise
            continue
        if rest.start_outside > 0:  # (a stretch unchecked from where it turned away: not the start's)
            continue
        poses = join(out, rest.poses) if rest.poses else out
        spins = [i for i in range(1, len(poses)) if angle_diff(poses[i].yaw, poses[i - 1].yaw) > SPIN]
        if poses and angle_diff(poses[0].yaw, yaw) > SPIN:
            spins.insert(0, 0)
        return Transit(poses, path_length(poses), spins, rest.start_outside, rest.goal_outside, [
            f'the start lies closer to a temporary obstacle than its clearance, {path_length(out):.2f} m from it with '
            'the body out of the ones to pass', *rest.warnings])
    if turn_off:  # (by an edge: no room for its margins there)
        got = _off_start(start, drivable, obstacles, config, max_outside, bodies, margins, temporary, passing,
                         lambda at: _plan_transit(at, goal, drivable, obstacles, config, goal_straight, max_outside,
                                                  bodies, margins, temporary, blade), blade)
        if got is not None:
            return got
    raise first


def plan_transit(start: Sequence[float], goal: Sequence[float], drivable: Sequence[Sequence[Sequence[float]]],
                 obstacles: Sequence[Sequence[Sequence[float]]] = (), config: Optional[PlannerConfig] = None,
                 goal_straight: float = 0.0, max_outside: float = MAX_OUTSIDE, bodies=(),
                 margins: Sequence[Optional[float]] = (), temporary: Sequence[Sequence[Sequence[float]]] = (),
                 passing: Sequence[Sequence[Sequence[float]]] = (), turn_off: bool = False,
                 drive_on: Sequence[Sequence[float]] = (),
                 blade_off: Sequence[Sequence[Sequence[float]]] = ()) -> Transit:
    """_getting_off (see there), and where no way leaves the start (_NoWayOff), turned away there neither: driven on
    along drive_on first, the poses ((x, y, yaw)) the robot mows next (see _driven_on; only as far as it may: the
    planner knows of no bumper hit), the first error where that doesn't help. Where all of that gets nowhere and the
    start or the goal lies in the middle of a loop along an edge: eased off it or onto it (_eased; max_outside 0:
    not). blade_off (the blade on along the way, drivable the lawn it's for): areas the blade is kept off, navigation
    areas, as in a plan (blade_kept), turning on the spot too; no way without it over one: PlanningError."""
    on = checked_on(drive_on)
    passing_polygons(temporary, passing)  # (checked before anything takes them)
    if not blade_off:
        return _transit(start, goal, drivable, obstacles, config, goal_straight, max_outside, bodies, margins,
                        temporary, passing, turn_off, on, None)
    cfg = config or PlannerConfig()
    try:
        _asked(start, goal, drivable, obstacles, cfg, goal_straight, max_outside)
        for ring in blade_off:
            _check_coordinates('an area the blade keeps off', ring)
    except PlanningError as e:
        e.word = 'BAD_REQUEST'
        raise
    blade = blade_kept(blade_off, drivable, start, goal, cfg)
    try:
        got = _transit(start, goal, drivable, obstacles, config, goal_straight, max_outside, bodies, margins,
                       temporary, passing, turn_off, on, blade)
    except PlanningError as e:
        raise PlanningError(f'{e} (the blade on, kept off {len(blade_off)} areas)', word=e.word) from None
    # (whatever way it was found: never over one)
    out = None if blade is None else _blade_out(blade, start, got.poses)
    if out is not None:
        raise PlanningError(f'the blade reaches over an area it keeps off on the way at ({out.x:.2f}, {out.y:.2f})')
    return got


def _transit(start, goal, drivable, obstacles, config: Optional[PlannerConfig], goal_straight: float,
             max_outside: float, bodies, margins, temporary, passing, turn_off: bool, on: Sequence[Pose2D],
             blade: Optional[Blade]) -> Transit:
    """plan_transit with its drive_on checked (on) and the blade kept off blade's areas."""
    given = (drivable, obstacles, config, goal_straight, max_outside, bodies, margins, temporary)

    def way(at: Sequence[float], to: Sequence[float]) -> Transit:
        if at is not start:  # (eased off the start)
            return _plan_transit(at, to, *given, blade)
        try:
            return _getting_off(at, to, *given, passing, turn_off, blade)
        except _NoWayOff as e:
            if not on:
                raise
            first = e
        got = _driven_on(at, drivable, obstacles, config, max_outside, bodies, margins, temporary, on,
                         lambda a: _plan_transit(a, to, *given, blade), blade)
        if got is None:
            raise first
        return got
    if not max_outside > 0:  # (nowhere closer to an edge than the margins)
        return way(start, goal)
    return _eased(start, goal, drivable, obstacles, config, goal_straight, bodies, margins, temporary, way, blade)


def _eased(start: Sequence[float], goal: Sequence[float], drivable, obstacles, config: Optional[PlannerConfig],
           goal_straight: float, bodies, margins, temporary, way, blade: Optional[Blade] = None) -> Transit:
    """way(start, goal), and where there's none: eased onto the loop along an edge the goal is on, off the one the start
    is on (easing.eased), the body where it was while the edges were recorded as on the ways of leave_edge, from or to
    where it fits as ever, EASE_TRIES ways at most; said. The first error where that doesn't help either or the time for
    it is up (Stopped)."""
    try:
        return way(start, goal)
    except PlanningError as e:
        if e.word not in ('', 'NO_WAY', 'START_OUTSIDE', 'GOAL_OUTSIDE'):
            raise
        first = e
    cfg = _turning(config or PlannerConfig())
    space, fits, kept = _room(drivable, obstacles, cfg, bodies, margins, temporary, blade)
    if fits is None:
        raise first
    left = [EASE_TRIES]

    def ways(at: Sequence[float], onto: bool) -> List[List[Pose2D]]:
        p = Pose2D(float(at[0]), float(at[1]), normalize_angle(float(at[2])))
        room, edges, off, _ = _recorded_rooms(drivable, obstacles, cfg, bodies, temporary, kept)
        deep = _depth(edges, fits.body(p.x, p.y, p.yaw))
        if deep > START_DEPTH:
            return []
        loose, centre = Footprint(loose_room(edges, room, off, deep), fits.corners, blade=fits.blade), None
        out: List[Tuple[float, int, List[Pose2D]]] = []
        for poses in eased(p, onto, drivable, obstacles, cfg.waypoint_spacing,
                           cfg.blade_ahead if fits.blade is not None else 0.0):
            check()  # (a planning stopped from outside ends here, progress.stoppable)
            q = poses[0 if onto else -1]
            if not (space.covers(Point(q.x, q.y)) and fits.fits_pose(q.x, q.y, q.yaw) and loose.all_fit(poses)):
                continue
            centre = centre or off_drawn((p.x, p.y), _drawn(obstacles, bodies, cfg, kept))
            if all(centre((a.x, a.y), (b.x, b.y)) for a, b in zip(poses, poses[1:])):
                aside = abs((q.x - p.x) * math.sin(p.yaw) - (q.y - p.y) * math.cos(p.yaw))
                out.append((round(aside, 1), len(poses), poses))
        return [poses for _, _, poses in sorted(out, key=lambda o: (-o[0], o[1]))]

    def get(at: Sequence[float], to: Sequence[float], off: bool, onto: bool) -> Transit:
        try:
            if at is start and to is goal:
                raise first
            left[0] -= 1
            return way(at, to)
        except PlanningError as e:
            if e.word not in ('', 'NO_WAY', 'START_OUTSIDE', 'GOAL_OUTSIDE'):
                raise
            here, vain = isinstance(e, _NoWayOff) or e.word == 'START_OUTSIDE', []
            for poses in ways(at if here else to, not here) if (off if here else onto) else ():
                if left[0] <= 0:
                    break
                q = poses[-1 if here else 0]
                if any(math.hypot(q.x - v.x, q.y - v.y) < EASE_APART for v in vain):
                    continue
                try:
                    rest = get((q.x, q.y, q.yaw), to, False, onto) if here else get(at, (q.x, q.y, q.yaw), off, False)
                except PlanningError as err:
                    if err.word not in ('', 'NO_WAY', 'START_OUTSIDE', 'GOAL_OUTSIDE'):
                        raise
                    vain.append(q)
                    continue
                if (rest.start_outside if here else rest.goal_outside) > 0:
                    continue
                whole = (join(poses, rest.poses) if here else join(rest.poses, poses)) if rest.poses else poses
                spins = [i for i in range(1, len(whole)) if angle_diff(whole[i].yaw, whole[i - 1].yaw) > SPIN]
                if angle_diff(whole[0].yaw, float(at[2])) > SPIN:
                    spins.insert(0, 0)
                said = f'the {"start" if here else "goal"} lies on a loop along an edge, eased ' \
                    f'{"off" if here else "onto"} it over {path_length(poses):.2f} m'
                return dataclasses.replace(rest, poses=whole, length=path_length(whole), spins=spins,
                                           warnings=[said, *rest.warnings])
            raise
    try:
        return get(start, goal, True, len(goal) > 2 and goal[2] is not None and goal_straight <= 0)
    except (Stopped, PlanningError):
        raise first from None


def _plan_transit(start: Sequence[float], goal: Sequence[float], drivable: Sequence[Sequence[Sequence[float]]],
                  obstacles: Sequence[Sequence[Sequence[float]]] = (), config: Optional[PlannerConfig] = None,
                  goal_straight: float = 0.0, max_outside: float = MAX_OUTSIDE, bodies=(),
                  margins: Sequence[Optional[float]] = (),
                  temporary: Sequence[Sequence[Sequence[float]]] = (), blade: Optional[Blade] = None) -> Transit:
    """The drive from start (x, y, yaw) to goal ((x, y) or (x, y, yaw): arriving facing yaw) inside the drivable
    areas (mowing and navigation areas, [(x, y), ...] each) but the obstacles, all in one flat frame (map), the mower's
    centre (base_link). goal_straight: m straight on before the goal, facing its yaw (the dock). With the body set
    (robot_width, robot_front and robot_rear, or robot_outline) it keeps edge_margin off the areas' real edges,
    obstacle_margin off the obstacles and spin_margin more turning on the spot (see space._body_space), without it the
    centre keeps half the mower_width off the obstacles. Where the start or the goal lies outside (the centre, or the
    body sticking out), it drives straight from there to where it fits, max_outside m at most: straight ahead from the
    start (where that doesn't get there and the body fits turning at the start, towards the closest point of the
    areas), on the goal's heading to the goal (without one, from the closest point), not into a temporary obstacle
    (SEEN_GOAL into one at most to the goal, from the start no deeper than there). Where none of that fits and
    the body is closer to an edge than its margins (the mower right by a line it recorded), the way out of there
    (leave_edge; the goal's mirrored, with a heading and no goal_straight) keeps the body where it was while the edges
    were recorded, every pose checked. The same request gives the same poses, after the same number of ways tried
    (see search below: no time in it). An empty way where it's at the goal already (closer than waypoint_spacing,
    facing its way; with turn_on_spot whatever way it faces where the body turns into the goal's heading there, where
    it is and at the goal: else a way like any other, turning there up to whoever drives it). Raises
    PlanningError where there's no way (a goal by the edge no arc of turn_radius gets to facing its heading, where the
    body sticks out turning into it there too, says so), or the input is out of range; its word what ~/plan_transit's
    code says (CODES). bodies: the body a ring was recorded with where it's another, or drawn (space._body_space).
    margins: each obstacle's own (None: obstacle_margin). temporary: temporary obstacles (seen by the robot, not in the
    map): hard lines whatever edges says, no margin of their own (the robot's clearance in them), the body checked
    against them as against any edge; TEMPORARY_MAX at most (temporary_polygons). To the goal the body goes no deeper
    than SEEN_GOAL into an obstacle drawn either (_barred). blade: the blade on along the way, kept off its areas
    (blade_kept), checked with the body."""
    cfg = config or PlannerConfig()
    try:
        heading = _asked(start, goal, drivable, obstacles, cfg, goal_straight, max_outside)
        temporary_polygons(temporary)
    except PlanningError as e:
        e.word = 'BAD_REQUEST'
        raise
    cfg = _turning(cfg)  # (as in plan_coverage)
    step = cfg.waypoint_spacing
    space, footprint, planners = _room(drivable, obstacles, cfg, bodies, margins, temporary, blade)
    drawn = _drawn(obstacles, bodies, cfg, planners) if footprint is not None else (Polygon(), [], [])
    warnings: List[str] = [] if footprint is not None else [cfg.no_body or '']

    def planner(clearance: float, edge: float = 0.0, cost: float = 0.0, off_edge: float = 0.0) -> TransitPlanner:
        made = (clearance, edge, cost, off_edge)
        if made not in planners:
            planners[made] = TransitPlanner(space, clearance, edge_distance=edge, edge_cost=cost, off_edge=off_edge)
        return planners[made]

    transit = planner(cfg.transit_clearance, cfg.transit_edge_distance, cfg.transit_edge_cost)

    def clear(p: XY, yaw: float) -> bool:
        return transit.is_free([p]) and (footprint is None or footprint.fits_pose(p[0], p[1], yaw))

    seen = union(temporary_polygons(temporary)) if temporary and footprint is not None else None
    seen_why: List[str] = []

    def first_clear(p: XY, yaw: float, sign: float) -> Optional[float]:
        # m from p (sign 1: ahead, -1: back) to the first place, waypoint_spacing apart, where the centre is in and the
        # body fits facing yaw, None if there's none within max_outside; nor where the centre before it gets deeper into
        # an obstacle drawn than at p, nor where the body before it reaches deeper
        # into a temporary obstacle than at p from the start, SEEN_GOAL to the goal (seen_why says so)
        ux, uy = sign * math.cos(yaw), sign * math.sin(yaw)
        most, centre = None, off_drawn(p, drawn)
        for k in range(int(max_outside / step + 1e-9) + 1):
            check()  # (a planning stopped from outside ends here, progress.stoppable)
            q = (p[0] + k * step * ux, p[1] + k * step * uy)
            if not centre(p, q):
                return None
            if clear(q, yaw):
                return k * step
            if blade is not None and transit.is_free([q]) and footprint is not None and \
                    footprint.plain.fits_pose(q[0], q[1], yaw):
                return None  # (only the blade not off its areas: no stretch with the body unchecked for that)
            if sign < 0 and footprint is not None:
                deep = _barred_depth(_barred(obstacles, cfg, bodies, planners),
                                     footprint.body(q[0], q[1], yaw))
                if deep > SEEN_GOAL + 1e-3:
                    seen_why.append(f'the body reaches {deep:.2f} m into an obstacle drawn '
                                    f'{"there" if k == 0 else f"{k * step:.2f} m before it"}, unchecked otherwise')
                    return None
            if seen is not None:
                deep = _seen_depth(seen, footprint.body(q[0], q[1], yaw))
                most = (deep if sign > 0 else SEEN_GOAL) if most is None else most
                if deep > most + 1e-3:
                    seen_why.append(f'the body reaches {deep:.2f} m into a temporary obstacle '
                                    f'{"there" if k == 0 else f"{k * step:.2f} m before it"}, unchecked otherwise')
                    return None
        return None

    def closest(p: XY) -> Tuple[float, float]:
        q = nearest_points(space, Point(p))[0]
        return math.hypot(q.x - p[0], q.y - p[1]), math.atan2(q.y - p[1], q.x - p[0])

    def recorded() -> Tuple[Any, Any, Any, Any]:
        return _recorded_rooms(drivable, obstacles, cfg, bodies, temporary, planners)

    def by_the_edge(at: Pose2D, goal: bool) -> Tuple[Optional[List[Pose2D]], str]:
        # where the body doesn't fit at a start or goal (at), the way out of there (leave_edge; to the goal mirrored: at
        # turned round, the body too, the way back the other way round), or None and why not (as before where the
        # centre lies further out than max_outside)
        far, _ = closest((at.x, at.y))
        if footprint is None or far > max_outside:
            what = 'on its heading before it' if goal else 'straight ahead'
            return None, (f'lies {far:.2f} m outside the drivable areas' if far > 0 else
                          f'lies where the body sticks out of the drivable areas, {what} too') + \
                f' (max_outside {max_outside} m)'
        room, edges, off, inside = recorded()
        fits = footprint if not goal else \
            Footprint(footprint.space, tuple((-x, -y) for x, y in footprint.corners), footprint.spin_margin,
                      blade=blade and Blade(blade.away, blade.half, -blade.ahead, -blade.left))
        if goal:
            at = Pose2D(at.x, at.y, normalize_angle(at.yaw + math.pi))

        def test(p: XY, yaw: float) -> bool:
            return transit.is_free([p]) and fits.fits_pose(p[0], p[1], yaw)
        rings = [[(float(p[0]), float(p[1])) for p in r] for r in list(drivable) + list(obstacles) + list(temporary)]
        got, why = leave_edge(at, room, fits, test, rings, max_outside, step, edges, off, None if goal else inside,
                              off_drawn((at.x, at.y), drawn))
        if got is None:
            if why.startswith('the body is'):
                return None, f'{why}, no way out is planned from there'
            return None, f'the body is closer to an obstacle or an edge than its margin and {why} ' \
                f'(max_outside {max_outside} m)'
        if goal:
            got = _backwards(got, normalize_angle(at.yaw + math.pi))
        return got, ''

    # the start: where the body fits, straight ahead or towards the closest point (turning there, the body checked)
    s, s_yaw = (float(start[0]), float(start[1])), normalize_angle(float(start[2]))
    # (the body further in an obstacle than where it was while recording it: no stretch unchecked, by_the_edge)
    stuck = footprint is not None and bool(obstacles) and not footprint.fits_pose(s[0], s[1], s_yaw) and \
        footprint.body(s[0], s[1], s_yaw).intersection(recorded()[3]).difference(recorded()[0]).area > STUCK
    way_in, in_yaw = (None if stuck else first_clear(s, s_yaw, 1.0)), s_yaw
    if way_in is None and not stuck:
        far, yaw = closest(s)
        if far > 0 and (footprint is None or footprint.fits_pose(s[0], s[1], s_yaw) and footprint.fits_turn(
                s[0], s[1], s_yaw, yaw)):
            way_in, in_yaw = first_clear(s, yaw, 1.0), yaw
    head_out: List[Pose2D] = []
    if way_in is None:
        head_out, why = by_the_edge(Pose2D(s[0], s[1], s_yaw), False)
        if head_out is None:
            raise (_NoWayOff if NO_WAY_OUT in why else PlanningError)(
                f'the start ({s[0]:.2f}, {s[1]:.2f}){_said(why)}', word='START_OUTSIDE')
        way_in, in_yaw = 0.0, head_out[-1].yaw
    entry = (s[0] + way_in * math.cos(in_yaw), s[1] + way_in * math.sin(in_yaw)) if not head_out else \
        (head_out[-1].x, head_out[-1].y)

    # the goal: arriving straight on its heading (from the closest point without one), goal_straight at least
    g = (float(goal[0]), float(goal[1]))
    g_yaw = None if heading is None else normalize_angle(float(heading))
    way_out, out_yaw = 0.0, g_yaw
    if g_yaw is not None:
        way_out = first_clear(g, g_yaw, -1.0)
    elif not transit.is_free([g]):
        far, yaw = closest(g)
        out_yaw = normalize_angle(yaw + math.pi)
        way_out = first_clear(g, out_yaw, -1.0)
    tail_in: List[Pose2D] = []
    if way_out is None and seen_why:
        raise PlanningError(f'the goal ({g[0]:.2f}, {g[1]:.2f}): {seen_why[-1]} (max_outside {max_outside} m)',
                            word='GOAL_OUTSIDE')
    if way_out is None:
        if g_yaw is None or goal_straight > 0:
            far, _ = closest(g)
            where = f'{far:.2f} m outside the drivable areas' if far > 0 else \
                'where the body sticks out of the drivable areas, on its heading before it too'
            raise PlanningError(f'the goal ({g[0]:.2f}, {g[1]:.2f}) lies {where} (max_outside {max_outside} m)',
                                word='GOAL_OUTSIDE')
        tail_in, why = by_the_edge(Pose2D(g[0], g[1], g_yaw), True)
        if tail_in is None:
            raise PlanningError(f'the goal ({g[0]:.2f}, {g[1]:.2f}){_said(why)}', word='GOAL_OUTSIDE')
        way_out, out_yaw = 0.0, tail_in[0].yaw
    exit_ = (g[0] - way_out * math.cos(out_yaw), g[1] - way_out * math.sin(out_yaw)) if way_out > 0 else \
        (tail_in[0].x, tail_in[0].y) if tail_in else g
    straight = max(goal_straight, way_out)
    before = (g[0] - straight * math.cos(out_yaw), g[1] - straight * math.sin(out_yaw)) if straight > 0 else exit_

    if math.hypot(g[0] - s[0], g[1] - s[1]) < step:
        off = 0.0 if g_yaw is None else angle_diff(g_yaw, s_yaw)
        if off <= SPIN:
            return Transit([], 0.0, [], 0.0, 0.0, warnings + ['at the goal already'])
        # (turning there with the body in, where it is and at the goal; else a way like any other, none: refused)
        if cfg.turn_on_spot and (footprint is None or all(
                footprint.fits_turn(x, y, s_yaw, g_yaw) for x, y in (s, g))):
            return Transit([], 0.0, [], 0.0, 0.0, warnings + [
                f'at the goal already, {math.degrees(off):.0f} deg off its heading: turning on the spot there is '
                'checked, up to whoever drives it'])

    head = sample_straight(s[0], s[1], entry[0], entry[1], in_yaw, step)[:-1] if way_in > 0 else head_out[:-1]
    tail = sample_straight(exit_[0], exit_[1], g[0], g[1], out_yaw, step)[1:] if way_out > 0 else tail_in[1:]
    approach = sample_straight(before[0], before[1], exit_[0], exit_[1], out_yaw, step) \
        if straight > way_out else []
    if approach and not (transit.is_free([before, exit_]) and (footprint is None or footprint.all_fit(approach))):
        raise PlanningError(f'no room for {straight:.2f} m straight before the goal ({g[0]:.2f}, {g[1]:.2f})')
    before_first = head[-1] if head else Pose2D(s[0], s[1], s_yaw)

    def turns_in(poses: List[Pose2D], first: float, arrive: Optional[float]) -> int:  # (into arrive at the end too)
        yaws = [first] + [p.yaw for p in poses] + ([arrive] if arrive is not None else [])
        return sum(angle_diff(a, b) > SPIN for a, b in zip(yaws, yaws[1:]))

    def drive(tp: TransitPlanner, c: PlannerConfig, arrive: Optional[float], lead: Optional[Bend] = None,
              leave: Optional[Bend] = None, into: Optional[float] = None, away: Optional[float] = None,
              via: Sequence[Via] = ()) -> Optional[Tuple[List[Pose2D], list]]:
        # the way from entry to before through tp's space, arriving facing arrive, and the poses of it where the body
        # sticks out (from the pose before: turning on the spot at the first, from the start's heading or the way
        # in's). lead (m, arcs): arriving that much further back, straight on from there, before that on the arcs
        # ((radius, turn), ... in the order it drives them); leave (m, arcs): leaving straight ahead that far, then on
        # the arcs; into: arriving facing that way, turning on the spot there into arrive; away: turning on the spot at
        # entry first, leaving facing that way; via: by way of these places, facing their way there. None where
        # there's no way
        to, to_yaw, on = before, arrive if into is None else into, approach
        if lead is not None:
            back = straight + lead[0]
            to = (g[0] - back * math.cos(arrive), g[1] - back * math.sin(arrive))
            on = sample_straight(to[0], to[1], exit_[0], exit_[1], arrive, step)
            for radius, turn in reversed(lead[1]):
                # (each arc driven backwards from where the next one starts, facing the other way on it)
                arc = sample_arc(on[0].x, on[0].y, on[0].yaw + math.pi, radius, -turn, step)
                on = join([Pose2D(p.x, p.y, normalize_angle(p.yaw + math.pi)) for p in reversed(arc)], on)
            to, to_yaw = (on[0].x, on[0].y), on[0].yaw
            if not tp.is_free([(p.x, p.y) for p in on] if lead[1] else [to, exit_]) or \
                    footprint is not None and not footprint.all_fit(on):
                return None
        frm, frm_yaw, out = entry, in_yaw if away is None else away, []
        if leave is not None:
            ahead = (entry[0] + leave[0] * math.cos(in_yaw), entry[1] + leave[0] * math.sin(in_yaw))
            out = sample_straight(entry[0], entry[1], ahead[0], ahead[1], in_yaw, step)
            for radius, turn in leave[1]:
                out = join(out, sample_arc(out[-1].x, out[-1].y, out[-1].yaw, radius, turn, step))
            if not tp.is_free([(p.x, p.y) for p in out]) or footprint is not None and not footprint.all_fit(out):
                return None
            frm, frm_yaw = (out[-1].x, out[-1].y), out[-1].yaw
        way: Optional[List[Pose2D]] = []
        stops = [(frm, frm_yaw), *via, (to, to_yaw)]
        for (a, a_yaw), (b, b_yaw) in zip(stops, stops[1:]):
            far = math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-6
            leg = Drive(tp, footprint, c).way(a, a_yaw, b, b_yaw) if far else []
            if leg is None:
                way = None
                break
            way = join(way, leg)
        if not via and not c.turn_on_spot and to_yaw is not None and c.turn_radius > 1e-3 and \
                (way is None or turns_in(way, frm_yaw, to_yaw)):
            # turning on the spot where Dubins' way straight there (the shortest first) fits: that one (a short way,
            # round once where it ends up next to where it started)
            for m in dubins(Pose2D(frm[0], frm[1], frm_yaw), Pose2D(to[0], to[1], to_yaw), c.turn_radius, step):
                dub = join(*[piece.poses for piece in m.pieces])
                if tp.is_free([(p.x, p.y) for p in dub]) and (footprint is None or footprint.poses_fit(dub)):
                    way = dub
                    break
        if way is None:
            return None
        way = join(out, way, on)
        if not way:  # (from where the body fits straight on to the goal)
            way = [Pose2D(entry[0], entry[1], in_yaw)]
        last = way[-1]
        if arrive is not None and angle_diff(last.yaw, arrive) > 1e-9:
            # (arriving another way, on the spot: turning there into the goal's heading)
            way[-1] = Pose2D(last.x, last.y, arrive)
        bad = [] if footprint is None else [way[i - 1] for i in footprint.bad_poses([before_first] + way) if i > 0]
        return way, bad

    # every way tried, and its poses where the body sticks out
    tried: List[Tuple[List[Pose2D], List[Pose2D]]] = []
    r = cfg.turn_radius

    def outside(tp: TransitPlanner, c: PlannerConfig, arrive: Optional[float],
                **more: Any) -> Optional[List[Pose2D]]:
        # the poses of that way where the body sticks out (none: it fits), None where there's no way
        got = drive(tp, c, arrive, **more)
        if got is not None:
            tried.append(got)
        return None if got is None else got[1]

    def legs(tp: TransitPlanner, via: Sequence[Via]) -> List[List[XY]]:
        # tp's ways from entry to before by way of via, a stretch each (none where two of them are the same place)
        stops = [entry, *(p for p, _ in via), before]
        return [tp.careful_path(a, b) or [] if not same_position(a, b) else [] for a, b in zip(stops, stops[1:])]

    def held(bad: List[Pose2D]) -> Optional[Pose2D]:
        # the first of bad nothing at the way's ends changes: further from both than the ways tried there reach (the
        # longest S of MERGES, 5 turn_radius round where it starts)
        reach = max(off / math.tan(0.5 * a) for off, a in MERGES) + 5.0 * r
        return next((q for q in bad if min(math.hypot(q.x - entry[0], q.y - entry[1]),
                                           math.hypot(q.x - before[0], q.y - before[1])) > reach), None)

    def lined_up(tp: TransitPlanner, via: Sequence[Via], q: Pose2D) -> Optional[List[Via]]:
        # via and a place more for the bend of tp's way the body sticks out at (q, within its reach and turn_radius
        # of it): on the line of the stretch after the bend, the body's front and turn_radius before it (the front
        # alone where that's not free), facing along it: lined up with that stretch before the nose gets to the bend
        # (it swings out over the far side turning there). None where there's no such place, or it's one of via
        ways = legs(tp, via)
        j = min(range(len(ways)), key=lambda i: closest_on_polyline(ways[i], (q.x, q.y))[2] if len(ways[i]) > 1
                else math.inf)
        pts = ways[j]
        if len(pts) < 3:
            return None
        k = min(range(1, len(pts) - 1), key=lambda i: math.hypot(pts[i][0] - q.x, pts[i][1] - q.y))
        if math.hypot(pts[k][0] - q.x, pts[k][1] - q.y) > footprint.reach + r:
            return None
        while k < len(pts) - 2 and math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1]) < 2.0 * step:
            k += 1  # (a bend of a few corners: the stretch after the last)
        yaw = math.atan2(pts[k + 1][1] - pts[k][1], pts[k + 1][0] - pts[k][0])
        for back in (footprint.front + r, footprint.front):
            p = (pts[k][0] - back * math.cos(yaw), pts[k][1] - back * math.sin(yaw))
            if any(same_position(p, o) for o, _ in via):
                return None
            if transit.is_free([p, pts[k]]) and footprint.all_fit(sample_straight(p[0], p[1], *pts[k], yaw, step)):
                return [*via[:j], (p, yaw), *via[j:]]
        return None

    def turned(p: XY, yaw: float, into: bool) -> List[float]:
        # headings 22.5 deg apart the body fits turning on the spot at p from into yaw (into) or from yaw into,
        # SPIN_TRIES of them at most: those with the most room straight before p (into) or after it first (up to 2
        # turn_radius, the centre in, the body fitting), then the closest to yaw
        def room(h: float) -> float:
            sign = -1.0 if into else 1.0
            for k in range(1, int(2.0 * r / step + 1e-9) + 1):
                q = (p[0] + sign * k * step * math.cos(h), p[1] + sign * k * step * math.sin(h))
                if not (transit.is_free([p, q]) and footprint.fits_pose(q[0], q[1], h)):
                    return (k - 1) * step
            return 2.0 * r

        yaws = [normalize_angle(yaw + i * math.pi / 8) for i in range(1, 16)]
        yaws = [h for h in yaws if footprint.fits_turn(p[0], p[1], *((h, yaw) if into else (yaw, h)))]
        return sorted(yaws, key=lambda h: (-room(h), angle_diff(h, yaw)))[:SPIN_TRIES]

    def ends() -> List[Tuple[Optional[float], Dict[str, Any]]]:
        # the ways tried at the ends (the heading it arrives with, what of drive's): arriving straight on, 2
        # turn_radius (alongside the edge where the goal lies by one), to a goal without a heading facing a way the
        # body fits there (the closest to the way it arrived first)
        if out_yaw is not None:
            yaws = [out_yaw]
        else:
            came = tried[0][0][-1].yaw
            yaws = sorted((normalize_angle(came + i * math.pi / 8) for i in range(16)),
                          key=lambda h: angle_diff(h, came))
            yaws = [h for h in yaws if footprint.fits_pose(g[0], g[1], h)][:3]
        lead: Bend = (2.0 * r, ())
        more: List[Tuple[Optional[float], Dict[str, Any]]] = [
            (h, {'lead': m}) for h in yaws for m in ((lead,) if out_yaw is not None else (None, lead))]
        if r > 1e-3:
            # then arriving on an arc of turn_radius, straight on before the goal for a shorter way or none, and
            # leaving straight on or on such an arc; then onto the line through the goal (off it) from beside it
            # (alongside an edge, a gentle S, where an arc of turn_radius would swing the nose out over it); then
            # arriving another way and turning on the spot at the goal into its heading, turning on the spot at
            # the start and leaving another way (where that fits there, see turned): as a plan arrives at and
            # leaves its poses
            bends = [(m, ((r, side * a),)) for a in (0.25 * math.pi, 0.5 * math.pi) for side in (1.0, -1.0)
                     for m in (0.0, r)]
            merges = [(0.0, ((radius, side * a), (radius, -side * a))) for off, a in MERGES
                      for radius in (0.5 * off / (1.0 - math.cos(a)),) if radius >= r for side in (1.0, -1.0)]
            more += [(h, {'lead': m}) for h in yaws for m in [(r, ()), (0.5 * r, ())] + bends]
            more += [(out_yaw, {'leave': m}) for m in [(r, ()), (2.0 * r, ())] + bends]
            more += [(h, {'lead': m}) for h in yaws for m in merges]
            more += [(out_yaw, {'leave': m}) for m in merges]
            if out_yaw is not None:
                more += [(out_yaw, {'into': h}) for h in turned(before, out_yaw, True)]
            more += [(out_yaw, {'away': h}) for h in turned(entry, in_yaw, False)]
        return more

    def led(tp: TransitPlanner, c: PlannerConfig, via: List[Via], bad: List[Pose2D],
            anywhere: bool) -> Tuple[List[Via], List[Pose2D]]:
        # tp's way by way of via, the body sticking out on it at bad: lined up before the bends it does at (lined_up;
        # those nothing at the ends changes, anywhere: all of them), a place more as long as it then does at fewer
        # poses. The places and where it still sticks out
        while bad and len(via) < VIAS:
            longer = next((v for v in (lined_up(tp, via, q) for q in (bad if anywhere else [held(bad)])
                                       if q is not None) if v is not None), None)
            fewer = outside(tp, c, out_yaw, via=longer) if longer is not None else None
            if fewer is None or len(fewer) >= len(bad):
                break
            via, bad = longer, fewer
        return via, bad

    def search() -> bool:
        # whether a way fits (the last one tried). The way through: keeping transit_clearance or NARROW_CLEARANCE off
        # the edge as a plan's drives do, and off the edges where it can (room to turn the nose round on the spot
        # there, see TransitPlanner.careful_path), with turn_on_spot on arcs too; never along the very edge (TIGHT).
        # Where the body sticks out at a bend nothing at the ends changes (held), lined up before it (led). Then with
        # those where it sticks out by the ends alone, the ends' ways (ends). Where none of them fits, lined up before
        # the bends by the ends too
        if footprint is None:  # (nothing to stick out: the shortest way)
            return outside(transit, cfg, out_yaw) is not None
        edge, cost = cfg.transit_edge_distance, cfg.transit_edge_cost
        ways = [planner(cfg.transit_clearance, edge, cost, TIGHT),
                planner(cfg.transit_clearance, max(edge, footprint.reach - footprint.half), max(cost, 2.0), TIGHT)]
        configs = [cfg] + ([dataclasses.replace(cfg, turn_on_spot=False)] if cfg.turn_on_spot else [])
        got: Dict[Tuple[int, int], Tuple[List[Via], List[Pose2D]]] = {}
        by: List[Optional[List[Via]]] = [None] * len(ways)
        for n, c in enumerate(configs):
            for i, tp in enumerate(ways):
                bad = outside(tp, c, out_yaw)
                if bad is None:
                    if not tried:  # (no way at all)
                        return False
                    continue
                got[n, i] = via, bad = led(tp, c, [], bad, False)
                if not bad:
                    return True
                plain.append(bad)
                if by[i] is None and held(bad) is None:
                    by[i] = via
        if any(via is not None for via in by) and any(
                outside(tp, cfg, arrive, via=via, **end) == [] for arrive, end in ends()
                for tp, via in zip(ways, by) if via is not None):
            return True
        return any(not led(ways[i], configs[n], via, bad, True)[1] for (n, i), (via, bad) in got.items())

    plain: List[List[Pose2D]] = []  # (where the body sticks out on each way tried before the ends')
    if not search():
        if not tried:
            raise PlanningError(f'no way from ({s[0]:.2f}, {s[1]:.2f}) to ({g[0]:.2f}, {g[1]:.2f}) through the '
                                'drivable areas')
        # (told of the way through that got the furthest: where the body sticks out the least often)
        first_bad = min(plain, key=len)
        if all(same_position((p.x, p.y), exit_) for p in first_bad):
            raise PlanningError(f'no way arrives at the goal ({g[0]:.2f}, {g[1]:.2f})' +
                                (' facing its heading' if heading is not None else '') +
                                ' with the body in: no arc of turn_radius gets there, turning on the spot there '
                                'sticks out')
        if all(same_position((p.x, p.y), entry) for p in first_bad):
            raise _NoWayOff(f'no way leaves the start ({s[0]:.2f}, {s[1]:.2f}) with the body in: no arc of '
                            'turn_radius gets away, turning on the spot there sticks out')
        where = ', '.join(f'({p.x:.2f}, {p.y:.2f})' for p in first_bad[:3])
        raise PlanningError(f'the body sticks out on the way at {len(first_bad)} poses: {where}')
    checked = tried[-1][0]
    poses = join(head, checked, tail)
    if len(poses) < 2:  # (there, facing another way, with no room to go round)
        raise PlanningError(f'at the goal already, {math.degrees(angle_diff(out_yaw, s_yaw)):.0f} deg off its heading, '
                            'no arc of turn_radius turns it round there')
    if len(poses) < 3:  # (at least 3, as a plan's)
        a, b = poses[0], poses[-1]
        poses = [a, Pose2D(0.5 * (a.x + b.x), 0.5 * (a.y + b.y), a.yaw), b]
    spins = [i for i in range(1, len(poses)) if angle_diff(poses[i].yaw, poses[i - 1].yaw) > SPIN]
    if angle_diff(poses[0].yaw, s_yaw) > SPIN:
        spins.insert(0, 0)
    if spins and not cfg.turn_on_spot:
        warnings.append(f'turns on the spot at {len(spins)} places, no arc of turn_radius {cfg.turn_radius} m fits '
                        'there')
    start_out = 0.0 if head_out else math.hypot(entry[0] - s[0], entry[1] - s[1])
    goal_out = 0.0 if tail_in else math.hypot(g[0] - exit_[0], g[1] - exit_[1])
    for what, out in (('start', start_out), ('goal', goal_out)):
        if out > 0:
            warnings.append(f'the {what} lies outside of where the body fits, {out:.2f} m straight to it unchecked')
    for what, way in (('start', head_out), ('goal', tail_in)):
        if way:
            where = 'lies with the body in an obstacle' if what == 'start' and stuck else \
                'lies closer to an edge than its margin'
            warnings.append(f'the {what} {where}, {path_length(way):.2f} m '
                            f'{"from" if what == "start" else "to"} it where the body was while recording the edges')
    return Transit(poses, path_length(poses), spins, start_out, goal_out, warnings)


@dataclasses.dataclass
class Cut:
    pieces: List[Tuple[int, int]]  # (first, last) of the plan's poses, each driven as it is, at least 3 poses
    left_out_from: int  # the first pose of the rest no way gets to (len(poses): none)
    warnings: List[str]


def _entries(poses: Sequence[Pose2D], first: int, last: int, back: bool = False) -> List[int]:
    """The poses of a piece (first to last) cut_plan tries to get to: CUT_ENTRIES m along it, 3 poses left at least
    (back: to leave from, as far back from its last)."""
    out, along, k = [], 0.0, 0
    for i in (range(last, first + 1, -1) if back else range(first, last - 1)):
        if i != (last if back else first):
            j = i + 1 if back else i - 1
            along += math.hypot(poses[i].x - poses[j].x, poses[i].y - poses[j].y)
        if k < len(CUT_ENTRIES) and along >= CUT_ENTRIES[k] - 1e-9:
            out.append(i)
            while k < len(CUT_ENTRIES) and along >= CUT_ENTRIES[k] - 1e-9:
                k += 1
    return out


def cut_plan(start: Sequence[float], poses: Sequence[Pose2D], section_start: Sequence[int], from_pose: int,
             temporary: Sequence[Sequence[Sequence[float]]], cfg: PlannerConfig, way,
             passing: Sequence[Sequence[Sequence[float]]] = ()) -> Cut:
    """A plan (poses, its sections starting at section_start) from from_pose on, the robot at start (x, y, yaw), cut
    by temporary obstacles (temporary_polygons: hard lines, no margin): the pieces of it where the body (and turning on
    the spot where the heading jumps) stays out of them, at least 3 poses each, none across the start of a section
    (the plan's body was checked against the map before). Where a piece comes after poses left out (and the first
    one, from start), way(from (x, y, yaw), to (x, y, yaw)) must get there (plan_transit with the temporary obstacles;
    from start with passing as a third: plan_transit's passing,
    arriving facing the pose's way; PlanningError: none), from the last pose of the piece before to the first of it,
    where none does from and to CUT_ENTRIES m further back and on (CUT_PAIRS of them, the closest first), then from
    and to where the body turns round on the spot clear of them (the pieces end and start where the way does);
    none: the next piece (CUT_TRIES at most), none: the rest left out from the first piece no way gets to. Stopped
    and other errors of way go through. passing: one for each of temporary (none: they themselves), smaller: the
    poses kept are the ones where the body stays out of these (driven on past the temporary obstacles), a piece
    ends and starts where it's out of the temporary obstacles (from and to which the ways go; none of it is: not
    driven). Where no way goes on from the first piece, from start (that piece not driven)."""
    n = len(poses)
    if not 0 <= from_pose <= n:
        raise PlanningError(f'from_pose {from_pose} is not a pose of the plan ({n})', word='BAD_REQUEST')
    starts = sorted({int(i) for i in section_start if 0 <= int(i) < n} | {0})
    polys, inner = passing_polygons(temporary, passing)
    if polys:
        blocked = union(polys + inner)
        reach = 1.0 + max(math.hypot(x, y) for x, y in cfg.body_outline)  # (round every pose: only blocked is out)
        xs, ys = [p.x for p in poses] + [blocked.bounds[0], blocked.bounds[2]], \
            [p.y for p in poses] + [blocked.bounds[1], blocked.bounds[3]]
        box = Polygon([(min(xs) - reach, min(ys) - reach), (max(xs) + reach, min(ys) - reach),
                       (max(xs) + reach, max(ys) + reach), (min(xs) - reach, max(ys) + reach)])
        fp = Footprint(polygonal(box.difference(union(polys))), cfg.body_outline, cfg.spin_margin)
        # (the poses kept go by the ones to pass where there are: the body outside them is driven on past)
        fp_in = Footprint(polygonal(box.difference(union(inner))), cfg.body_outline, cfg.spin_margin) if inner else fp
    section = [0] * n
    for k, s in enumerate(starts):
        for i in range(s, starts[k + 1] if k + 1 < len(starts) else n):
            section[i] = k
    free = [True] * n
    if polys:
        for k, s in enumerate(starts):
            e = starts[k + 1] if k + 1 < len(starts) else n
            lo = max(s, from_pose)
            if lo < e:
                for i in fp_in.bad_poses(poses[lo:e]):
                    free[lo + i] = False
    runs: List[Tuple[int, int]] = []
    i = from_pose
    while i < n:
        if not free[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and free[j + 1] and section[j + 1] == section[i]:
            j += 1
        if j - i + 1 >= 3:
            runs.append((i, j))
        i = j + 1
    def clear(p: Pose2D) -> bool:  # (the body clear of the temporary obstacles, not only of the ones to pass)
        return not inner or fp.fits_pose(p.x, p.y, p.yaw)

    def turns(p: Pose2D) -> bool:  # (round on the spot either way there, clear of them)
        return not polys or fp.fits_turn(p.x, p.y, p.yaw, p.yaw + 0.99 * math.pi) and \
            fp.fits_turn(p.x, p.y, p.yaw, p.yaw - 0.99 * math.pi)

    pieces: List[Tuple[int, int]] = []
    warnings: List[str] = []
    begin = (float(start[0]), float(start[1]), float(start[2]))
    at = begin

    def clear_end() -> Optional[int]:
        """The last pose of the piece before the body is clear of the temporary obstacles at, 3 poses left at least;
        none: that piece dropped (not driven deeper into them), the one before it (or the start) left from."""
        nonlocal at
        while pieces:
            f, t = pieces[-1]
            t = next((i for i in range(t, f + 1, -1) if clear(poses[i])), None)
            if t is not None:
                return t
            pieces.pop()
            q = poses[pieces[-1][1]] if pieces else None
            at = (q.x, q.y, q.yaw) if q is not None else begin
        return None

    gap, tried, left_out = True, 0, n  # (gap: a way to be checked to the next piece; tried: ways none got to since)
    for first, last in runs:
        if pieces and not gap:
            gap = any(not free[i] for i in range(pieces[-1][1] + 1, first))
        if gap:
            # (from the last pose of the piece before, to the first of this one; where no way does, from and to
            # CUT_ENTRIES m further back and on, the closest first, CUT_PAIRS at most)
            # (where a way is to leave or arrive, the body clear of the temporary obstacles themselves)
            t = clear_end()
            ons_from = next((i for i in range(first, last - 1) if clear(poses[i])), first)
            ends = _entries(poses, pieces[-1][0], t, back=True) if pieces else [-1]
            ons = _entries(poses, ons_from, last)
            got, why = None, ''
            pairs = sorted(((i, j) for i in range(len(ends)) for j in range(len(ons))), key=lambda q: (sum(q), q[1]))
            tries = [(ends[i], ons[j]) for i, j in pairs[:CUT_PAIRS]]
            # (then as far back and on as the body turns round on the spot clear of them, from there on as before)
            end = next((i for i in range(ends[0], pieces[-1][0] + 1, -1) if turns(poses[i])), ends[0]) \
                if pieces else -1
            on = next((i for i in range(first, last - 1) if turns(poses[i])), first)
            tries += [(end, c) for c in _entries(poses, on, last) if (end, c) not in tries]
            # (none from the first piece: from the start, that piece not driven; a short one may end where no way
            # leaves without backing up, as by an obstacle seen ahead)
            if len(pieces) == 1:
                tries += [(-2, c) for c in dict.fromkeys(ons[:CUT_PAIRS // 2] + _entries(poses, on, last))]
            for e, c in tries:
                a = at if e == -1 else begin if e == -2 else (poses[e].x, poses[e].y, poses[e].yaw)
                p = poses[c]
                try:
                    if inner and a is begin:  # (from where the robot stands: turned away with the ones to pass)
                        way(a, (p.x, p.y, p.yaw), passing)
                    else:
                        way(a, (p.x, p.y, p.yaw))
                    got = e, c
                    break
                except PlanningError as err:
                    why = why or str(err)
            if got is not None and got[0] == -2:
                pieces.pop()
            elif got is not None and got[0] >= 0:
                pieces[-1] = (pieces[-1][0], got[0])
            if got is None:
                if not tried:
                    left_out = first
                tried += 1
                warnings.append(f'no way to poses {first} to {last}: {why}')
                if tried >= CUT_TRIES:
                    break
                continue
            first = got[1]
        pieces.append((first, last))
        q = poses[last]
        at, gap, tried, left_out = (q.x, q.y, q.yaw), False, 0, n
    t = clear_end()  # (the last piece too: where nothing after it is got to, it ends clear of them)
    if t is not None:
        pieces[-1] = (pieces[-1][0], t)
    if left_out < n:
        warnings.append(f'from pose {left_out} on no way gets to the plan' +
                        (f' ({CUT_TRIES} places of it tried)' if tried >= CUT_TRIES else ''))
    return Cut(pieces, left_out, warnings)
