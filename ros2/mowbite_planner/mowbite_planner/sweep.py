"""Where the blade mows along poses, and where a plan's body sticks out."""

import functools
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy
from shapely.geometry import LineString, MultiLineString, Polygon

from .config import PERIMETER, SWEPT_PIECE, SWEPT_SLACK, TRANSIT, TURN, XY, CoveragePlan, PlannerConfig, SegmentInfo
from .footprint import BLADE_SLACK, SPIN, SPIN_BACK, Blade, Footprint
from .geometry import polygons, union
from .mathutil import Pose2D, angle_diff, normalize_angle
from .pool import beside
from .progress import check
from .space import loop_footprint


# blade's answers kept (the same poses again, to the bit: the same geometry; the safety net and the completion stage
# ask about the same stretches again and again), cleared at this many
BLADES_KEPT = 1024
_blades: Dict[tuple, Any] = {}
# m: where a section starts closer than SECTION_NEAR to where the one before ends, body_out checks the way over as
# mower_logic drives it (turning on the spot to face the start, straight there, poses SECTION_STEP apart, turning to the
# start's heading); further apart the parts have no way between them anyway (MowBite OS plans its own, starts.py)
SECTION_NEAR = 1.0
SECTION_STEP = 0.05


def blade(cfg: PlannerConfig, *runs: Sequence[Pose2D], whole: bool = False):
    """Where the blade mows driving poses (each run of them). whole: the whole path (quicker in pieces, see
    swept_area)."""
    check()  # (a planning stopped from outside ends here, progress.stoppable)
    half, ahead, off = 0.5 * cfg.mower_width, cfg.blade_ahead, cfg.blade_offset
    key = (half, ahead, off, whole, tuple(tuple(poses) for poses in runs))
    got = _blades.get(key)
    if got is not None:
        return got
    lines = [[(p.x + ahead * math.cos(p.yaw) - off * math.sin(p.yaw),
               p.y + ahead * math.sin(p.yaw) + off * math.cos(p.yaw)) for p in poses] for poses in runs]
    if whole:
        # (straight runs of poses one straight line each first, where the pieces are cut)
        got = union(beside(functools.partial(_swept, half), [
            tuple(piece) for line in lines
            for piece in _pieces(list(LineString(line).simplify(0.0).coords), SWEPT_PIECE, 2.0 * half)]))
    else:
        got = (LineString(lines[0]) if len(lines) == 1 else MultiLineString(lines)).buffer(half, 4) if lines else \
            Polygon()
    if len(_blades) >= BLADES_KEPT:
        _blades.clear()
    _blades[key] = got
    return got


@functools.lru_cache(maxsize=BLADES_KEPT)
def _swept(half: float, piece: Tuple[XY, ...]):
    """half round a line (kept: most of a path's pieces come again and again as it's completed)."""
    return LineString(piece).buffer(half, 4)


def sections(poses: List[Pose2D], infos: Sequence[SegmentInfo]) -> List[List[Pose2D]]:
    """The poses section by section, those of more than one."""
    bounds = [info.start for k, info in enumerate(infos) if k == 0 or info.section != infos[k - 1].section]
    bounds.append(len(poses))
    return [poses[a:b] for a, b in zip(bounds, bounds[1:]) if b - a > 1]


def blade_ways(cfg: PlannerConfig, poses: Sequence[Pose2D]) -> numpy.ndarray:
    """From where to where (x0, y0, x1, y1) the blade goes from each of the poses to the next."""
    x, y, yaw = numpy.array(poses, float).reshape(-1, 3).T
    c, s = numpy.cos(yaw), numpy.sin(yaw)
    at = numpy.stack([x + cfg.blade_ahead * c - cfg.blade_offset * s,
                      y + cfg.blade_ahead * s + cfg.blade_offset * c], 1)
    return numpy.hstack([at[:-1], at[1:]])


def left_more(cfg: PlannerConfig, old: List[List[Pose2D]], new: List[List[Pose2D]], free) -> float:
    """How much more of free the blade leaves driving new than old (< 0: less), m2 (runs of poses), from where they
    differ: what it mows on the ways only one of them has, but for what it does on those of the other or of both. To
    0.001 of the same worked out from all of both (its round corners aren't quite round)."""
    half, runs, last = 0.5 * cfg.mower_width, [], []
    for sections_of in old, new:  # (each way from one place of the blade to the next, where a section's last one is)
        ways = [numpy.zeros((0, 4))]
        for run in sections_of:
            ways.append(blade_ways(cfg, run))
        runs.append(numpy.vstack(ways))
        last.append(numpy.cumsum([len(w) for w in ways]) - 1)
    marks = [numpy.ascontiguousarray(way).view('V32').ravel() for way in runs]
    both = [numpy.isin(marks[k], marks[1 - k]) for k in (0, 1)]

    def swept(k: int, on: numpy.ndarray) -> Any:  # (those of its ways, those one after the other in one)
        at = numpy.nonzero(on)[0]
        cuts = numpy.nonzero((numpy.diff(at) > 1) | numpy.isin(at[:-1], last[k]))[0] + 1
        return union(LineString(numpy.vstack([runs[k][part, :2], runs[k][part[-1:], 2:]])).buffer(half, 4)
                     for part in numpy.split(at, cuts) if len(part))

    gone, come = swept(0, ~both[0]), swept(1, ~both[1])
    left, less = gone.intersection(free).difference(come), come.intersection(free).difference(gone)
    way, near = runs[1], numpy.zeros(len(runs[1]), bool)  # (near: of both, by a piece of those)
    lo, hi = numpy.minimum(way[:, :2], way[:, 2:]) - half, numpy.maximum(way[:, :2], way[:, 2:]) + half
    for piece in [*polygons(left), *polygons(less)]:
        x0, y0, x1, y1 = piece.bounds
        near |= (lo[:, 0] <= x1) & (hi[:, 0] >= x0) & (lo[:, 1] <= y1) & (hi[:, 1] >= y0)
    mowed = swept(1, near & both[1])
    return left.difference(mowed).area - less.difference(mowed).area


def plan_footprint(plan: CoveragePlan, blade: bool = True) -> Optional[Footprint]:
    """The plan's Footprint, blade: with the blade kept off the areas not to mow (as planned)."""
    cfg = plan.config
    if cfg is None or not cfg.body or plan.body_space is None:
        return None
    return Footprint(plan.body_space, cfg.body_outline, cfg.spin_margin,
                     blade=Blade.of(plan.unmowed, cfg) if blade else None)


def blade_over(plan: CoveragePlan) -> List[Dict[str, Any]]:
    """The poses where the blade reaches over what it keeps off (plan.unmowed) further than BLADE_SLACK: [{x, y, yaw,
    kind, m}], kind as body_out has it, m how far its disc reaches over; turning on the spot where the heading jumps
    by more than SPIN (anywhere on the last SPIN_BACK of the way in with a spin_margin, like Footprint.fits_turn)."""
    cfg = plan.config
    blade = Blade.of(plan.unmowed, cfg) if cfg is not None else None
    if blade is None:
        return []
    kind_at: Dict[int, str] = {}
    backwards = _backwards(plan.segments, len(plan.poses))
    for seg in plan.segments:
        kind = {TURN: 'turn', TRANSIT: 'transit', PERIMETER: 'loop'}.get(seg.kind, 'loop' if seg.maneuver == 'ring'
                                                                         else 'lane')
        for i in range(seg.start, seg.end + 1):
            kind_at[i] = kind
    starts, back = set(plan.section_starts), SPIN_BACK if cfg.spin_margin > 0 else 0.0
    out = []
    for i, p in enumerate(plan.poses):
        before = plan.poses[i - 1] if i and i not in starts else None
        spin = before is not None and abs(normalize_angle(p.yaw - before.yaw)) > SPIN
        way = -back if backwards[i] else back
        d, at = blade.depth(p.x, p.y, before.yaw, p.yaw, way * math.cos(before.yaw), way * math.sin(before.yaw)) \
            if spin else blade.depth(p.x, p.y, p.yaw)
        if at is not None and d > 0.0:
            out.append({'x': round(p.x, 3), 'y': round(p.y, 3), 'yaw': round(p.yaw, 3),
                        'kind': 'spin' if spin else kind_at.get(i, 'transit'), 'm': round(d + BLADE_SLACK, 3)})
    return out


def _backwards(segments: List[SegmentInfo], n: int) -> List[bool]:
    """For each of n poses whether the mower came to it backing up (the step to it in a segment driven backwards)."""
    out = [False] * n
    for seg in segments:
        if seg.reverse:
            out[seg.start + 1:seg.end + 1] = [True] * (seg.end - seg.start)
    return out


def on_recorded(segments: Sequence, names, n: int) -> List[bool]:
    """For each of n poses whether it's the recorded loop's (recorded_loop; names: its pieces, CoveragePlan's
    recorded_loops): of a PERIMETER segment of one of them, its ways on and off too, but not where a way on starts and
    one off ends: there the mower drives as anywhere (turning on the spot with spin_margin too)."""
    out, ends = [False] * n, {}
    for seg in segments if names else ():
        if seg.kind == PERIMETER and seg.source in names:
            out[seg.start:seg.end + 1] = [True] * (seg.end + 1 - seg.start)
            ends[seg.source] = (ends.get(seg.source, (seg,))[0], seg)
    for first, last in ends.values():
        if first.maneuver == 'lead':
            out[first.start] = False
        if last.maneuver == 'lead':
            out[last.end] = False
    return out


def recorded_footprint(plan: CoveragePlan, blade: bool = False) -> Optional[Tuple[Footprint, Tuple[str, ...]]]:
    """(the body's check on the recorded loop, its pieces by name) as body_out takes it, None where the plan has
    none. blade: with the blade kept off the areas not to mow (as plan_footprint's)."""
    cfg = plan.config
    if cfg is None or not cfg.body or plan.recorded_space is None or not plan.recorded_loops:
        return None
    return loop_footprint(plan.recorded_space, cfg, Blade.of(plan.unmowed, cfg) if blade else None), \
        tuple(plan.recorded_loops)


def body_out(poses: List[Pose2D], segments: List[SegmentInfo], section_starts: List[int],
             footprint: Footprint, recorded: Optional[Tuple[Footprint, Sequence[str]]] = None,
             between: bool = False) -> List[Dict[str, Any]]:
    """The poses where the body sticks out: [{x, y, yaw, kind}], kind 'spin' (turning on the spot there), 'turn',
    'lane_end', 'loop' or 'transit' (what the pose belongs to). On the turns between lanes spin_margin further in
    (footprint.OnTurn). Turning on the spot where it came backing up, the way in is ahead of it (segments driven
    backwards). recorded (recorded_footprint): the recorded loop's poses in its own space instead. between: where a
    section starts close to where the one before ends, the way over too (SECTION_NEAR: a plan mower_logic drives; one
    that went through starts.reached_starts has its ways there checked by the robot's arrives)."""
    kind_at: Dict[int, str] = {}
    on_turn = [False] * len(poses)  # (on the way to it: a turn between lanes)
    for seg in segments:
        kind = {TURN: 'turn', TRANSIT: 'transit', PERIMETER: 'loop'}.get(seg.kind, 'loop' if seg.maneuver == 'ring'
                                                                         else 'lane_end')
        for i in range(seg.start, seg.end + 1):
            kind_at[i] = kind
        on_turn[seg.start + 1:seg.end + 1] = [seg.kind == TURN] * (seg.end - seg.start)
    out = []
    backwards = _backwards(segments, len(poses))
    mild = on_recorded(segments, recorded[1], len(poses)) if recorded is not None else None
    for a, b in zip(section_starts, list(section_starts[1:]) + [len(poses)]):
        part = poses[a:b]
        bad = footprint.bad_poses(part, on_turn[a:b], backwards[a:b] if any(backwards[a:b]) else None)
        mine = [i for i in range(len(part)) if mild[a + i]] if mild is not None else []
        if mine:
            rec = recorded[0]
            fit = dict(zip(mine, rec.fit([part[i] for i in mine])))
            own = [i for i in mine if not (rec.fits_turn(part[i].x, part[i].y, part[i - 1].yaw, part[i].yaw,
                                                         backwards[a + i]) if rec.spins(part, i) else fit[i])]
            bad = sorted(own + [i for i in bad if not mild[a + i]])
        for i in bad:
            p = part[i]
            out.append({'x': round(p.x, 3), 'y': round(p.y, 3), 'yaw': round(p.yaw, 3),
                        'kind': 'spin' if footprint.spins(part, i) else kind_at.get(a + i, 'transit')})
    for a in section_starts[1:] if between else ():  # (the ways over close to the sections' ends, see SECTION_NEAR)
        if 0 < a < len(poses) and math.hypot(poses[a].x - poses[a - 1].x, poses[a].y - poses[a - 1].y) <= SECTION_NEAR:
            out.extend({'x': round(p.x, 3), 'y': round(p.y, 3), 'yaw': round(p.yaw, 3), 'kind': kind}
                       for p, kind in way_over(footprint, poses[a - 1], poses[a], backwards[a - 1]))
    return out


def way_over(footprint: Footprint, e: Pose2D, s: Pose2D, backwards: bool = False) -> List[Tuple[Pose2D, str]]:
    """Where the body sticks out driving from e (where a section ends; backwards: it got there backing up) to s (where
    the next one starts) as mower_logic does: turning on the spot to face s, straight there (poses SECTION_STEP apart),
    turning into s's heading. [(pose, 'spin' or 'transit')], none where it fits all along."""
    d = math.hypot(s.x - e.x, s.y - e.y)
    h = math.atan2(s.y - e.y, s.x - e.x) if d > 1e-6 else s.yaw
    k = max(1, int(math.ceil(d / SECTION_STEP)))
    wrong = [(e, 'spin')] if angle_diff(h, e.yaw) > SPIN and not footprint.fits_turn(e.x, e.y, e.yaw, h, backwards) \
        else []
    wrong += [(p, 'transit') for p in (Pose2D(e.x + (s.x - e.x) * j / k, e.y + (s.y - e.y) * j / k, h)
                                       for j in range(1, k)) if not footprint.fits_pose(p.x, p.y, p.yaw)]
    if angle_diff(s.yaw, h) > SPIN and not footprint.fits_turn(s.x, s.y, h, s.yaw):
        wrong.append((s, 'spin'))
    return wrong


def fits_over(footprint: Footprint, e: Pose2D, s: Pose2D, backwards: bool = False) -> bool:
    """not way_over(footprint, e, s, backwards), quicker: the turns first, the way between as all_fit has it."""
    d = math.hypot(s.x - e.x, s.y - e.y)
    h = math.atan2(s.y - e.y, s.x - e.x) if d > 1e-6 else s.yaw
    if angle_diff(h, e.yaw) > SPIN and not footprint.fits_turn(e.x, e.y, e.yaw, h, backwards) or \
            angle_diff(s.yaw, h) > SPIN and not footprint.fits_turn(s.x, s.y, h, s.yaw):
        return False
    k = max(1, int(math.ceil(d / SECTION_STEP)))
    return k < 2 or footprint.all_fit([Pose2D(e.x + (s.x - e.x) * j / k, e.y + (s.y - e.y) * j / k, h)
                                       for j in range(1, k)])


def blade_points(plan: CoveragePlan, start: int, end: int) -> List[XY]:
    """Where the blade's centre is at poses start..end: blade_offset to the left of each, blade_ahead ahead."""
    off = plan.config.blade_offset if plan.config else 0.0
    ahead = plan.config.blade_ahead if plan.config else 0.0
    return [(p.x + ahead * math.cos(p.yaw) - off * math.sin(p.yaw),
             p.y + ahead * math.sin(p.yaw) + off * math.cos(p.yaw)) for p in plan.poses[start:end + 1]]


def swept_area(plan: CoveragePlan, mower_width: float, simplify: float = 0.0):
    """What the blade covers along the whole path (a disk of mower_width), for checks and plots. simplify: the
    blade's way that much simpler first (quicker, for comparing plans)."""
    ends = list(plan.section_starts[1:]) + [len(plan.poses)]
    lines = [LineString(blade_points(plan, a, b - 1)) for a, b in zip(plan.section_starts, ends) if b - a >= 2]
    if simplify > 0:
        lines = [line.simplify(simplify) for line in lines]
    if not lines:
        return Polygon()
    # (GEOS takes a lot longer for one long way crossing itself all over than for pieces of it and their union. Cut
    # in the middle of a piece at least the width long, the two ends' round caps lie in the strip of the other half:
    # the union is the same area)
    return union(LineString(piece).buffer(0.5 * mower_width + SWEPT_SLACK, 4) for line in lines
                 for piece in _pieces(list(line.coords), SWEPT_PIECE, mower_width))


def _pieces(pts: List[XY], n: int, cut: float) -> List[List[XY]]:
    """pts in pieces of at least n points, cut in the middle of a straight piece at least `cut` long."""
    out, cur = [], [pts[0]]
    for p, q in zip(pts, pts[1:]):
        if len(cur) >= n and math.hypot(q[0] - p[0], q[1] - p[1]) >= cut:
            m = (0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1]))
            out.append(cur + [m])
            cur = [m]
        cur.append(q)
    out.append(cur)
    return out
