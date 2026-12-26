"""Where mower_logic gets from a section's end to the next one's start itself (no arrives, see starts.py): where it'd
turn there with no room for the body (sections close together, a turn _fit_body refused: Review 19), the end and the
start left out as far as it takes for that way to fit (left_ends, sweep.fits_over) (mkay 24.11.: no turn where the body
has no room, unmowed rather than a contact; with back_out a section ends backing up first, starts.backed_out). And
where it'd turn towards wherever it goes from there, the dock (the plan's end, a section's with the next one further
off): on from there forwards to where the body turns, else ended earlier (away_ends)."""

import dataclasses
import heapq
import math
from typing import Dict, Iterator, List, Optional, Tuple

from shapely.geometry import Point

from .bodyfit import unchecked_said
from .config import TRANSIT, CoveragePlan, SegmentInfo
from .drive import keeps_margin
from .handover import _lengths
from .maneuvers import join, path_length, sample_arc, sample_straight
from .mathutil import Pose2D
from .starts import BACK_OUT_MAX, _at, _bounds, _rebuilt
from .sweep import SECTION_NEAR, fits_over, on_recorded, plan_footprint, recorded_footprint, swept_area

# poses tried OVER_STEP m of path apart for where a section ends and where the next one starts, those with BACK_OUT_MAX
# m of either left out at most first, then any further on OVER_FAR apart; OVER_TRIES ways of each a place at most
OVER_STEP = 1.0
OVER_FAR = 1.0
OVER_TRIES = 20000
# away_ends: an arc of turn_radius (AWAY_RADIUS at least) or AWAY_WIDER times that (along a wall the rear swings out
# less on a wider one) by AWAY_TURNS (rad) either way, then up to AWAY_ON m straight on
AWAY_RADIUS = 0.3
AWAY_WIDER = (1.0, 2.0, 4.0)
AWAY_TURNS = tuple(math.radians(a) for a in range(15, 181, 15))
AWAY_ON = 1.5


def left_ends(plan: CoveragePlan) -> CoveragePlan:
    """Without arrives (mower_logic gets from where a section ends to where the next one starts itself, sweep.fits_over):
    where a section starts close to where the one before ends (sweep.SECTION_NEAR) and the way between doesn't fit,
    the end of the one before and the start of the next left out as far as it takes for the way between them to fit:
    of the poses OVER_STEP m apart the pair leaving the least out, BACK_OUT_MAX m of either at most first, else any
    further on (OVER_FAR apart: the rest of the section, the next ones' too); a section ending backing up (backed_out)
    ends there. Where none fits (OVER_TRIES each), the plan ends where the section before does (stuck).
    stats['left_ends']: {'places': [[x, y, m left out]], 'stuck': [[x, y]], 'unmowed_m2'}, _fit_body's unchecked
    places it settles taken off its warning."""
    fp = plan_footprint(plan, blade=False)
    bounds = _bounds(plan) if fp is not None and plan.poses else []
    if len(bounds) < 2:
        return plan
    poses, n = plan.poses, len(plan.poses)
    back = [False] * n  # (got to backing up)
    for seg in plan.segments:
        if seg.reverse:
            back[seg.start + 1:seg.end + 1] = [True] * (seg.end - seg.start)
    starts = {a for a, _ in bounds}

    def hop(i: int) -> float:  # m from the pose before within its section
        return 0.0 if i in starts else math.hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y)

    cut: List[Tuple[int, int]] = []
    places, stuck, settled = [], [], []  # type: Tuple[List[list], List[list], List[list]]
    low = 0  # (the first pose a section may still end at: none before a cut)
    for (first, e), (s, _) in zip(bounds, bounds[1:]):
        if s < low or e < low:
            continue
        a, b = poses[e], poses[s]
        if math.hypot(b.x - a.x, b.y - a.y) > SECTION_NEAR or fits_over(fp, a, b, back[e]):
            continue
        # ((m left out, pose) where it may end, where the next may start: two poses of a section kept at least)
        ends, d = [(0.0, e)], 0.0
        if not back[e]:
            for i in range(e - 1, max(first, low), -1):
                d += hop(i + 1)
                if d >= ends[-1][0] + OVER_STEP:
                    ends.append((d, i))
        begins, d = [(0.0, s)], 0.0
        for j in range(s + 1, n - 1):
            d += hop(j)
            if (d >= begins[-1][0] + OVER_STEP or j in starts) and j + 1 not in starts:
                begins.append((d, j))
        got = _pair(fp, poses, back, ends, begins)
        if got is None:  # (no start further on gets there either: the plan ends here, unmowed rather than a contact)
            stuck, cut = [_at(b)], cut + [(s, n)]
            break
        i, j = got
        cut += [(i + 1, e + 1), (s, j)]
        places.append(_at(b) + [round(sum(hop(k) for k in range(i + 1, e + 1)) +
                                      sum(hop(k) for k in range(s + 1, j + 1)), 2)])
        settled.append(_at(b))
        low = j
    if not places and not stuck:
        return plan
    report = {'places': places, 'stuck': stuck, 'unmowed_m2': 0.0}
    warnings = list(plan.warnings)
    fitted = plan.stats.get('body_fit')
    if fitted and fitted.get('unchecked') and settled:
        left = [p for p in fitted['unchecked'] if p not in settled]
        warnings = [w for w in warnings if w != unchecked_said(fitted['unchecked'])] + \
            ([unchecked_said(left)] if left else [])
        fitted = dict(fitted, unchecked=left)
    out = dataclasses.replace(plan, stats=dict(plan.stats, left_ends=report,
                                               **({'body_fit': fitted} if fitted else {})), warnings=warnings)
    if cut:
        out = _rebuilt(out, [c for c in cut if c[0] < c[1]], {})
        width = plan.config.mower_width if plan.config is not None else 0.0
        if width > 0:
            report['unmowed_m2'] = round(swept_area(plan, width).difference(swept_area(out, width)).area, 3)
    if places:
        out.warnings.append(f'{len(places)} places where mower_logic would turn with no room for the body between '
                            f'sections: their ends and starts left out, {sum(m for _, _, m in places):.1f} m of the '
                            f'path, {report["unmowed_m2"]:.2f} m2 more unmowed: at ' +
                            ', '.join(f'({x:.2f}, {y:.2f})' for x, y, _ in places))
    if stuck:
        out.warnings.append('a place where mower_logic would turn between sections with no room for the body, leaving '
                            'out more doesn\'t help: the rest of the plan left out from (%.2f, %.2f)' % tuple(stuck[0]))
    return out


def away_ends(plan: CoveragePlan) -> CoveragePlan:
    """Without arrives and back_out: where the plan ends (and a section with the next one starting further off than
    SECTION_NEAR, see left_ends) mower_logic turns on the spot towards wherever it goes from there: where the body
    doesn't turn whatever way it's going to, the path goes on forwards, on an arc and straight on, to the closest place
    it does (_away: a TRANSIT, maneuver 'away'; all of it stays mowed), else from the last pose before it such a way
    leaves or the body turns at, the rest left out (mkay 24.11.: unmowed rather than a turn with no room). Where there's
    none in the section it ends as planned (stuck). stats['away_ends']: {'places': [[x, y, m on from there]], 'ended':
    [[x, y, m left out]], 'stuck': [[x, y]], 'unmowed_m2'}."""
    fp = plan_footprint(plan, blade=False)
    bounds = _bounds(plan) if fp is not None and plan.poses else []
    poses = plan.poses
    recorded = recorded_footprint(plan, blade=True)
    mild = on_recorded(plan.segments, recorded[1], len(poses)) if recorded is not None else None
    keeps = plan_footprint(plan)  # (the way's part of the plan: with the blade)
    places, ended, stuck = [], [], []  # type: Tuple[List[list], List[list], List[list]]
    ways, cut = {}, []
    for n, (first, e) in enumerate(bounds):
        p = poses[e]
        if n + 1 < len(bounds):
            q = poses[bounds[n + 1][0]]
            if math.hypot(q.x - p.x, q.y - p.y) <= SECTION_NEAR:
                continue
        if next((s.reverse for s in reversed(plan.segments) if s.start <= e <= s.end), False) or _turns(fp, p):
            continue
        d, looked = 0.0, -OVER_STEP
        for i in range(e, first, -1):  # (two poses of it kept)
            q = poses[i]
            d += math.hypot(poses[i + 1].x - q.x, poses[i + 1].y - q.y) if i < e else 0.0
            way = [] if i < e and _turns(fp, q) else None
            if way is None and d >= looked + OVER_STEP:
                looked = d
                way = _away(plan, fp, keeps, recorded[0] if mild is not None and mild[i] else None,
                            poses[max(first, i - 6):i], q)
            if way is not None:
                break
        else:
            stuck.append(_at(p))
            continue
        if way:
            ways[i] = way
            places.append(_at(q) + [round(path_length(way), 2)])
        if i < e:
            cut.append((i + 1, e + 1))
            ended.append(_at(p) + [round(d, 2)])
    if not places and not ended and not stuck:
        return plan
    report = {'places': places, 'ended': ended, 'stuck': stuck, 'unmowed_m2': 0.0}
    out = dataclasses.replace(plan, stats=dict(plan.stats, away_ends=report), warnings=list(plan.warnings))
    if cut:
        out = _rebuilt(out, cut, {})
    if ways:
        out = _gone_on(out, {_at_index(cut, i): way for i, way in ways.items()})
    if cut or ways:
        out = dataclasses.replace(out, stats=dict(out.stats, **_lengths(out.poses, out.segments)))
    if ended:
        width = plan.config.mower_width
        report['unmowed_m2'] = round(swept_area(plan, width).difference(swept_area(out, width)).area, 3)
        out.warnings.append(f'{len(ended)} places where the path ended with no room for the body to turn on the spot '
                            f'and no way on from there: ended earlier, {sum(m for _, _, m in ended):.1f} m of the path '
                            f'left out, {report["unmowed_m2"]:.2f} m2 more unmowed: at ' +
                            ', '.join(f'({x:.2f}, {y:.2f})' for x, y, _ in ended))
    if stuck:
        out.warnings.append(f'{len(stuck)} places where the path ends with no room for the body to turn on the spot, '
                            'mower_logic may turn there: at ' + ', '.join(f'({x:.2f}, {y:.2f})' for x, y in stuck))
    return out


def _turns(fp, p: Pose2D) -> bool:
    """Whether the body turns on the spot at p into any heading, either way round."""
    return fp.fits_turn(p.x, p.y, p.yaw, p.yaw + math.pi)


def _away(plan: CoveragePlan, fp, keeps, loop, before: List[Pose2D], p: Pose2D) -> Optional[List[Pose2D]]:
    """The shortest way on from p (first) to where the body turns whatever way (_turns), see AWAY_TURNS, keeping
    spin_margin on its arc where one does; None where none fits. loop: the recorded loop's Footprint where p is on it
    (the way fits in it or as ever, the plan's own check)."""
    step = plan.config.waypoint_spacing or 0.1
    least = max(AWAY_RADIUS, plan.config.turn_radius)
    room = plan.robot_space
    best: List[Optional[Tuple[float, List[Pose2D]]]] = [None, None]
    for radius, turn in ((least * w, side * a) for w in AWAY_WIDER for a in AWAY_TURNS for side in (1.0, -1.0)):
        if all(best) and radius * abs(turn) >= best[0][0]:
            continue
        arc = sample_arc(p.x, p.y, p.yaw, radius, turn, step)
        q = arc[-1]
        on = sample_straight(q.x, q.y, q.x + AWAY_ON * math.cos(q.yaw), q.y + AWAY_ON * math.sin(q.yaw), q.yaw, step)
        length = path_length(arc)
        fits = [keeps.fits_pose(o.x, o.y, o.yaw) or loop is not None and loop.fits_pose(o.x, o.y, o.yaw)
                for o in arc[1:]]
        if not all(fits):
            continue
        for k, o in enumerate(on):
            if k and not keeps.fits_pose(o.x, o.y, o.yaw):
                break
            m = length + math.hypot(o.x - q.x, o.y - q.y)
            if best[0] is not None and m >= best[0][0]:
                break
            if room.covers(Point(o.x, o.y)) and _turns(fp, o):
                way = join(arc, on[:k + 1]) if k else arc
                kept = keeps_margin(fp, step, before, way, o.yaw)
                if best[not kept] is None or m < best[not kept][0]:
                    best[not kept] = m, way
                break
    got = best[0] or best[1]
    return got[1] if got is not None else None


def _at_index(cut: List[Tuple[int, int]], i: int) -> int:
    """Pose i's index with the ranges cut left out."""
    return i - sum(b - a for a, b in cut if b <= i)


def _gone_on(plan: CoveragePlan, ways: Dict[int, List[Pose2D]]) -> CoveragePlan:
    """plan with each of ways (from the last pose of a section, by its index: that pose first) put in after it."""
    poses: List[Pose2D] = []
    index, segments = [], []
    for i, p in enumerate(plan.poses):
        index.append(len(poses))
        poses.append(p)
        poses.extend(ways[i][1:] if i in ways else ())
    for k, s in enumerate(plan.segments):
        segments.append(dataclasses.replace(s, start=index[s.start], end=index[s.end]))
        if s.end in ways and (k + 1 == len(plan.segments) or plan.segments[k + 1].section != s.section):
            segments.append(SegmentInfo(TRANSIT, index[s.end], index[s.end] + len(ways[s.end]) - 1, False, 'away',
                                        s.section, s.source))
    return dataclasses.replace(plan, poses=poses, segments=segments, section_starts=[
        index[i] for i in plan.section_starts])


def _pair(fp, poses: List[Pose2D], back: List[bool], ends: List[Tuple[float, int]],
          begins: List[Tuple[float, int]]) -> Optional[Tuple[int, int]]:
    """(where it ends, where the next starts) of ends and begins ((m left out, pose) each) the way between fits,
    leaving the least out: BACK_OUT_MAX m of either at most first, else any OVER_FAR apart (OVER_TRIES of each)."""
    for near in (True, False):
        xs = [x for x in ends if x[0] <= BACK_OUT_MAX] if near else _every(ends, OVER_FAR)
        ys = [y for y in begins if y[0] <= BACK_OUT_MAX] if near else _every(begins, OVER_FAR)
        tried = 0
        for i, j in _least(xs, ys):
            (da, x), (db, y) = xs[i], ys[j]
            if not near and da <= BACK_OUT_MAX and db <= BACK_OUT_MAX:
                continue  # (tried before)
            if tried == OVER_TRIES:
                break
            tried += 1
            if fits_over(fp, poses[x], poses[y], back[x]):
                return x, y
    return None


def _every(xs: List[Tuple[float, int]], apart: float) -> List[Tuple[float, int]]:
    """Of xs (m, pose: m growing) the first and then those apart m on from the last kept."""
    out = xs[:1]
    for x in xs[1:]:
        if x[0] >= out[-1][0] + apart:
            out.append(x)
    return out


def _least(xs: List[Tuple[float, int]], ys: List[Tuple[float, int]]) -> Iterator[Tuple[int, int]]:
    """(k, m) of xs and ys (each by its first, growing), the sum of their firsts growing."""
    if not xs or not ys:
        return
    heap, seen = [(xs[0][0] + ys[0][0], 0, 0)], {(0, 0)}
    while heap:
        _, k, m = heapq.heappop(heap)
        yield k, m
        for nk, nm in ((k + 1, m), (k, m + 1)):
            if nk < len(xs) and nm < len(ys) and (nk, nm) not in seen:
                seen.add((nk, nm))
                heapq.heappush(heap, (xs[nk][0] + ys[nm][0], nk, nm))
