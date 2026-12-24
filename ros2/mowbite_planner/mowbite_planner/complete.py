"""The completion stage: what the path leaves of the lawn mowed by moves the body fits (strokes.py), one after the
other from the path's end where the ranking says they're worth it (objective.better) and worth their way (PER_M)
(mop_up); then into the nooks those don't get to, on arcs all the way (nooks.py, InNooks); or what a mow left, as a
path of its own (mowed). Every move's body is checked before it's taken like check_plan does (body_out with on_turn,
the turns also found from the way), with the path's end before it."""

import dataclasses
import math
import types
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

import numpy

from . import nooks
from .bodyfit import _assemble, _turn_at
from .config import LANE, PERIMETER, TRANSIT, TURN, XY, PathSegment, PlannerConfig, SegmentInfo
from .drive import BODY_OUT, turning
from .geometry import polygons
from .footprint import Footprint
from .maneuvers import path_length, same_position
from .mathutil import Pose2D
from .nooks import Ways
from .objective import Cost, better, counted, seconds
from .report import drive_time
from .strokes import ACCESS, BUDGET, COST, MOVE_MIN, SMALL, Kit, Move, Rest, moves_for
from .sweep import blade
from .transit import TransitPlanner

PIECES = 60  # pieces worked on at most, the biggest first
STROKES = 1000  # moves built at most for a plan
DRIVES = 600  # drives worked out at most for a plan
LEAST = 0.01  # m2 a piece mop_up works on at least
LEAST_MOWED = 0.02  # and one of what a mow left (the node's LEFT_PIECE)
WINDOW = 12  # poses of the path before a move its cost is taken over at least
CHECK_M = 0.7  # m of path before a move its body is checked over at least
SPIN_OUT = 0.002  # m turning on the spot (footprint.TURN_STEP's)
PER_M = 0.002  # m2 a move mows of what's left at least for each m it takes, the way there included
HOME_SPEED = 0.35  # m/s on the way home from where the path ends (the ranking's)
REACH_SLACK = 0.01  # m the blade's reach is taken further (buffer's corners lie inside the circle)

Window = Tuple[List[Pose2D], List[bool]]  # poses and whether each is on a turn between lanes (body_out's on_turn)


@dataclasses.dataclass(eq=False)
class Chain:
    parts: List[Tuple[str, List[Pose2D]]]  # (kind, poses) one after the other
    moves: List[Move]
    cost: Cost = Cost()  # what it costs more than the path without
    gain: float = 0.0  # m2 its moves mow of what's left


def _minus(a: Cost, b: Cost) -> Cost:
    return Cost(*(x - y for x, y in zip(dataclasses.astuple(a), dataclasses.astuple(b))))


def _joined(*parts: Window) -> Window:
    """The parts one after the other, one pose a position (the later, see maneuvers.join)."""
    poses: List[Pose2D] = []
    flags: List[bool] = []
    for ps, fs in parts:
        for p, f in zip(ps, fs):
            if poses and same_position(poses[-1], p):
                poses[-1], flags[-1] = p, f
            else:
                poses.append(p)
                flags.append(f)
    return poses, flags


def _plain(poses: Sequence[Pose2D]) -> Window:
    return list(poses), [False] * len(poses)


def _ahead(fp: Footprint, w: Window) -> Window:
    """w with _turn_at's pose before each turn on the spot (where the body fits), with the flag of the pose after."""
    poses, flags = w
    if not poses:
        return [], []
    ahead, _ = _turn_at(types.SimpleNamespace(body=fp.poses_fit), poses,
                        [SegmentInfo(TRANSIT, 0, len(poses) - 1, False, '', 0)])
    on, j = [], 0
    for q in ahead:
        on.append(flags[min(j, len(flags) - 1)])
        j += q is poses[min(j, len(poses) - 1)]
    return ahead, on


def _counted(fp: Footprint, poses: List[Pose2D], transit_s: float = 0.0) -> Cost:
    """objective.counted of poses as they'll be in the plan (_turn_at's poses in)."""
    return counted(_ahead(fp, _plain(poses))[0], transit_s)


class Placer:
    """Puts moves one after the other at the path's end (or from start: a path of its own)."""

    def __init__(self, kit: Kit, poses: List[Pose2D], segments: List[SegmentInfo], rest: Rest):
        self.kit, self.rest, self.P = kit, rest, poses
        n = len(poses)
        self.on_turn = [False] * n
        self.section = numpy.zeros((n, 2), int)  # (first, last) of the section of each pose
        for s in segments:
            self.on_turn[s.start + 1:s.end + 1] = [s.kind == TURN] * (s.end - s.start)
        first = 0
        for k, s in enumerate(segments):
            if k == 0 or segments[k - 1].section != s.section:
                first = s.start
            if k == len(segments) - 1 or segments[k + 1].section != s.section:
                self.section[first:s.end + 1] = (first, s.end)
        self.chain: Optional[Chain] = None
        self.failed: Dict[str, int] = {}
        self.ways: Optional[Ways] = None  # (searched for where drive.py has none the body fits)

    def _fail(self, why: str) -> None:
        self.failed[why] = self.failed.get(why, 0) + 1

    def _fitting(self, before: Sequence[Pose2D], way: Optional[List[Pose2D]]) -> Optional[List[Pose2D]]:
        """way where it's allowed and the body fits from before on, not turning on the spot in the lanes' field (on an
        arc it may), else None."""
        kit = self.kit
        if way is None or not kit.inside(way, True).all():
            return None
        joined = _joined(_plain(before), _plain(way))[0]
        if not kit.fp.poses_fit(joined):
            return None
        new = joined[len(before) - 1:]
        if kit.turns_in_field([p for a, b in zip(new, new[1:]) if same_position(a, b) for p in (a, b)]):
            return None
        return way

    def _bad(self, poses: List[Pose2D], flags: List[bool]) -> Set[Pose2D]:
        """The poses where the body sticks out (with _turn_at's poses before turning on the spot): as body_out has it
        (flags: on a turn between lanes), and on a turn found from the way more than BODY_OUT."""
        if not poses:
            return set()
        fp = self.kit.fp
        ahead, on = _ahead(fp, (poses, flags))
        bad = set(fp.bad_poses(ahead, on))
        turn = (numpy.array(on, bool) | turning(ahead)).tolist()
        more = [k for k in fp.bad_poses(ahead, turn) if k not in bad]
        if more:
            out = fp.out_by([(ahead[k - 1] if k else None, ahead[k]) for k in more], on_turn=[turn[k] for k in more])
            bad.update(k for k, (d, xy) in zip(more, out) if xy is not None and d > BODY_OUT)
        if fp.turning is fp:  # (without spin_margin a turn on the spot is checked at its headings: here along its arcs)
            spins = [k for k in range(1, len(ahead)) if k not in bad and fp.spins(ahead, k)]
            if spins:
                bad.update(k for k, (d, _) in zip(spins, fp.out_by([(ahead[k - 1], ahead[k]) for k in spins]))
                           if d > SPIN_OUT)
        return {ahead[k] for k in bad}

    def _fits(self, before: Window, ways: List[Pose2D], after: Window) -> bool:
        """Whether nothing of before, ways and after sticks out that didn't of before and after."""
        new = _joined(before, _plain(ways), after)
        return not (self._bad(*new) - self._bad(*_joined(before, after)))

    def _worth(self, d: Optional[Chain]) -> bool:
        return d is not None and d.gain >= MOVE_MIN and better(d.cost, Cost(left_m2=d.gain)) is True

    def _home(self, a: XY, b: Optional[XY]) -> float:
        """s of the way from a to b (home), 0 without b."""
        if b is None:
            return 0.0
        way = self.kit.transit.path(a, b) or [a, b]
        return sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(way, way[1:])) / HOME_SPEED

    def _onto_chain(self, tail: Window, m: Move, home: Optional[XY], gone: float, start: Optional[XY]):
        """m on at the chain's end: (the way there, m as a Chain with what it costs, the way home from its end counted
        in place of the one before (gone), the new tail, the way home from there), else why not."""
        first = not tail[0]
        if first and not self.kit.turns_at(numpy.array([[m.first.x, m.first.y]]))[0]:
            return ACCESS  # (a path of its own starts where the mower turns whatever way it gets there)
        way = [] if first else self._way(tail[0], m)
        if way is None:
            return ACCESS
        new = _joined(tail, _plain(way), _plain(m.poses))
        back = self._home((m.last.x, m.last.y), home)
        there = self._home((m.first.x, m.first.y), start) if first else 0.0
        trip = back - gone + there
        cost = _minus(_counted(self.kit.fp, new[0], drive_time(way)['s'] if way else 0.0),
                      _counted(self.kit.fp, tail[0])) + Cost(time_s=trip, dock_s=trip)
        d = Chain([], [m], cost, self.rest.gain(m.lines))
        if not self._worth(d):
            return COST
        if not first and d.gain < PER_M * path_length(new[0][len(tail[0]) - 1:]):
            return COST
        if not self._inside(way, m):
            return ACCESS
        if not self._fits(tail, _joined(_plain(way), _plain(m.poses))[0], ([], [])):
            return ACCESS
        return way, d, new, back

    def _inside(self, way: List[Pose2D], m: Move) -> bool:
        """Whether _turn_at's poses before turning on the spot lie where the centre may be too, on m mowing, on the way
        to it driving (between two poses the way may cut a corner of where it may be)."""
        kit = self.kit
        return bool(kit.inside(_ahead(kit.fp, _plain(m.poses))[0]).all()) and \
            bool(kit.inside(_ahead(kit.fp, _joined(_plain(way), _plain(m.poses)))[0], True).all())

    def _way(self, tail: List[Pose2D], m: Move) -> Optional[List[Pose2D]]:
        """The way from the tail's end onto m, drive.py's or straight on: the one turning on the spot, kinking and
        looping least, then the cheaper."""
        kit, best = self.kit, None
        to = m.first
        for link in (kit.drive(tail[-1], (to.x, to.y), to.yaw), kit.line(tail[-1], (to.x, to.y), to.yaw)):
            got = self._fitting(tail[-2:], link)
            if got is None:
                continue
            way = _joined(_plain(got))[0]
            c = _counted(kit.fp, _joined(_plain(tail[-2:]), _plain(way), _plain(m.poses[:2]))[0])
            key = (c.spins + c.kinks + c.loops, seconds(c))
            if best is None or key < best[0]:
                best = (key, way)
        if best is None and self.ways is not None:
            got = self._fitting(tail[-2:], self.ways.way(tail[-1], to))
            return _joined(_plain(got))[0] if got is not None else None
        return best[1] if best is not None else None

    def chained(self, moves: List[Move], why: Dict[int, str], start: Optional[XY] = None,
                home: Optional[XY] = None) -> None:
        """The moves one after the other from the path's end (start: as a path of its own from there), the nearest
        next where its way there fits and it's worth it, each the way along (Move.others) that costs least, the way
        home (to home) from where it ends counted. Those no way led to are tried again after the next one taken."""
        lo = int(self.section[-1][0]) if start is None else 0
        tail = _tail((self.P[lo:], self.on_turn[lo:]), CHECK_M, WINDOW) if start is None else ([], [])
        here = (self.P[-1].x, self.P[-1].y) if start is None else start
        chain, gone = Chain([], []), self._home(here, home)
        pending = list(moves)
        again: List[Move] = []

        def off(m: Move) -> float:
            return min(math.hypot(o.first.x - here[0], o.first.y - here[1]) for o in [m] + list(m.others))

        while pending:
            m = min(pending, key=lambda m: (off(m), m.piece))
            pending.remove(m)
            if self.rest.gain(m.lines) < MOVE_MIN:
                continue
            got = self._onto_chain(tail, m, home, gone, start)
            for o in m.others:
                other = self._onto_chain(tail, o, home, gone, start)
                if not isinstance(other, str) and (isinstance(got, str) or
                                                   seconds(other[1].cost) < seconds(got[1].cost)):
                    m, got = o, other
            if isinstance(got, str):
                why[m.piece] = got
                self._fail('chain')
                if got == ACCESS:
                    again.append(m)
                continue
            if again:
                pending, again = pending + again, []
            way, d, new, gone = got
            chain.parts += ([(TRANSIT, way)] if way else []) + [('', m.poses)]
            chain.moves.append(m)
            chain.cost, chain.gain = chain.cost + d.cost, chain.gain + d.gain
            self.rest.take(m.lines)
            tail = _tail(new, CHECK_M, WINDOW)
            here = (m.last.x, m.last.y)
        self.chain = chain if chain.moves else None


def _tail(w: Window, metres: float, n: int) -> Window:
    """The last poses of w: n at least, metres of path at least."""
    poses, flags = w
    k, run = len(poses) - 1, 0.0
    while k > 0 and (len(poses) - k < n or run < metres):
        run += math.hypot(poses[k].x - poses[k - 1].x, poses[k].y - poses[k - 1].y)
        k -= 1
    return poses[k:], flags[k:]


def _spliced(poses: List[Pose2D], segments: List[SegmentInfo], chain: Chain, maneuver: str,
             stroke: Optional[str] = None) -> Tuple[List[Pose2D], List[SegmentInfo]]:
    """The path with the chain at its end: drives TRANSIT, moves of kind stroke, else of the path's last segment's (a
    loop's PERIMETER, else LANE: no more paths for OpenMower than without)."""
    segs = [PathSegment(info.kind, poses[info.start:info.end + 1], info.reverse, info.maneuver, info.section,
                        info.source) for info in segments]
    kind = stroke or (PERIMETER if segments and segments[-1].kind == PERIMETER else LANE)
    section = segments[-1].section if segments else 0
    segs.extend(PathSegment(k or kind, p, False, maneuver, section, maneuver) for k, p in chain.parts)
    return _assemble(segs)


def _moves(kit: Kit, rest: Rest) -> Tuple[List[Move], Dict[int, str], int]:
    """The moves over the pieces of rest (the biggest PIECES), why pieces stay, the strokes built."""
    found = dataclasses.replace(rest)  # (taken from as moves are found, rest as they're placed)
    why: Dict[int, str] = {}
    moves: List[Move] = []
    tries = [STROKES]
    for k in range(len(rest.pieces)):
        if k >= PIECES or tries[0] <= 0:
            why[k] = BUDGET
            continue
        got, no = moves_for(kit, found, k, tries)
        moves += got
        if no:
            why[k] = no
    return moves, why, STROKES - tries[0]


def _stays(rest: Rest, why: Dict[int, str]) -> Dict[str, float]:
    out: Dict[str, float] = {}
    for k in range(len(rest.pieces)):
        a = rest.area(k)
        if a > 0:
            out[why.get(k) or SMALL] = round(out.get(why.get(k) or SMALL, 0.0) + a, 3)
    return out


def _reachable(cfg: PlannerConfig, left, drive_space):
    """Of left what the blade gets to at all, its centre in drive_space."""
    reach = math.hypot(cfg.blade_ahead, cfg.blade_offset) + 0.5 * cfg.mower_width + REACH_SLACK
    return left.intersection(drive_space.buffer(reach, 4))


def _unmowed(cfg: PlannerConfig, lawn, poses: List[Pose2D], segments: List[SegmentInfo]):
    """What the path leaves of lawn."""
    starts = [s.start for k, s in enumerate(segments) if k == 0 or s.section != segments[k - 1].section]
    ends = starts[1:] + [len(poses)]
    return lawn.difference(blade(cfg, *[poses[a:b] for a, b in zip(starts, ends) if b - a > 1], whole=True))


def _left(geom, least: float) -> float:
    return sum(p.area for p in polygons(geom) if p.area >= least)


def complete(cfg: PlannerConfig, fp: Footprint, transit: TransitPlanner, drive_space, transit_space, lawn,
             poses: List[Pose2D], segments: List[SegmentInfo], field=None,
             home: Optional[XY] = None) -> Tuple[List[Pose2D], List[SegmentInfo], Dict[str, Any]]:
    """mop_up: what the path leaves of lawn mowed by a chain of moves at its end (the centre in drive_space mowing,
    transit_space too on drives; headland_turns: field, the lanes' field the drives don't turn on the spot in; home:
    where the mower goes after). (poses, segments, stats)."""
    kit = Kit.of(cfg, fp, transit, drive_space, transit_space, DRIVES, field)
    left = _unmowed(cfg, lawn, poses, segments)
    rest = Rest.of(_reachable(cfg, left, drive_space), LEAST, kit.half)
    moves, why, built = _moves(kit, rest)
    placer = Placer(kit, poses, segments, rest)
    placer.chained(moves, why, home=home)
    out, infos = _spliced(poses, segments, placer.chain, 'mop_up') if placer.chain else (poses, segments)
    done = placer.chain.moves if placer.chain else []
    total = _left(left, LEAST)
    far = total - sum(p.area for p in rest.pieces)
    stays = dict(_stays(rest, why), **({'reach': round(far, 3)} if far > 1e-3 else {}))
    return out, infos, {
        'pieces': len({m.piece for m in done}), 'passes': len(done),
        'area': round(placer.chain.gain if placer.chain else 0.0, 3), 'left_m2': round(total, 3),
        'stays_m2': stays, 'moves': len(moves), 'at_end': len(done), 'strokes': built,
        'drives': DRIVES - kit.drives[0], 'failed': dict(sorted(placer.failed.items()))}


class InNooks:
    """What the path (poses, segments) leaves of lawn after all where only a way on arcs gets in and out again
    (nooks.py), complete's arguments: moves one after the other at the end of each section of it (at)."""

    def __init__(self, cfg: PlannerConfig, fp: Footprint, transit: TransitPlanner, drive_space, transit_space, lawn,
                 poses: List[Pose2D], segments: List[SegmentInfo], field=None) -> None:
        self.kit = Kit.of(cfg, fp, transit, drive_space, transit_space, DRIVES, field)
        self.rest = Rest.of(_reachable(cfg, _unmowed(cfg, lawn, poses, segments), drive_space), LEAST, self.kit.half)
        self.ways = Ways(self.kit)
        self.states = nooks.STATES
        self.stats = {'left_m2': round(self.rest.area(), 3), 'area': 0.0, 'moves': 0, 'passes': 0, 'states': 0}

    def after(self, ends: List[Pose2D]) -> List[int]:
        """Of the sections' ends those moves go on from: in each part of where the mower may drive the last one it
        gets away from."""
        out: Dict[Any, int] = {}
        for k in range(len(ends) - 1, -1, -1):
            part = nooks.part_of(self.kit, (ends[k].x, ends[k].y))
            if part is not None and part.bounds not in out and nooks.gets_away(self.kit, ends[k]):
                out[part.bounds] = k
        return list(out.values())

    def at(self, poses: List[Pose2D], segments: List[SegmentInfo],
           home: Optional[XY]) -> Tuple[List[Pose2D], List[SegmentInfo]]:
        """A section with the moves at its end (home: where the mower goes after it)."""
        moves, looked = nooks.nooks(self.kit, self.rest, (poses[-1].x, poses[-1].y), self.states)
        placer = Placer(self.kit, poses, segments, self.rest)
        placer.ways = self.ways
        placer.chained(moves, {}, home=home)
        chain, stats = placer.chain, self.stats
        self.states -= looked['states']
        for k, v in dict(looked, moves=len(moves), passes=len(chain.moves) if chain else 0).items():
            stats[k] = stats.get(k, 0) + v
        if chain is None:
            return poses, segments
        stats['area'] = round(stats['area'] + chain.gain, 3)
        return _spliced(poses, segments, chain, 'mop_up')


def leftovers(cfg: PlannerConfig, fp: Footprint, transit: TransitPlanner, space, mowed, start: XY,
              home: Optional[XY] = None, unfilled=None) -> Tuple[List[Pose2D], List[SegmentInfo], Dict[str, Any]]:
    """What a mow left of space.free (mowed: where the blade went, unfilled: not there either) as a path of its own:
    the moves one after the other, the nearest start first, the way there and home (to home) counted. (poses,
    segments, stats {left_m2, pieces, passes, area})."""
    kit = Kit.of(cfg, fp, transit, space.drive_space, space.transit_space, DRIVES)
    left = space.free.difference(mowed)
    if unfilled is not None:
        left = left.difference(unfilled)
    rest = Rest.of(_reachable(cfg, left, space.drive_space), LEAST_MOWED, kit.half)
    moves, why, _ = _moves(kit, rest)
    placer = Placer(kit, [], [], rest)
    placer.chained(moves, why, start, home)
    poses, infos = _spliced([], [], placer.chain, 'leftover', LANE) if placer.chain else ([], [])
    chain = placer.chain.moves if placer.chain else []
    return poses, infos, {'left_m2': round(_left(left, LEAST_MOWED), 3), 'pieces': len({m.piece for m in chain}),
                          'passes': len(chain), 'area': round(placer.chain.gain if placer.chain else 0.0, 3)}
