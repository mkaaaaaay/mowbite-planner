"""The completion stage's rounds on the plan picked (complete.py: mop_up's moves over what it leaves, then into the
nooks), and the plan as it's handed out (handover.py) after each."""

import dataclasses
import time
import types
from typing import Any, List, Optional, Sequence, Tuple

from .bodyfit import _lanes_field, _turn_at
from .complete import InNooks, complete
from .config import _BODY_SPACE, XY, CoveragePlan, PlannerConfig, SegmentInfo
from .footprint import Blade, Footprint
from .geometry import QUAD_SEGS, polygonal
from .handover import _blade_on, _compact, _lengths, _ring_ways
from .mathutil import Pose2D
from .sweep import plan_footprint
from .transit import TransitPlanner


def _point(p: Optional[Sequence[float]]) -> Optional[XY]:
    return (float(p[0]), float(p[1])) if p is not None and len(p) >= 2 else None


def fill_field(cfg: PlannerConfig, lane_region) -> Optional[Any]:
    """skip_lanes: where the lanes would mow (lane_region, the blade round it), left to them: mop_up and what a mow
    left only outside it. None: the lanes are mowed, or there's no room for any."""
    if not cfg.skip_lanes or lane_region is None or lane_region.is_empty:
        return None
    return lane_region.buffer(0.5 * cfg.mower_width, QUAD_SEGS)


def _completed(area, plan: CoveragePlan) -> CoveragePlan:
    """mop_up on the plan picked: what it leaves of the lawn as drawn mowed where that's worth it (complete.py),
    with skip_lanes outside the lanes' field (fill_field)."""
    cfg = plan.config
    if not cfg.mop_up or plan.body_space is None or not plan.poses:
        return plan
    area.progress.at('mop_up', area.progress.of - 2)
    t0 = time.perf_counter()
    fp = _footprint(plan)
    poses, segments, done = complete(cfg, fp, *_to_complete(area, plan))
    poses, segments = _turn_at(types.SimpleNamespace(body=fp.poses_fit), poses, segments)
    took = time.perf_counter() - t0
    stats = dict(plan.stats, mop_up=done, planning_time=plan.stats['planning_time'] + took,
                 timings=dict(plan.stats['timings'], mop_up=round(took, 4)), **_lengths(poses, segments))
    return dataclasses.replace(plan, poses=poses, segments=segments, stats=stats, section_starts=[
        s.start for i, s in enumerate(segments) if i == 0 or s.section != segments[i - 1].section])


def _to_complete(area, plan: CoveragePlan) -> tuple:
    """The completion stage's arguments for plan (complete.complete, InNooks), after its config and footprint."""
    cfg = plan.config
    edges = dict(edge_distance=cfg.transit_edge_distance, edge_cost=cfg.transit_edge_cost)
    transit = TransitPlanner(plan.transit_space, cfg.transit_clearance, **edges)
    lawn = area.lawn()
    unfilled = fill_field(cfg, plan.lane_region)
    if unfilled is not None:
        lawn = polygonal(lawn.difference(unfilled))
    field = polygonal(_lanes_field(plan.cells, 2.0 * cfg.turn_radius, 0.5 * cfg.lane_spacing).intersection(
        plan.remaining)) if cfg.headland_turns and plan.cells else None
    return transit, plan.robot_space, plan.transit_space, lawn, plan.poses, plan.segments, field, _point(area.end)


def _in_nooks(area, plan: CoveragePlan) -> CoveragePlan:
    """mop_up's second round on the plan picked, as handed out: into the nooks it leaves (complete.InNooks), at the end
    of a section in each part of the lawn (InNooks.after); what comes before in it as it was."""
    cfg = plan.config
    if not cfg.mop_up or plan.body_space is None or not plan.poses:
        return plan
    t0 = time.perf_counter()
    fp = _footprint(plan)
    *args, home = _to_complete(area, plan)
    stage = InNooks(cfg, fp, *args)
    firsts = [k for k, s in enumerate(plan.segments) if k == 0 or s.section != plan.segments[k - 1].section]
    sections = [plan.segments[a:b] for a, b in zip(firsts, firsts[1:] + [len(plan.segments)])]
    after = stage.after([plan.poses[s[-1].end] for s in sections])
    poses, segments, starts = [], [], []
    for k, section in enumerate(sections):
        lo, new = section[0].start, None
        if k in after:
            new = _with_nooks(area, plan, fp, stage, section,
                              _xy(plan.poses[sections[k + 1][0].start]) if k + 1 < len(sections) else home)
        way, segs = new or (plan.poses[lo:section[-1].end + 1], _shifted(section, -lo))
        starts.append(len(poses))
        segments += _shifted(segs, len(poses))
        poses += way
    took = time.perf_counter() - t0
    stats = dict(plan.stats, nooks=stage.stats, planning_time=plan.stats['planning_time'] + took,
                 timings=dict(plan.stats['timings'], nooks=round(took, 4)), **_lengths(poses, segments))
    return dataclasses.replace(plan, poses=poses, segments=segments, stats=stats, section_starts=starts)


def _with_nooks(area, plan: CoveragePlan, fp: Footprint, stage: InNooks, section: List[SegmentInfo],
                home: Optional[XY]) -> Optional[Tuple[List[Pose2D], List[SegmentInfo]]]:
    """The section with the moves into the nooks at its end, handed out like the rest, None without any."""
    first, n = section[0].start, len(section)
    old = plan.poses[first:section[-1].end + 1]
    poses, segments = stage.at(old, _shifted(section, -first), home)
    if len(segments) == n:
        return None
    # (the last of what was there once more: it may end turning round for them)
    lo = segments[n - 1].start
    way, segs = _turn_at(types.SimpleNamespace(body=fp.poses_fit), poses[lo:], _shifted(segments[n - 1:], -lo))
    new = _final(area, dataclasses.replace(plan, poses=way, segments=segs))
    return old[:lo] + new.poses, _shifted(section[:n - 1], -first) + _shifted(new.segments, lo)


def _shifted(segments: Sequence[SegmentInfo], by: int) -> List[SegmentInfo]:
    return [dataclasses.replace(s, start=s.start + by, end=s.end + by) for s in segments]


def _xy(p: Pose2D) -> XY:
    return p.x, p.y


def _final(area, plan: CoveragePlan) -> CoveragePlan:
    """The plan as it's handed out: the drives between pieces of loops of their kind, the blade on along them where it
    stays on the lawn, the poses compacted (handover)."""
    area.progress.at('route', area.progress.of - 1)
    lawn = area.lawn()
    return _compact(_blade_on(_ring_ways(plan, lawn), lawn))


def _footprint(plan: CoveragePlan) -> Optional[Footprint]:
    """The plan's Footprint: the one it was planned with where this thread has it (its turns worked out already). None
    without the body."""
    cfg = plan.config
    if cfg is None or not cfg.body or plan.body_space is None:
        return None
    found = getattr(_BODY_SPACE, 'last', None)
    blade = Blade.of(plan.unmowed, cfg)
    return found[2] if found is not None and found[2].spin_margin == cfg.spin_margin and \
        found[2].corners == tuple(cfg.body_outline) and found[1].wkb == plan.body_space.wkb and \
        (found[2].blade and found[2].blade.key) == (blade and blade.key) else plan_footprint(plan)
