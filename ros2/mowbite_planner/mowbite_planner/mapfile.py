"""OpenMower's map.json (what the mower keeps and publishes on map/json) and its ROS parameters (params/json):
which area to plan, its obstacles, where else the mower may drive, and the settings that apply to it.

Settings are layered like OpenMower does it, the later ones win: the planner's own defaults, the mower's
global parameters (tool_width, outline_count, ...), the area's own properties (angle, outline_count, ...,
and a "planner" object with any MowBite Planner setting), then whatever a request asks for.
"""

import math
from dataclasses import dataclass, field
from typing import Any, Collection, Dict, List, Mapping, Optional, Sequence, Tuple, Union

from shapely.geometry import Polygon

from .geometry import QUAD_SEGS, clean_polygon, closed_polygon, shapeless
from .config import DRAWN_CENTRE, DRAWN_HARD, DRAWN_LOOP, LARGER, MAX_BLADE_OFFSET, PlannerConfig, PlanningError

XY = Tuple[float, float]
# a mowing area lies in another (is nested) with this share of it in there at least
NESTED_SHARE = 0.9
# what the planner reads of an area's properties that the robot or the app writes for it (contract.json)
MAP_FIELDS = ('recorded_body', 'drawn', 'drawn_edge')


@dataclass
class AreaJob:
    """Everything plan_coverage() needs for one area of a map."""

    area_id: str
    name: str
    boundary: List[XY]
    obstacles: List[List[XY]]  # the map's obstacles and the areas to mow around in this one
    mow_around: List[List[XY]]  # those areas to mow around alone (OpenMower sends its planner the obstacles)
    drivable: List[List[XY]]  # the other mowing areas, mowed when crossed
    nav: List[List[XY]]  # navigation areas and mowing areas not to mow: not for crossing while mowing
    # where the mower mustn't go on the way through the drivable areas: inactive mowing and navigation areas
    keep_out: List[List[XY]] = field(default_factory=list)
    # the other active mowing areas lying in this one (NESTED_SHARE of them at least): left out with nested_areas
    nested: List[List[XY]] = field(default_factory=list)
    # the active navigation areas: the mower drives there, the body may reach over the edge into one (not the path)
    navigation: List[List[XY]] = field(default_factory=list)
    # the active mowing areas not to mow (not to mow around): the body may reach over the edge into one too, the blade
    # stays off it, nothing goes over it on the way (mkay 31.10., Master: planner 2)
    unmowed: List[List[XY]] = field(default_factory=list)
    overrides: Dict[str, Any] = field(default_factory=dict)  # planner settings from the area's properties
    planner: Dict[str, Any] = field(default_factory=dict)  # MowBite's own of them: angle range, planner object
    dock: Optional[Tuple[float, float, float]] = None  # x, y, heading of the first docking station
    # what the plan's warnings say of the map besides: its obstacles in this area left out (fewer than 3 points)
    warnings: List[str] = field(default_factory=list)


def _points(outline: Any) -> List[XY]:
    """An outline, [{x, y}, ...] or [[x, y], ...]. ValueError if it isn't one."""
    if not isinstance(outline, (list, tuple)):
        raise ValueError('the outline is not a list of points')
    out = []
    for i, p in enumerate(outline):
        if isinstance(p, Mapping):
            p = p.get('x'), p.get('y')
        x, y = (_number(p[0]), _number(p[1])) if isinstance(p, (list, tuple)) and len(p) >= 2 else (None, None)
        if x is None or y is None:
            raise ValueError(f'point {i} of the outline has no x and y as finite numbers')
        out.append((x, y))
    return out


def _props(area: Mapping[str, Any]) -> Mapping[str, Any]:
    p = area.get('properties')
    return p if isinstance(p, Mapping) else {}


def _number(v: Any) -> Optional[float]:
    """A finite number as float, None for anything else: missing, NaN (OpenMower's 'automatic'), not a
    number."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    try:
        v = float(v)
    except OverflowError:  # an int too big for a float
        return None
    return v if math.isfinite(v) else None


def _areas(data: Any) -> List[Mapping[str, Any]]:
    """The map's areas, leaving out what isn't one."""
    areas = data.get('areas') if isinstance(data, Mapping) else None
    return [a for a in areas if isinstance(a, Mapping)] if isinstance(areas, list) else []


def mow_areas(data: Mapping[str, Any]) -> List[Mapping[str, Any]]:
    """The map's mowing areas in map order (OpenMower counts its area index in this list)."""
    return [a for a in _areas(data) if _props(a).get('type') == 'mow']


def find_area(data: Mapping[str, Any], which: Union[str, int]) -> Mapping[str, Any]:
    """A mowing area by id, by name, or by its index among the mowing areas."""
    areas = mow_areas(data)
    if isinstance(which, int) and not isinstance(which, bool):
        if 0 <= which < len(areas):
            return areas[which]
    else:
        for key in ('id', 'name'):
            for a in areas:
                if (a.get('id') if key == 'id' else _props(a).get('name')) == which:
                    return a
    names = ', '.join(str(_props(a).get('name') or a.get('id')) for a in areas) or 'none'
    raise PlanningError(f'no mowing area {which!r} in the map (there are: {names})')


def _outline(outline: Any, tolerance: float) -> Optional[List[XY]]:
    """An outline's points without a closing one (tolerance apart from the first), None if it's broken."""
    try:
        pts = _points(outline)
    except ValueError:
        return None
    if len(pts) > 1 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < tolerance:
        pts = pts[:-1]
    return pts


def _same(area: Mapping[str, Any], pts: List[XY], tolerance: float) -> bool:
    own = _outline(area.get('outline'), tolerance)
    return own is not None and len(own) == len(pts) and all(
        abs(a[0] - b[0]) <= tolerance and abs(a[1] - b[1]) <= tolerance for a, b in zip(own, pts))


def match_area(data: Mapping[str, Any], outline: Any, tolerance: float = 1e-3) -> Optional[int]:
    """The index among the mowing areas of the one with this outline (as OpenMower sends an area's outline
    to its planner, float32): the first that isn't set to inactive or not mowable, else the first. None if
    no area has it. Areas with a broken outline are left out."""
    pts = _outline(outline, tolerance)
    first = None
    for i, area in enumerate(mow_areas(data) if pts else []):
        if _same(area, pts, tolerance):
            if _props(area).get('active') is not False and _props(area).get('mowable') is not False:
                return i
            if first is None:
                first = i
    return first


def margins_for(data: Optional[Mapping[str, Any]], outlines: Any, tolerance: float = 1e-3) -> List[Optional[float]]:
    """The margin (m, its "margin" property, see PlannerConfig.obstacle_margin) of the map's obstacle or area with
    each of these outlines (as OpenMower sends an obstacle to its planner, float32), None where none has one or it's
    not 0..MAX_BLADE_OFFSET (one in cm doesn't stop the whole area)."""
    own = [(a, _number(_props(a).get('margin'))) for a in _areas(data)]
    own = [(a, m) for a, m in own if m is not None and 0.0 <= m <= MAX_BLADE_OFFSET]
    out: List[Optional[float]] = []
    for outline in outlines:
        pts = _outline(outline, tolerance) if own else None
        out.append(next((m for a, m in own if _same(a, pts, tolerance)), None) if pts else None)
    return out


def areas_for(data: Optional[Mapping[str, Any]], outlines: Any,
              tolerance: float = 1e-3) -> List[Optional[Mapping[str, Any]]]:
    """The map's area (any type) with each of these outlines (as OpenMower sends them to its planner, float32), None
    where none has it."""
    own = _areas(data)
    out: List[Optional[Mapping[str, Any]]] = []
    for outline in outlines:
        pts = _outline(outline, tolerance) if own else None
        out.append(next((a for a in own if _same(a, pts, tolerance)), None) if pts else None)
    return out


def recorded_body(area: Mapping[str, Any]) -> Optional[Tuple[XY, ...]]:
    """The corners of the body the area was recorded with (its properties' recorded_body: robot_width, robot_front,
    robot_rear, robot_outline [] the rectangle, see PlannerConfig.body_outline), None where it has none. ValueError
    where it's not one."""
    got = _props(area).get('recorded_body')
    if got is None:
        return None
    if not isinstance(got, Mapping):
        raise ValueError('recorded_body is no object')
    outline = got.get('robot_outline')
    if outline is not None and not isinstance(outline, (list, tuple)):
        raise ValueError(f'recorded_body: robot_outline must be [[x, y], ...], got {outline!r}')
    if outline:
        body = {'robot_outline': tuple(tuple(p) if isinstance(p, (list, tuple)) else p for p in outline)}
    else:
        body = {n: _number(got.get(n)) for n in ('robot_width', 'robot_front', 'robot_rear')}
        if None in body.values():
            raise ValueError('recorded_body: robot_width, robot_front and robot_rear must be numbers')
    try:
        cfg = PlannerConfig(**body)
        cfg.validate()
        return cfg.body_outline
    except (PlanningError, TypeError, ValueError) as e:
        raise ValueError(f'recorded_body: {e}') from None


def drawn(area: Mapping[str, Any], default: str = DRAWN_HARD) -> Optional[str]:
    """How plan_coverage's bodies have an area drawn or changed by hand, not driven (its properties' drawn true), else
    None. By its drawn_edge: centre DRAWN_CENTRE, none or anything else DRAWN_HARD. With default (the robot's
    drawn_edge_default, PlannerCore) centre (mkay 01.12., the Tron) the line of a mowing or navigation area without
    drawn_edge is the mower's centre line too, but one nothing goes over (inactive) or mowed around; DRAWN_LOOP
    for every centre line then. An obstacle then DRAWN_CENTRE without drawn_edge or with centre, like one recorded
    (mkay 02.12.: the line is always the mower's centre, hard as a choice), DRAWN_HARD with any other."""
    props = _props(area)
    if props.get('drawn') is not True:
        return None
    kind, edge = props.get('type'), props.get('drawn_edge')
    if default != DRAWN_CENTRE:
        return DRAWN_CENTRE if edge == DRAWN_CENTRE else DRAWN_HARD
    if edge is None and kind in ('mow', 'nav') and props.get('active') is not False and \
            not (props.get('mowable') is False and props.get('mow_around') is True):
        return DRAWN_LOOP
    if kind == 'obstacle':
        return DRAWN_CENTRE if edge in (None, DRAWN_CENTRE) else DRAWN_HARD
    return DRAWN_LOOP if edge == DRAWN_CENTRE else DRAWN_HARD


def bodies_for(data: Optional[Mapping[str, Any]], outlines: Any, drawn_default: str = DRAWN_HARD,
               tolerance: float = 1e-3) -> Tuple[Tuple[Any, Tuple[XY, ...]], ...]:
    """((outline, corners), ...): of these outlines (as OpenMower sends them to its planner, float32) those of an area
    of the map that was recorded with a body (recorded_body), the corners of that body (plan_coverage's bodies); of
    one drawn, what drawn says with drawn_default, whatever body it has. One that's unreadable counts as none
    (body_hints tells of it)."""
    own = []
    for a in _areas(data):
        corners = drawn(a, drawn_default)
        try:
            corners = corners or recorded_body(a)
        except ValueError:
            continue
        if corners is not None:
            own.append((a, corners))
    out = []
    for outline in outlines if own else ():
        pts = _outline(outline, tolerance)
        corners = next((c for a, c in own if _same(a, pts, tolerance)), None) if pts else None
        if corners is not None:
            out.append((outline, corners))
    return tuple(out)


def body_known(bodies: Sequence[Tuple[Any, Any]], outline: Any) -> bool:
    """Whether bodies (bodies_for's) has the body this outline was recorded with (not where it was drawn)."""
    pts = [(float(p[0]), float(p[1])) for p in outline]
    return any([(float(p[0]), float(p[1])) for p in ring] == pts for ring, c in bodies if not isinstance(c, str))


def body_hints(data: Optional[Mapping[str, Any]], outlines: Any, corners: Optional[Sequence[XY]],
               missing: bool = False, tolerance: float = 1e-3) -> Dict[str, str]:
    """{area id: why} of the map's areas with one of these outlines (a plan's) where the body planning (corners, None:
    none checked) gets a hint: larger (its outline not in the one recorded with grown by LARGER), unreadable
    (recorded_body no body), missing (none recorded, only where missing: MowBite OS); none for one drawn (drawn)."""
    if corners is None:
        return {}
    body = Polygon(corners)
    shapes = [pts for pts in (_outline(o, tolerance) for o in outlines) if pts]
    out = {}
    for a in _areas(data):
        if not any(_same(a, pts, tolerance) for pts in shapes) or drawn(a):
            continue
        try:
            recorded = recorded_body(a)
        except ValueError:
            out[str(a.get('id'))] = 'unreadable'
            continue
        if recorded is None:
            if missing:
                out[str(a.get('id'))] = 'missing'
        elif not body.within(Polygon(recorded).buffer(LARGER, QUAD_SEGS)):
            out[str(a.get('id'))] = 'larger'
    return out


def body_warnings(hints: Mapping[str, str]) -> List[str]:
    """A plan's warnings of body_hints' larger and unreadable."""
    out = []
    for why, text in (('larger', 'recorded with a smaller body than this one, record again for the exact edge'),
                      ('unreadable', 'recorded_body unreadable, planned with this body')):
        ids = sorted(i for i, w in hints.items() if w == why)
        if ids:
            out.append(f'{"area" if len(ids) == 1 else "areas"} {", ".join(ids)}: {text}')
    return out


def body_told(data: Optional[Mapping[str, Any]], outlines: Any, cfg: Optional[PlannerConfig]) -> List[str]:
    """body_warnings of a plan of these outlines with cfg (its config)."""
    return body_warnings(body_hints(data, outlines, cfg.body_outline if cfg is not None and cfg.body else None))


def wide_spacing(params: Optional[Mapping[str, Any]], cfg: PlannerConfig) -> str:
    """What to tell where OpenMower's lane spacing (tool_width of params) is wider than cfg's blade and the lanes go by
    it (lane_spacing_mode fixed, no overlap): they're a blade apart. '': nothing."""
    params = params if isinstance(params, Mapping) else {}
    spacing = _number(params.get('/mower_logic/tool_width', params.get('tool_width')))
    if spacing is None or cfg.lane_spacing_mode != 'fixed' or cfg.overlap > 0.0 or spacing <= cfg.mower_width + 1e-9:
        return ''
    return (f"OpenMower's lane spacing (tool_width {spacing:.2f} m) is wider than the blade (mower_width "
            f'{cfg.mower_width:.2f} m): the lanes are a blade apart, wider would leave strips')


def openmower_settings(params: Optional[Mapping[str, Any]], mower_width: float) -> Dict[str, Any]:
    """The planner settings the mower's global ROS parameters (keys like /mower_logic/tool_width) stand for.

    OpenMower's tool_width is the lane spacing, not the blade: with the blade's mower_width the overlap
    follows from it, none where it's wider than the blade (the lanes a blade apart then, wide_spacing says so: the
    blade is never taken for wider than it is, what it leaves would count as mowed). mow_angle_offset (degrees,
    brought into -180..180 like OpenMower does) turns the lanes, with mow_angle_offset_is_absolute it is the angle
    itself. The increment OpenMower adds after every finished job is its own state, not in here."""
    params = params if isinstance(params, Mapping) else {}

    def get(key: str) -> Any:
        return params.get('/mower_logic/' + key, params.get(key))

    out: Dict[str, Any] = {}
    spacing = _number(get('tool_width'))
    if spacing is not None and spacing > 0:
        out['mower_width'] = mower_width
        out['overlap'] = max(0.0, 1.0 - spacing / mower_width)
    count = _number(get('outline_count'))
    if count is not None and count >= 0:
        out['perimeter_passes'] = int(count)
    overlap_count = _number(get('outline_overlap_count'))
    if overlap_count is not None and overlap_count >= 0:
        out['lane_overlap_passes'] = int(overlap_count)
    offset = _number(get('outline_offset'))
    if offset is not None:
        out['perimeter_offset'] = offset
    angle_offset = _number(get('mow_angle_offset'))
    if angle_offset is not None:
        # into -180..180 like MowingBehavior::plan_area, the same arithmetic gives the same angle to the last bit
        angle_offset = math.fmod(angle_offset + 180, 360)
        angle_offset = (angle_offset + 360 if angle_offset < 0 else angle_offset) - 180
        if get('mow_angle_offset_is_absolute') is True:
            out['angle'] = math.radians(angle_offset)
        else:
            out['angle_offset'] = math.radians(angle_offset)
    return out


def area_settings(area: Mapping[str, Any], openmower: bool = True) -> Dict[str, Any]:
    """The planner settings an area's properties stand for, like OpenMower reads them (angle in rad, NaN or
    missing = automatic, -1 or missing = the global value), plus MowBite's angle_min/angle_max and a
    "planner" object with any setting of the MowBite Planner by its name. An angle_strategy there without
    an angle works the angle out. openmower=False: only MowBite's, the ones OpenMower doesn't know."""
    p = _props(area)
    if not openmower:
        p = {k: v for k, v in p.items() if k in ('angle_min', 'angle_max', 'planner')}
    out: Dict[str, Any] = {}
    angle = _number(p.get('angle'))
    if angle is not None:
        out['angle'] = angle
    for prop, name in (('outline_count', 'perimeter_passes'), ('outline_overlap_count', 'lane_overlap_passes')):
        v = _number(p.get(prop))
        if v is not None and v >= 0:
            out[name] = int(v)
    offset = _number(p.get('outline_offset'))
    if offset is not None:
        out['perimeter_offset'] = offset
    lo, hi = _number(p.get('angle_min')), _number(p.get('angle_max'))
    if lo is not None and hi is not None:
        out['angle_min'], out['angle_max'] = lo, hi
    extra = p.get('planner') or {}
    if not isinstance(extra, Mapping):
        raise PlanningError('planner must be an object of planner settings')
    out.update(extra)
    if 'angle_strategy' in extra and 'angle' not in extra:
        out['angle'] = None  # the strategy works it out, not the area's angle
    return out


def _dock(data: Mapping[str, Any]) -> Optional[Tuple[float, float, float]]:
    """x, y and heading of the first docking station with a position."""
    stations = data.get('docking_stations')
    for d in stations if isinstance(stations, list) else []:
        pos = d.get('position') if isinstance(d, Mapping) else None
        if isinstance(pos, Mapping):
            x, y, heading = _number(pos.get('x')), _number(pos.get('y')), _number(d.get('heading') or 0.0)
            if None not in (x, y, heading):
                return x, y, heading
    return None


def area_job(data: Mapping[str, Any], which: Union[str, int],
             properties: Optional[Mapping[str, Any]] = None) -> AreaJob:
    """What to plan for one mowing area of a map (by id, name or index, see find_area). properties replace
    the area's own (a request's angle, outline_count, ... like in OpenMower's mowing.plan).

    obstacles: every active obstacle of the map (the planner leaves out what's outside the area), and the
    mowing areas set to not mowable with mow_around that lie in this one (MowBite's mow_around: mowed
    around, not across), these also in mow_around. drivable: the other active mowing areas, for getting
    from one part of this area to another. Not the navigation areas and the mowing areas not to mow (nav):
    OpenMower mows a path from start to end, a part only reachable over them is a section of its own. keep_out:
    the inactive mowing and navigation areas, nothing goes over them on the way (an inactive obstacle is gone, the
    mower may go there). nested: the other active mowing areas lying in this one, which it leaves out with
    nested_areas (see NESTED_SHARE). navigation: the active navigation areas, the body may reach over the edge into
    one (plan_coverage's reach_over). unmowed: the active mowing areas not to mow (but those to mow around), the body
    may reach over into one as well, the blade stays off it (plan_coverage's unmowed).
    Other areas with a broken outline are left out, a broken area to plan is a PlanningError, and so is a broken
    one that keeps the mower or the blade off somewhere (an active obstacle, an inactive area, one not to mow).
    warnings: the active obstacles in the area with fewer than 3 points, left out (plan_coverage tells of those all
    on one line itself)."""
    found = find_area(data, which)
    area = dict(found, properties=dict(_props(found), **properties)) if properties else found
    try:
        boundary = _points(area.get('outline'))
        if len(boundary) < 3:
            raise ValueError('the outline has fewer than 3 points')
        overrides = area_settings(area)
        # (but lane_spacing_min and lane_spacing_max: they go by the blade's width, checked with the plan's settings)
        PlannerConfig().with_overrides({n: v for n, v in overrides.items()
                                        if n not in ('lane_spacing_min', 'lane_spacing_max')}).validate()
        own = area_settings(area, openmower=False)
    except ValueError as e:  # PlanningError too
        raise PlanningError(f'area {area.get("id")!r}: {e}') from None
    shape = clean_polygon(boundary)
    obstacles, mow_around, drivable, nav, keep_out, nested, navigation, unmowed = [], [], [], [], [], [], [], []
    short = []
    for other in _areas(data):
        p = _props(other)
        if other is found:
            continue
        kind = p.get('type')
        try:
            pts = _points(other.get('outline'))
        except ValueError as e:
            # (one that keeps the mower or the blade off somewhere: no plan rather than one across it)
            if kind == 'obstacle' and p.get('active') is not False or kind in ('mow', 'nav') and \
                    p.get('active') is False or kind == 'mow' and p.get('mowable') is False:
                raise PlanningError(f'area {other.get("id")!r}: {e}') from None
            continue
        if len(pts) < 3:
            if kind == 'obstacle' and p.get('active') is not False:
                short.append(pts)
            continue
        # (one that covers this whole area doesn't count, like one to mow around: it's the area set otherwise)
        if p.get('active') is False:
            if kind in ('mow', 'nav') and not closed_polygon(pts).buffer(1e-6).contains(shape):
                keep_out.append(pts)
            continue
        if kind == 'mow' and p.get('mowable') is False and p.get('mow_around') is not True and \
                not closed_polygon(pts).buffer(1e-6).contains(shape):
            unmowed.append(pts)
        if kind == 'obstacle':
            obstacles.append(pts)
        elif kind == 'mow' and p.get('mowable') is not False:
            drivable.append(pts)
            inner = clean_polygon(pts)
            # in it, not next to it with an edge in common, and smaller (two areas the same aren't in each other)
            if not inner.is_empty and inner.area < shape.area and \
                    inner.intersection(shape).area >= NESTED_SHARE * inner.area:
                nested.append(pts)
        elif kind == 'mow' and p.get('mow_around') is True:
            # one that covers this whole area doesn't count, the area is what's left of it
            if not closed_polygon(pts).buffer(1e-6).contains(shape):
                obstacles.append(pts)
                mow_around.append(pts)
        elif kind in ('nav', 'mow'):
            nav.append(pts)
            if kind == 'nav':
                navigation.append(pts)
    return AreaJob(area_id=str(area.get('id')), name=str(_props(area).get('name') or area.get('id')),
                   boundary=boundary, obstacles=obstacles, mow_around=mow_around, drivable=drivable, nav=nav,
                   overrides=overrides, planner=own, dock=_dock(data), keep_out=keep_out, nested=nested,
                   navigation=navigation, unmowed=unmowed, warnings=shapeless(short, shape, 'obstacles of the map'))


def openmower_angle(boundary: List[XY]) -> float:
    """OpenMower's lane angle for an area without one: towards the first point more than 2 m from the first."""
    for x, y in boundary[1:]:
        if math.hypot(x - boundary[0][0], y - boundary[0][1]) > 2.0:
            return math.atan2(y - boundary[0][1], x - boundary[0][0])
    return 0.0


def settings_for(base: PlannerConfig, params: Optional[Mapping[str, Any]], job: Optional[AreaJob],
                 request: Optional[Mapping[str, Any]] = None, own_angle: bool = False,
                 own: Collection[str] = ()) -> PlannerConfig:
    """The planner settings for a job like the ROS 1 node gets them: base < the mower's parameters < the
    area < the request. The lanes go the way mower_logic asks for: the area's angle (without one OpenMower's
    own, see openmower_angle) plus mow_angle_offset, with mow_angle_offset_is_absolute the offset alone.
    Not when the area's planner object has an angle or angle_strategy, nor when base has one (own_angle:
    angle or angle_strategy in the settings for all areas) and the area has no angle of its own. own: settings of
    base that beat the mower's parameters (lane spacing as overlap, loops, offset set for the planner)."""
    mower = {n: v for n, v in openmower_settings(params, base.mower_width).items()
             if n not in own and not (n == 'mower_width' and 'overlap' in own)}
    overrides: Dict[str, Any] = {}
    if job is not None:
        absolute, offset = mower.pop('angle', None), mower.pop('angle_offset', 0.0)
        overrides = dict(job.overrides)
        if 'angle' not in job.planner:
            area = overrides.pop('angle', None)
            if area is not None or not own_angle:
                angle = openmower_angle(job.boundary) if area is None else area
                overrides['angle'] = absolute if absolute is not None else angle + offset
    cfg = base.with_overrides(mower).with_overrides(overrides)
    if request:
        cfg = cfg.with_overrides(request)
    if cfg.lane_spacing_mode == 'auto':  # the blade, not widened to the mower's lane spacing (the area's or the
        # request's where they have one)
        width = (request or {}).get('mower_width', overrides.get('mower_width', base.mower_width))
        cfg = cfg.with_overrides({'mower_width': width})
    cfg.validate()
    return cfg
