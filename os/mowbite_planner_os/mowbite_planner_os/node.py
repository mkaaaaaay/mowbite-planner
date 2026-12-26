"""The MowBite Planner on MowBite OS: mowbite_planner's ROS 2 node (MowbitePlannerNode, see its top) as MowBite OS'
robot, the node mowbite_planner (executable mowbite_planner_os_node).

  - rpc and use_map on by default. The planner.* methods over mowbite_bridge: registered on bridge/rpc/methods
    (RpcMethods, node_id mowbite_planner, reliable and transient local, depth 50; an empty list when the node ends),
    asked on bridge/rpc/request (RpcRequest, params JSON text), answered on bridge/rpc/response (RpcResponse, result
    JSON text) or bridge/rpc/error (RpcError; its data {"code": the word} where the planner's no has one, as
    ~/plan_coverage's code says it: BODY_OUT, NO_PLAN, NOT_READY, START_UNREACHABLE; "why" beside it for some,
    config.WHYS); reliable, volatile, depth 100. A
    method of no node here is another node's: not answered (the bridge answers it).
  - the map of mowbite_map: map/json (OpenMower's JSON, latched). planner.plan, ~/plan_coverage with the map and
    planning ahead only while map/status says MATCH (the map fits the GNSS datum), else an error with its reason (a
    preview whatever it says: never driven); on MATCH again the areas are planned ahead. planner.area.set writes the
    map with map/replace, expected_sha256 the digest of the map/json text it changed, and waits for the map/json that
    follows; mowbite_map's no comes back with its code (-32001: the map changed meanwhile, nothing written).
    ~/plan_coverage with the map plans areas of it only:
    an outline of no area (to 1 mm) is refused with BAD_REQUEST (mowbite_logic asks by an area's outline; planned
    without the map's areas to keep out of, margins and dock it'd be another plan), without a map as ever; an area set
    inactive or not mowable with NO_PLAN ("area <id>: inactive", "... not mowable"; a preview planned). Its plans are
    kept till the job ends (JOB_COMPLETE, JOB_RESET on bridge/publish).
  - an area's recorded_body (the body it was recorded with, see mowbite_planner's mapfile.recorded_body): the plans and
    the ways (~/plan_transit, arrives) take where the body was while recording from that one, a ring of a request
    found in the map by its outline. planner.plan's body_hints: missing for the areas recorded without one too.
    recorded_loop (off by default) may be set for every area not drawn, one without recorded_body taken as recorded
    with this mower; a drawn one is planned without it, not said in the warnings, unless its line is this mower's
    centre line by drawn_edge_default centre (then the loop goes along it). Where no way gets to all of the plan with it
    (arrives) an area is planned without it too, said there.
  - drawn_edge_default (hard): how the line of a drawn area or obstacle without drawn_edge counts, hard: its real
    edge, as on OpenMower; centre (the Tron's, mkay 01.12./02.12.): this mower's centre line, on mowing and navigation
    areas the recorded loop along it too, an obstacle as one recorded (mapfile.drawn: hard with any other drawn_edge;
    areas inactive or mowed around too). For the plans and the ways (both roles need the same). Turning away at a start
    and driving on (~/plan_transit) never take the body past the line of a drawn area, either way. Read once at the start, not in a request's overrides, not a setting;
    planner.settings says it as drawn_edge_default. Anything else: hard, said.
  - mowbite_logic's events (STATE, JOB_COMPLETE, JOB_RESET) from bridge/publish (events/json): angle_increment,
    perimeter_direction random, finished_mows, the finished mow's planner.drive and timing. The planning's progress
    (mowbite/planner/progress) out on bridge/publish, as api/planner.schema.json says (the planner's part of MowBite OS'
    interface, installed to share/mowbite_planner_os/api, mowbite_api reads it).
  - mowbite_follower's speed_fast, speed_slow and max_angular from bridge/params: how long mowing takes.
  - the body and the blade from robot.geometry: /mowbite_geometry on bridge/params (robot_width, robot_front,
    robot_rear, robot_outline, [] none: the rectangle, mower_width, blade_ahead, blade_offset; version counts up with
    every change).
    Not settable here (planner.settings says from where), the node's parameters, the stored ones, an area's and a
    request's own don't count; a new version: plans with the values before not taken (they're in the plans' keys), the
    areas planned ahead again. None yet, or ones the settings don't go with: nothing planned (planner.plan,
    ~/plan_coverage, ~/plan_transit say why), never without the body.
  - not here: the slic3r planner, leftovers_auto (MowBite OS' schedule starts the mower), the house computer,
    blade_over_navigation (always off: the blade stays off the navigation areas whatever the node's parameter, the
    stored settings, an area's and a request's own say). planner.settings says why.
  - back_up_with_plan (false): the robot backs up where a plan's poses face against the way (MowBite OS from M8):
    back_out planned (on by default); false: ignored (planner.settings says why, the plans say nothing where it isn't
    set; dead ends as starts.reached_starts has them). drive slope and reverse stay forwards either way
    (their own step: the sections are got to on the plan as driven forwards).
  - drive_strip (false, read at the start; interface 7): an area with drive strip (its planner property) planned as
    mowbite_planner's strip.py has it, whatever back_up_with_plan says: tracks along it, each mowed forwards and backed
    out with the blade off (SEGMENT_TRANSIT, segment_reverse), backing up ending inside the area; arrives says which end
    it gets to. False: refused, NO_PLAN, the message "area <id>: drive strip: ..." (no word of its own);
    planner.settings says it as drive's refused. The request's override mow_reverse (contract.json
    plan_coverage_overrides): every second track mowed backing up; plans ahead and previews never.
  - ~/plan_transit (mowbite_planner_os_interfaces/PlanTransit, transit_route.py): a drive from one pose to another
    through the drivable areas, with the planner.* settings and the strictest margins (edge, obstacle, spin, body
    tolerance) and edges of the map's areas it may go through, each with its own settings over them (a drivable area
    of none: the strictest of all of them, said; TRANSIT_STRICT), ~/cut_plan's ways too. A plan's sections start only where it gets to them facing their heading (arrives, see
    mowbite_planner.starts): the first from ARRIVE_FROM m behind, beside and ahead of it, nearer where the lawn is
    small, the others from where the section before ends, as mowbite_logic drives there (every active mowing and
    navigation area, ARRIVE_OUTSIDE outside at the ends; a goal outside: that stretch checked with the body in the
    plan's body space). A section ends where the robot gets away again driving forwards (to the next one, or to the
    closest place the body turns whatever way, facing any way there), earlier where it ends in a dead end, left out
    where nothing of it does (back_out: backing up out of it).
    With a ~/plan_coverage request's start (use_start_pose: where mowbite_logic undocks to) the first section from
    there the way mowbite_logic asks for (max_outside ARRIVE_OUTSIDE); none got to from there: refused with
    START_UNREACHABLE first (mowbite_planner.starts, the message "area <id>: start unreachable: ...").
    ~/plan_transit in a callback group of its own on a MultiThreadedExecutor: answered while a ~/plan_coverage waits for
    its plan. ~/plan_coverage and ~/plan_from_parameters in one of theirs: while one waits for its plan (in the core's
    worker, like a plan ahead) the other callbacks go on (RPCs, the map, events, map/replace's answer).
    ~/plan_transit plans in a thread of its own, the node's one for all its requests whichever of the executor's takes
    them (what a transit keeps of the map for the next one, transit_route._ROOM, is its thread's: made once for a map),
    on geometries of its own (space._body_space: the kept ones as WKB, each thread its own; mowbite_planner's GEOS
    rule).
    Without a way its code says why as a word (transit_route.CODES, see the .srv; the message is to show): NOT_READY
    without the body, BAD_REQUEST, START_OUTSIDE, GOAL_OUTSIDE, NO_WAY, INTERNAL, and SEARCH_LIMIT once
    transit_search_limit s (6.0; 0: none) have passed since it took the request: looked at in the search itself, at
    every check of the body, never from outside. The ways arrives plans for a ~/plan_coverage have no such limit (the
    same plan on any computer). temporary_obstacles (interface 3): seen by the robot, for that request only, hard lines
    with no margin of their own, taken off the room kept for the map (transit_route.temporary_polygons);
    temporary_passing (interface 4): stopped right ahead of one, turned away with the body out of these. drive_on
    (interface 5): the poses to mow next, where no way leaves the start driven on along them first, drive_on_length m.
  - ~/cut_plan (CutPlan, interface 3; not with role transit): a plan cut by temporary obstacles, the pieces the robot
    goes on with and a way checked to each one after poses left out (transit_route.cut_plan), in ~/plan_transit's group
    and thread, all its ways together within transit_search_limit, CUT_LIMIT s at most, from when it took the request
    (SEARCH_LIMIT then, nothing of the cut).
  - every plan checked once more before it's kept or given out (checked: ~/plan_coverage with and without the map,
    planner.plan, what a mow left): the body's check of the tests (report.rules: sweep.body_out with the plan's
    Footprint, the blade aside). Where the body sticks out the plan is refused, ~/plan_coverage's code BODY_OUT, the
    message telling where (a pose of every place, what it's part of); never given out, not kept as a plan (the no
    is, as any other).
  - planner.calib.evaluate {path} or {paths: [...]} (with calib_root, MowBite OS' data_dir/calibration): the
    calibration of the recording at path (absolute, under calib_root, else -32602), or of the recordings at paths
    together (one mower's, calib.MAX_RECORDINGS at most, else -32602; those since its settings last changed, see
    mowbite_planner.calib), evaluated in a process of its own, CALIB_TIMEOUT s a recording at most: the whole
    mowbite-calib/1 object (mowbite_planner.calib); no recording there, one it can't read (one without its end line
    too: its writer ended before it) or a timeout: -32603. limits (optional) {imu_roll: [min, max], imu_pitch: [min,
    max]}, rad: what these may be (absolute, not about the old value) in place of calib.VALUES', each on its own, other
    names not looked at, no such pair: -32602. On a thread of its own, the other methods go on. Without calib_root not
    offered.
  - role (planner): transit, a second instance for ~/plan_transit only (MowBite OS' heading home, masterplan 40 V2):
      - a name of its own (the launch's, not mowbite_planner: refused), its own log; one transit at a time, workers 0
      - not there: ~/plan_coverage, ~/plan_from_parameters, ~/coverage_path, the planner.* methods, bridge/rpc/*
      - nothing sent: no bridge/publish (no progress), no map/replace; no events read (finished mows), no calibration
      - nothing planned ahead, no plans kept, no leftovers; map/json, map/status and bridge/params (the body) as above
      - data_dir: nothing written, only the planner's planner/mowbite_planner_settings.json read (again once it changes)
      - the planner's counters stay its own: angle steps, timing, plans kept, maps before (data_dir/planner), leftovers
"""

import hashlib
import json
import math
import os
import threading
import time
from typing import List, Optional, Tuple

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from shapely.geometry import Point
from shapely.ops import nearest_points
from std_msgs.msg import String

from mowbite_msgs.msg import MapStatus, MqttPublish, RpcError, RpcMethods, RpcRequest, RpcResponse
from mowbite_msgs.srv import ReplaceMap
from mowbite_planner import core
from mowbite_planner import node as base
from mowbite_planner.config import (DRAWN_CENTRE, DRAWN_HARD, INTERNAL, MAX_BLADE_OFFSET, RETIRED, CoveragePlan,
                                    PlannerConfig, PlanningError)
from mowbite_planner.footprint import Footprint
from mowbite_planner.geometry import polygons
from mowbite_planner.mapfile import _areas, _number, _props, area_settings, areas_for, bodies_for, margins_for
from mowbite_planner.mathutil import Pose2D, quaternion_to_yaw
from mowbite_planner.progress import Stopped, stoppable
from mowbite_planner.space import build_space, margins_of
from mowbite_planner.starts import _Spent
from mowbite_planner.sweep import body_out, plan_footprint, recorded_footprint
from mowbite_planner_os_interfaces.srv import CutPlan, PlanTransit

from .transit_route import CODES, CUT_CODES, MAX_OUTSIDE, centre_space, cut_plan, plan_transit

# the node's name at mowbite_bridge, s the empty list of methods may take to be delivered as the node ends,
# mowbite_logic's events
NODE_ID = 'mowbite_planner'
END_ACK = 1.0
EVENTS_TOPIC = 'events/json'
# s planner.area.set waits for mowbite_map to be there and to answer map/replace, then for its new map/json
MAP_FIND = 5.0
MAP_WAIT = 60.0
MAP_SETTLE = 5.0
# MapStatus.datum_state by its value
DATUM_STATES = ('UNKNOWN', 'EMPTY', 'MATCH', 'MISMATCH', 'UNBOUND')
# planner.calib.evaluate: s an evaluation may take a recording (MowBite OS waits 120 s each), recordings at most
# (mowbite_planner.calib.MAX_RECORDINGS: not imported, it takes numpy into the node)
CALIB_TIMEOUT = 120.0
MAX_RECORDINGS = 4
# arrives: m from a plan's first section's start the ways to it start (behind it, beside it, ahead of it; where none is
# that far in the lawn, halved till ARRIVE_NEAREST), at least half that far from it and ARRIVE_APART m from each other;
# m the ways to every section may start and end outside (mowbite_logic's transit_max_outside); ways
# planned at most for a plan (a number, not a time: the same plan on any computer), the sections after that left out
# (untried)
ARRIVE_FROM = 2.0
ARRIVE_NEAREST = 0.5
ARRIVE_APART = 0.3
ARRIVE_OUTSIDE = 0.3
ARRIVE_WAYS = 40
# the speeds of mowbite_follower (bridge/params) the time a plan takes is worked out with (core.FTC_PARAMS')
FOLLOWER = '/mowbite_follower'
# robot.geometry's entry of bridge/params, the settings it gives (the body and the blade), where they come from
GEOMETRY = '/mowbite_geometry'
GEOMETRY_KEYS = ('robot_width', 'robot_front', 'robot_rear', 'robot_outline', 'mower_width', 'blade_ahead',
                 'blade_offset')
FROM_GEOMETRY = 'robot.geometry (/mowbite_geometry)'
# the executor's threads: the node's callbacks, ~/plan_coverage's and ~/plan_transit's
THREADS = 3
# role: the planner, or a second instance only for ~/plan_transit (see the top); the planner's settings under data_dir
ROLES = ('planner', 'transit')
TRANSIT = 'transit'
# the settings of a transit an area may have its own of: the strictest (the largest) of the areas it goes through
# (strictest; Review 19, Master 24.11.), edges hard where one has them
TRANSIT_STRICT = ('edge_margin', 'obstacle_margin', 'spin_margin', 'body_tolerance')
SETTINGS_FILE = os.path.join('planner', 'mowbite_planner_settings.json')
# s ~/plan_transit looks for a way at most by default (transit_search_limit; mowbite_logic waits plan_timeout, 30 s,
# for its answer)
SEARCH_LIMIT = 6.0
# s ~/cut_plan takes at most in all from when it takes a request (all its ways together, no part of a cut answered
# after it): transit_search_limit where that's less (and not 0); mowbite_logic waits plan_timeout, 30 s, for it too
CUT_LIMIT = 20.0
# m, the most a request's max_outside may be (~/plan_transit, ~/cut_plan), more: BAD_REQUEST. The stretch from or to
# there isn't checked: about a body's length (Tron 0.72 m) with some room, twice the default (callers ask 0.3 to 0.5)
MAX_OUTSIDE_ASKED = 1.0
# a plan refused for the body sticking out (checked) tells of this many places at most, poses this many m apart, each
# with what the pose is part of (sweep.body_out's kind)
BODY_OUT_SHOWN = 5
BODY_OUT_APART = 1.0
BODY_OUT_KINDS = {'spin': 'turning on the spot', 'turn': 'on a turn', 'lane_end': 'at a lane\'s end',
                  'loop': 'on a loop', 'transit': 'on a drive'}


class OsNode(base.MowbitePlannerNode):
    """The node on MowBite OS, see the top."""

    defaults = {'rpc': True, 'use_map': True}
    cannot = {'planner': 'MowBite OS: no slic3r planner',
              'leftovers_auto': 'MowBite OS: its schedule starts the mower',
              'remote_planning': 'MowBite OS: no house computer',
              'body_fit': 'MowBite OS: always on, the body never sticks out (G6)',
              'robot_front_width': 'MowBite OS: the body is robot.geometry\'s (its robot_outline for another shape)',
              'robot_rear_width': 'MowBite OS: the body is robot.geometry\'s (its robot_outline for another shape)',
              'skip_outline_loops': 'MowBite OS: always off', 'skip_obstacle_loops': 'MowBite OS: always off',
              'blade_over_navigation': 'MowBite OS: always off, the blade stays off the navigation areas'}
    given_by = {n: FROM_GEOMETRY for n in GEOMETRY_KEYS}
    background = base.MowbitePlannerNode.background + ('planner.calib.evaluate',)
    answers_unknown = False
    pins = True

    def __init__(self, node_name='mowbite_planner', **kwargs):
        # the others' parameters by node (bridge/params), the latest map/status, how many map/json came
        self.others = {}
        self.map_status = None
        self.maps = threading.Condition()
        self.map_count = 0
        self._calib_root = None
        self._backs_up = None
        self._strips = None
        self._drawn_edge = None
        # robot.geometry's latest (version, {setting: value}), why nothing is planned with it ('' where it is)
        self.geometry = None
        self.geometry_why = ''
        self._role = None
        self._search_limit = None
        super().__init__(node_name, **kwargs)
        self.calib_root()  # (declared with the methods where the core is)
        self.backs_up()
        self.strips()
        self.drawn_edge_default()
        self.search_limit()
        # ~/plan_transit's thread (see the top)
        self._transit = core.Worker()
        self._transit.thread.name = 'planner transit'
        transits = MutuallyExclusiveCallbackGroup()
        self.create_service(PlanTransit, '~/plan_transit', self._on_plan_transit, callback_group=transits)
        if self.role() != TRANSIT:
            self.create_service(CutPlan, '~/cut_plan', self._on_cut_plan, callback_group=transits)
        if self.role() == TRANSIT:
            self.get_logger().info('MowBite Planner ready (role transit): service ~/plan_transit only')
        mine = [n for n in GEOMETRY_KEYS if n != 'mower_width' and self._param(n) is not None and (
            len(self._param(n)) if n == 'robot_outline' else self._param(n) not in (-1.0, 0.0))]
        if mine:
            self.get_logger().info(f'parameters not counting here (from {FROM_GEOMETRY}): {", ".join(mine)}')

    def role(self) -> str:
        if self._role is None:
            role = self.declare_parameter('role', ROLES[0], ParameterDescriptor(
                description='planner: the planner of MowBite OS; transit: a second instance for ~/plan_transit only '
                            '(a name of its own, nothing sent, nothing written; see the node\'s top)')).value
            if role not in ROLES:
                raise ValueError(f'role must be planner or transit, got {role!r}')
            self._role = role
        return self._role

    def plans_coverage(self) -> bool:
        return self.role() != TRANSIT

    def planning_group(self):
        return MutuallyExclusiveCallbackGroup()  # (asked once, both services in it: see the top)

    def _core_setup(self):
        """As MowbitePlannerNode's; role transit: TransitCore, only the map and bridge/params (see the top)."""
        if self.role() != TRANSIT:
            return super()._core_setup()
        if self.get_name() == NODE_ID:
            raise ValueError(f'role transit needs a name of its own, {NODE_ID} is the planner\'s')
        data_dir = os.path.expanduser(self._param('data_dir'))
        values = self.values()
        if values['workers']:
            self.get_logger().info('workers not taken (role transit: plans in one thread)')
        self.files = ''
        self.core = TransitCore(self, float(values['mower_width']), base.launch_settings(self.config(values)),
                                os.path.join(data_dir, SETTINGS_FILE) if data_dir else '')
        self.create_subscription(String, 'map/json', self.guarded(self._on_map, 'map/json'), self.latched)
        self.create_subscription(MapStatus, 'map/status', self.guarded(self._on_map_status, 'map/status'),
                                 self.latched)
        self.params_input()

    def calib_root(self) -> str:
        if self._calib_root is None:
            self._calib_root = self.declare_parameter('calib_root', '', ParameterDescriptor(
                description='planner.calib.evaluate reads recordings under here only (MowBite OS: data_dir/'
                            'calibration), empty: not offered')).value or ''
        return self._calib_root

    def backs_up(self) -> bool:
        if self._backs_up is None:
            self._backs_up = bool(self.declare_parameter('back_up_with_plan', False, ParameterDescriptor(
                description='the robot backs up where a plan\'s poses face against the way (MowBite OS from M8): '
                            'back_out planned; false: not (drive slope and reverse stay forwards either way)')).value)
        return self._backs_up

    def strips(self) -> bool:
        if self._strips is None:
            self._strips = bool(self.declare_parameter('drive_strip', False, ParameterDescriptor(
                read_only=True, description='areas with drive strip planned (tracks along a narrow area driven in '
                                            'forwards and out backwards); false: refused, NO_PLAN with why')).value)
        return self._strips

    def drawn_edge_default(self) -> str:
        if self._drawn_edge is None:
            got = self.declare_parameter('drawn_edge_default', DRAWN_HARD, ParameterDescriptor(
                read_only=True, description='the line of a drawn mowing or navigation area without drawn_edge: hard '
                                            '(its real edge) or centre (this mower\'s centre line); see the top')).value
            if got not in (DRAWN_HARD, DRAWN_CENTRE):
                self.get_logger().warning(f'drawn_edge_default must be hard or centre, got {got!r}: hard')
                got = DRAWN_HARD
            self._drawn_edge = got
        return self._drawn_edge

    def search_limit(self) -> float:
        if self._search_limit is None:
            limit = self.declare_parameter('transit_search_limit', SEARCH_LIMIT, ParameterDescriptor(
                description='s ~/plan_transit looks for a way at most from when it takes a request, then its code is '
                            'SEARCH_LIMIT; 0: as long as it takes')).value
            if isinstance(limit, bool) or not isinstance(limit, (int, float)) or not 0.0 <= limit < math.inf:
                raise ValueError(f'transit_search_limit must be a number of s >= 0, got {limit!r}')
            self._search_limit = float(limit)
        return self._search_limit

    # the body: robot.geometry's (given)

    def values(self, overrides=()) -> dict:
        """As MowbitePlannerNode's, an override of robot.geometry's not taken (ValueError)."""
        mine = sorted({msg.name for msg in overrides} & set(GEOMETRY_KEYS))
        if mine:
            raise ValueError(f'{", ".join(mine)} from {FROM_GEOMETRY} here')
        return super().values(overrides)

    def config(self, values: dict, **overrides) -> PlannerConfig:
        """As MowbitePlannerNode's, robot.geometry's values over it (where the core is)."""
        cfg = super().config(values, **overrides)
        return cfg if self.core is None else self.core.bound(cfg)

    def plan(self, boundary, obstacles, values, overrides, *args, **kwargs):
        """As MowbitePlannerNode's (~/plan_coverage without a map, ~/plan_from_parameters), in the core's worker (no
        planning in another thread, mowbite_planner's GEOS rule); never without the body."""
        why = self.no_body()
        if why:
            self.get_logger().warning(f'planning failed: {why}')
            return None, None, why, 'NOT_READY'
        return self.core.worker.run(core.MOWER, lambda: base.MowbitePlannerNode.plan(
            self, boundary, obstacles, values, overrides, *args, **kwargs), job='mower')

    # the transport: mowbite_bridge

    def more_methods(self) -> dict:
        return {'planner.calib.evaluate': self.calib_evaluate} if self.calib_root() else {}

    def rpc_input(self):
        self._response_pub = self.create_publisher(RpcResponse, 'bridge/rpc/response', 100)
        self._error_pub = self.create_publisher(RpcError, 'bridge/rpc/error', 100)
        self._methods_pub = self.create_publisher(RpcMethods, 'bridge/rpc/methods', QoSProfile(
            depth=50, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(RpcRequest, 'bridge/rpc/request', self.guarded(
            lambda msg: self.on_request(msg.method, msg.params, msg.id), 'bridge/rpc/request'), 100)
        self._methods_pub.publish(RpcMethods(node_id=NODE_ID, methods=sorted(self.core.methods)))

    def answer(self, rid: str, result: Optional[str], error, data: Optional[dict] = None):
        if error is None:
            self._response_pub.publish(RpcResponse(result=result, id=rid))
        else:
            self._error_pub.publish(RpcError(code=error[0], message=error[1], id=rid,
                                             data=json.dumps(data) if data else ''))

    def rpc_end(self):
        # (mowbite_bridge forgets the methods; delivered before the node goes, END_ACK s at most)
        self._methods_pub.publish(RpcMethods(node_id=NODE_ID, methods=[]))
        acked = getattr(self._methods_pub, 'wait_for_all_acked', None)
        if acked is not None:
            from rclpy.duration import Duration  # (only rclpy's publishers have it)
            acked(Duration(seconds=END_ACK))

    def send_out(self, topic: str, payload: str, retain: bool):
        if self.role() != TRANSIT:  # (role transit sends nothing)
            self._publish_pub.publish(MqttPublish(topic=topic, payload=payload, retain=retain))

    def events_input(self):
        # (before anything is planned: the progress goes out on it)
        self._publish_pub = self.create_publisher(MqttPublish, 'bridge/publish', 100)
        self.create_subscription(MqttPublish, 'bridge/publish', self.guarded(self._on_publish, 'bridge/publish'), 100)
        self.params_input()

    def params_input(self):
        self.create_subscription(String, 'bridge/params', self.guarded(self._on_params, 'bridge/params'), QoSProfile(
            depth=50, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_publish(self, msg):
        if msg.topic == EVENTS_TOPIC:
            self.core.on_event(msg.payload)

    def _on_params(self, msg):
        try:
            got = json.loads(msg.data)
            node, params = str(got['node']), dict(got['params'])
        except (ValueError, KeyError, TypeError):
            self.get_logger().warning(f'bridge/params not readable: {msg.data[:200]!r}')
            return
        self.others[node] = params
        if node == GEOMETRY:
            self._on_geometry(params)

    def _on_geometry(self, params: dict):
        """robot.geometry's values: the settings with them from now on (a version or values other than before)."""
        try:
            got = geometry_values(params)
        except ValueError as e:
            self.geometry, self.geometry_why = None, f'the mower\'s dimensions not readable ({FROM_GEOMETRY}): {e}'
            self.get_logger().error(self.geometry_why)
            return
        if got == self.geometry and not self.geometry_why:
            return
        self.geometry, self.geometry_why = got, ''  # (till they're taken: not taken yet, see no_body)
        try:
            self.core.given_again()
        except PlanningError as e:
            self.geometry_why = f'the mower\'s dimensions (version {got[0]}) don\'t go with the planner\'s ' \
                f'settings: {e}'
            self.get_logger().error(self.geometry_why)
            return
        self.geometry_why = ''

    def given(self) -> dict:
        return dict(self.geometry[1]) if self.geometry is not None else {}

    def no_body(self) -> str:
        """Why nothing is planned now for the body ('' where it is): none yet or none readable, or the settings aren't
        robot.geometry's latest (being taken, or the settings don't go with them: till they do)."""
        got = self.geometry
        if got is None:
            return self.geometry_why or f'no dimensions of the mower yet ({FROM_GEOMETRY} on bridge/params)'
        if self.core is not None and {n: v for n, v in self.core.current_given().items() if n in GEOMETRY_KEYS} != \
                got[1]:
            return self.geometry_why or f'the mower\'s dimensions (version {got[0]}) not taken yet'
        return ''

    def robot_param(self, name: str, default=None):
        """OpenMower's FTC speeds as mowbite_follower's (speed_fast, speed_slow, max_angular in rad/s as speed_angular
        in deg/s). No /mower_logic: its values for the plans are the planner's own."""
        follower = self.others.get(FOLLOWER)
        if name != core.FTC_PARAMS or follower is None:
            return default
        speeds = {k: follower[k] for k in ('speed_fast', 'speed_slow') if k in follower}
        if 'max_angular' in follower:
            speeds['speed_angular'] = math.degrees(float(follower['max_angular']))
        return speeds

    # the map: mowbite_map

    def map_input(self):
        self.create_subscription(String, 'map/json', self.guarded(self._on_map, 'map/json'), self.latched)
        self.create_subscription(MapStatus, 'map/status', self.guarded(self._on_map_status, 'map/status'),
                                 self.latched)
        self._replace = self.create_client(ReplaceMap, 'map/replace')

    def _on_map(self, msg):
        self.core.set_map(msg.data)
        with self.maps:
            self.map_count += 1
            self.maps.notify_all()

    def _on_map_status(self, msg):
        was, self.map_status = self.map_status, msg
        if msg.datum_state == MapStatus.DATUM_MATCH and (was is None or was.datum_state != MapStatus.DATUM_MATCH):
            self.core.plan_ahead_later()

    def map_unusable(self) -> str:
        why = self.no_body()
        if why:
            return why
        status = self.map_status
        if status is None:
            return 'no map status from mowbite_map yet (map/status)'
        if status.datum_state == MapStatus.DATUM_MATCH:
            return ''
        state = DATUM_STATES[status.datum_state] if status.datum_state < len(DATUM_STATES) else status.datum_state
        return f'the map can\'t be planned now (map/status {state}): {status.reason or "no reason given"}'

    def no_area(self) -> str:
        """mowbite_logic asks for an area of the map by its outline: one of no area (the map changed meanwhile, float32
        far off its origin) isn't planned without the map's areas to keep out of, margins and dock."""
        return 'the outline is no area of the map (to 1 mm): not planned (the map changed meanwhile?)'

    def area_refused(self, area) -> str:
        """An area set inactive or not mowable isn't planned but as a preview (mowbite_logic never asks for one: the
        map changed meanwhile), NO_PLAN: the job goes on with the next area (Master, OS session 20.12.)."""
        props = area.get('properties') if isinstance(area.get('properties'), dict) else {}
        return 'inactive' if props.get('active') is False else 'not mowable' if props.get('mowable') is False else ''

    def replace_map(self, data: dict, based_on: Optional[str]):
        """data written with map/replace where map/json is still the text based_on (None: no check), then its new
        map/json waited for (a planner.area.set right after it changes that one). PlanningError where it isn't
        written, with mowbite_map's code."""
        if not self._replace.wait_for_service(timeout_sec=MAP_FIND):
            raise PlanningError('mowbite_map is not there (map/replace)')
        request = ReplaceMap.Request(map=json.dumps(data), expected_sha256=hashlib.sha256(
            based_on.encode()).hexdigest() if based_on is not None else '')
        with self.maps:
            count = self.map_count
        done = threading.Event()
        future = self._replace.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(MAP_WAIT):
            raise PlanningError(f'mowbite_map didn\'t answer map/replace in {MAP_WAIT:.0f} s')
        answer = future.result()
        if not answer.success:
            e = PlanningError(f'mowbite_map: {answer.message or "map not written"}')
            e.code = answer.code or None
            raise e
        with self.maps:
            self.maps.wait_for(lambda: self.map_count != count, MAP_SETTLE)

    def checked(self, plan: CoveragePlan) -> CoveragePlan:
        """plan where the body's check of the tests finds nothing (see the top), else PlanningError with the word
        BODY_OUT, telling where."""
        footprint = plan_footprint(plan, blade=False)
        out = body_out(plan.poses, plan.segments, plan.section_starts, footprint, recorded_footprint(plan)) \
            if footprint is not None else []
        if not out:
            return plan
        places: List[dict] = []
        for o in out:
            if all(math.hypot(o['x'] - p['x'], o['y'] - p['y']) >= BODY_OUT_APART for p in places):
                places.append(o)
        where = ', '.join(f'({o["x"]:.2f}, {o["y"]:.2f}) {BODY_OUT_KINDS.get(o["kind"], o["kind"])}'
                          for o in places[:BODY_OUT_SHOWN])
        more = f' and {len(places) - BODY_OUT_SHOWN} more places' if len(places) > BODY_OUT_SHOWN else ''
        message = f'the plan is not given out, the body would stick out past the edges at {len(out)} poses: at ' \
            f'{where}{more}'
        self.core.logerr('MowBite Planner: %s', message)
        raise PlanningError(message, word='BODY_OUT')

    def hints_missing(self) -> bool:
        return True

    def drive_ignored(self) -> str:
        return 'MowBite OS: drives forwards only for now (M8)'

    def strip_refused(self) -> str:
        return '' if self.strips() else 'MowBite OS: not enabled here (the node\'s parameter drive_strip)'

    def back_out_ignored(self) -> str:
        return '' if self.backs_up() else self.drive_ignored()

    # how it gets to a plan's sections: ~/plan_transit

    def arrives(self, boundary, obstacles, cfg: PlannerConfig, drivable, keep_out, reach_over=(), unmowed=(),
                margins=(), bodies=()):
        """Whether ~/plan_transit gets to a pose facing its heading (yaw None: there facing any way, the way out of
        where a section ends) as mowbite_logic asks for it (masterplan 3.4): through every active mowing and navigation
        area of the map (the area, drivable, reach_over, unmowed) but the obstacles and the areas to keep out of, the
        ends max_outside ARRIVE_OUTSIDE; where the goal lies outside, its straight stretch checked with the body in the
        plan's body space (as the plan's poses). From came_from (where the section before ends), none where the room
        the centre has on a way parts the two (nothing planned then); the first section's (came_from None) from
        ARRIVE_FROM m behind, beside or ahead of it (where the body fits, the closest place to there), from nearer where
        the lawn is too small for those. A pose none of them gets to isn't got to: no start it can't get to (the Tron's
        case of 30.10.). bodies: the plan's, the ways' room goes by them too. None without the body: nothing to
        check."""
        if not cfg.body:
            return None
        areas = [list(boundary)] + [list(d) for d in list(drivable) + list(reach_over) + list(unmowed)]
        away = [list(o) for o in obstacles] + [list(k) for k in keep_out]
        space = []  # (worked out once a plan, when it's first asked)
        parts = []  # (the parts of the room a way may take)
        body = []  # (the plan's body space's Footprint, when a goal first lies outside)
        ways = [0]
        # (each obstacle's and area to keep out of's margin, as the plan has them)
        margin_of = margins_of(boundary, obstacles, drivable, keep_out, list(reach_over) + list(unmowed), margins, cfg)

        def fits(t) -> bool:  # (the goal's straight stretch outside, the pose before it too)
            if t.goal_outside <= 0.0 or not t.poses:
                return True
            if not body:
                over = list(reach_over) + list(unmowed)
                got, _ = build_space(boundary, obstacles, drivable, keep_out, over, margin_of, cfg, False, unmowed,
                                     bodies)
                body.append(Footprint(got.body_space, cfg.body_outline, cfg.spin_margin))
            end = t.poses[-1]
            k = next(i for i, q in enumerate(t.poses) if math.hypot(q.x - end.x, q.y - end.y) <= t.goal_outside + 1e-6)
            return not [i for i in body[0].bad_poses(t.poses[max(0, k - 1):]) if i or not k]

        def way(start, p: Pose2D, max_outside: float, **more) -> bool:
            if ways[0] >= ARRIVE_WAYS:
                raise _Spent()
            ways[0] += 1
            goal = (p.x, p.y) if p.yaw is None else (p.x, p.y, p.yaw)
            try:
                return fits(plan_transit(start, goal, areas, away, cfg, max_outside=max_outside, margins=margin_of,
                                         **({'bodies': bodies} if bodies else {}), **more))
            except PlanningError:
                return False

        def part(q: Pose2D) -> set:
            if not parts:
                parts.extend(polygons(centre_space(areas, away, cfg, bodies, margin_of)[0]))
            point = Point(q.x, q.y)
            return {i for i, a in enumerate(parts) if a.distance(point) <= ARRIVE_OUTSIDE + 1e-9}

        def gets_to(p: Pose2D, came_from: Optional[Pose2D] = None) -> bool:
            if came_from is not None:
                at, to = part(came_from), part(p)
                if at and to and not at & to:
                    return False
                return way((came_from.x, came_from.y, came_from.yaw), p, ARRIVE_OUTSIDE)
            if not space:
                space.append(centre_space(areas, away, cfg, bodies, margin_of)[0])
            froms: List[tuple] = []
            far = ARRIVE_FROM
            while not froms and far >= ARRIVE_NEAREST - 1e-9:
                for turn in (math.pi, 0.5 * math.pi, -0.5 * math.pi, 0.0):
                    x, y = p.x + far * math.cos(p.yaw + turn), p.y + far * math.sin(p.yaw + turn)
                    q = nearest_points(space[0], Point(x, y))[0]
                    if math.hypot(q.x - p.x, q.y - p.y) >= 0.5 * far and \
                            all(math.hypot(q.x - a, q.y - b) >= ARRIVE_APART for a, b in froms):
                        froms.append((q.x, q.y))
                far *= 0.5
            return any(way((x, y, math.atan2(p.y - y, p.x - x)), p, ARRIVE_OUTSIDE) for x, y in froms)
        # (drive strip's way out, as ~/plan_transit has it: starts.gets_off)
        gets_to.leaves = lambda to, p: way((p.x, p.y, p.yaw), to, ARRIVE_OUTSIDE, turn_off=True)
        # (a plan kept with other code isn't taken)
        gets_to.key = {'os': os_code()}
        return gets_to

    def _on_plan_transit(self, request, response):
        return self._answered(lambda: self._transit.run(core.MOWER, self._plan_transit, request, response,
                                                        time.monotonic()), response, 'planning the transit')

    def _on_cut_plan(self, request, response):
        return self._answered(lambda: self._transit.run(core.MOWER, self._cut_plan, request, response,
                                                        time.monotonic()), response, 'cutting the plan')

    def _answered(self, call, response, what: str):
        """call()'s answer, INTERNAL where it raises (outside the search too: the map's rings, the conversions), so
        mowbite_logic doesn't wait for nothing and the node goes on."""
        try:
            return call()
        except Exception as e:  # noqa: BLE001 - a request must not take the node down
            response.success, response.code = False, 'INTERNAL'
            response.message = f'{what} failed: {type(e).__name__}: {e}'
            self.get_logger().error(response.message)
            return response

    def _cut_plan(self, request, response, began: float):
        """~/cut_plan's answer (transit_route.cut_plan), began: when the request was taken; its ways together get
        transit_search_limit s from there, CUT_LIMIT s at most (Master 14.12.)."""
        def no(code: str, why: str, log=self.get_logger().warning):
            response.success, response.code, response.message = False, code, why
            log(why)
            return response

        try:
            values = self.values(request.overrides)
        except ValueError as e:
            return no('BAD_REQUEST', f'bad override: {e}')
        try:
            max_outside = max_outside_of(request.max_outside)
        except ValueError as e:
            return no('BAD_REQUEST', f'cutting the plan failed: {e}')
        why = self.no_body()
        if why:
            return no('NOT_READY', f'cutting the plan failed: {why}')
        drivable = [base.xy(poly) for poly in request.drivable_areas]
        said: List[str] = []
        try:
            cfg = self.transit_config(values, drivable, said)
        except ValueError as e:
            return no('BAD_REQUEST', f'bad override: {e}')
        for w in said:
            self.get_logger().warning(w)
        q = request.start.orientation
        start = (float(request.start.position.x), float(request.start.position.y),
                 quaternion_to_yaw(q.x, q.y, q.z, q.w))
        poses = [Pose2D(float(p.pose.position.x), float(p.pose.position.y), quaternion_to_yaw(
            p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w))
            for p in request.path.poses]
        obstacles = [base.xy(poly) for poly in request.obstacles]
        temporary = [base.xy(poly) for poly in request.temporary_obstacles]
        passing = [base.xy(poly) for poly in request.temporary_passing]
        limit = self.search_limit()
        limit = limit if 0.0 < limit < CUT_LIMIT else CUT_LIMIT
        bodies, margins = self.of_the_map(drivable, obstacles, cfg, said)

        def way(a, b, passing=()):
            with stoppable(lambda: limit <= time.monotonic() - began):
                # (turn_off as ~/plan_transit has it, which is asked for these ways then)
                return plan_transit(a, b, drivable, obstacles, cfg, 0.0, max_outside, margins=margins,
                                    temporary=temporary, passing=passing, turn_off=True,
                                    **({'bodies': bodies} if bodies else {}))
        try:
            if not drivable:
                raise PlanningError('no drivable area', word='BAD_REQUEST')
            cut = cut_plan(start, poses, list(request.section_start), int(request.from_pose), temporary, cfg, way,
                           passing)
        except Stopped:
            return no('SEARCH_LIMIT', f'cutting the plan failed: not done in {limit:g} s (transit_search_limit, '
                                      f'{CUT_LIMIT:g} s at most)')
        except PlanningError as e:
            return no(base.code_of(e, CUT_CODES, 'BAD_REQUEST'), f'cutting the plan failed: {e}')
        except Exception as e:  # noqa: BLE001 - a broken geometry must not take the node down
            return no(base.code_of(e), f'cutting the plan failed: {type(e).__name__}: {e}', self.get_logger().error)
        response.success = True
        response.piece_first = [int(f) for f, _ in cut.pieces]
        response.piece_last = [int(t) for _, t in cut.pieces]
        response.left_out_from = int(cut.left_out_from)
        response.message = base.with_warnings(f'{len(cut.pieces)} pieces of the plan from pose {request.from_pose}',
                                              [*said, *cut.warnings])
        self.get_logger().info(response.message)
        return response

    def _plan_transit(self, request, response, began: float):
        """~/plan_transit's answer, began: when the request was taken (transit_search_limit counts from there)."""
        if isinstance(self.core, TransitCore):
            self.core.follow()

        def no(code: str, why: str, log=self.get_logger().warning):
            response.success, response.code, response.message = False, code, why
            log(why)
            return response

        try:
            values = self.values(request.overrides)
        except ValueError as e:
            return no('BAD_REQUEST', f'bad override: {e}')
        try:
            max_outside = max_outside_of(request.max_outside)
        except ValueError as e:
            return no('BAD_REQUEST', f'planning the transit failed: {e}')
        why = self.no_body()
        if why:
            return no('NOT_READY', f'planning the transit failed: {why}')
        drivable = [base.xy(poly) for poly in request.drivable_areas]
        said: List[str] = []
        try:
            cfg = self.transit_config(values, drivable, said)
        except ValueError as e:  # (PlanningError too: the overrides don't go with the settings)
            return no('BAD_REQUEST', f'bad override: {e}')
        q = request.start.orientation
        start = (float(request.start.position.x), float(request.start.position.y),
                 quaternion_to_yaw(q.x, q.y, q.z, q.w))
        q = request.goal.orientation
        goal = (float(request.goal.position.x), float(request.goal.position.y)) + \
            ((quaternion_to_yaw(q.x, q.y, q.z, q.w),) if request.use_goal_heading else ())
        obstacles = [base.xy(poly) for poly in request.obstacles]
        temporary = [base.xy(poly) for poly in request.temporary_obstacles]
        passing = [base.xy(poly) for poly in request.temporary_passing]
        drive_on = [(float(p.position.x), float(p.position.y),
                     quaternion_to_yaw(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))
                    for p in request.drive_on]
        blade_off = [base.xy(poly) for poly in request.blade_off_areas] if request.blade_on else []
        bodies, margins = self.of_the_map(drivable, obstacles, cfg, said)
        warnings = said + base.float32_warnings([*drivable, *obstacles])
        for w in warnings:
            self.get_logger().warning(w)
        limit = self.search_limit()
        try:
            # (the limit looked at where the search checks the body, progress.check: it ends there with Stopped)
            with stoppable(lambda: 0.0 < limit <= time.monotonic() - began):
                transit = plan_transit(start, goal, drivable, obstacles, cfg, float(request.goal_straight_length),
                                       max_outside, margins=margins, temporary=temporary, passing=passing,
                                       turn_off=True, **({'drive_on': drive_on} if drive_on else {}),
                                       **({'blade_off': blade_off} if blade_off else {}),
                                       **({'bodies': bodies} if bodies else {}))
        except Stopped:
            return no('SEARCH_LIMIT', base.with_warnings(
                f'planning the transit failed: no way found in {limit:g} s (transit_search_limit)', warnings))
        except PlanningError as e:
            return no(base.code_of(e, CODES, 'NO_WAY'),
                      base.with_warnings(f'planning the transit failed: {e}', warnings))
        except Exception as e:  # noqa: BLE001 - a broken geometry must not take the node down
            return no(base.code_of(e), base.with_warnings(
                f'planning the transit failed: {type(e).__name__}: {e}', warnings), self.get_logger().error)
        response.success = True
        response.message = base.with_warnings(f'transit {len(transit.poses)} poses, {transit.length:.2f} m, '
                                              f'{len(transit.spins)} turns on the spot',
                                              [*warnings, *transit.warnings])
        self.get_logger().info(response.message)
        response.path = base.to_path_msg(transit.poses, values['frame_id'], self.get_clock().now().to_msg())
        response.path_length = float(transit.length)
        response.spin_at = [int(i) for i in transit.spins]
        response.start_outside = float(transit.start_outside)
        response.goal_outside = float(transit.goal_outside)
        response.drive_on_length = float(transit.drive_on)
        return response

    def transit_config(self, values: dict, drivable=(), said: Optional[List[str]] = None) -> PlannerConfig:
        """The settings a transit goes by: where the core is the planner.* settings (the body, the margins, the turns:
        as the plans' sections are got to, see arrives) with the strictest of the areas' own it goes through
        (strictest, what to say of that onto said), else the node's parameters; what a request's overrides (values)
        change on top."""
        asked = self.config(values)
        if self.core is None:
            return asked
        plain = self.config(self.values())
        current = self.core.current
        cfg, told = self.strictest(current.base.with_overrides({'mower_width': current.mower_width}), drivable)
        if said is not None:
            said.extend(told)
        return self.core.bound(cfg.with_overrides({
            n: getattr(asked, n) for n in PlannerConfig.names() if getattr(asked, n) != getattr(plain, n)}))

    def of_the_map(self, drivable, obstacles, cfg: PlannerConfig,
                   said: List[str]) -> Tuple[tuple, List[Optional[float]]]:
        """(bodies, margins) of a transit's rings from the map by their outlines (to 1 mm): the body each one was
        recorded with, drawn or not, each obstacle's own margin. An obstacle of none of the map's the largest margin
        of its obstacles (Master 02.12.); without a map every ring drawn hard and no margins of their own (nothing the
        map would loosen). What of that onto said."""
        data = self.core.current_map() if self.core is not None else None
        rings = list(drivable) + list(obstacles)
        if data is None:
            if self.core is not None:
                said.append('no map: every line kept to as drawn, the obstacles obstacle_margin off')
            return tuple((ring, DRAWN_HARD) for ring in rings), [None] * len(obstacles)
        margins = margins_for(data, obstacles)
        lost = [i for i, a in enumerate(areas_for(data, obstacles)) if a is None]
        own = [_number(_props(a).get('margin')) for a in _areas(data) if _props(a).get('type') == 'obstacle']
        largest = max((m for m in own if m is not None and 0.0 <= m <= MAX_BLADE_OFFSET), default=None)
        if lost and largest is not None and largest > cfg.obstacle_margin:
            for i in lost:
                margins[i] = largest
            said.append(f'{len(lost)} of the obstacles no obstacle of the map (to 1 mm): the largest margin of its '
                        f'obstacles kept to ({largest:.2f} m)')
        return bodies_for(data, rings, self.drawn_edge_default()), margins

    def strictest(self, cfg: PlannerConfig, drivable) -> Tuple[PlannerConfig, List[str]]:
        """cfg with the strictest of TRANSIT_STRICT that the map's areas with the drivable rings' outlines have (each
        cfg with its own settings over it; Master 24.11.): the largest margins, hard edges where one has them. A ring
        of no area: the strictest of all the map's areas, said. Without a map, or an area's settings unreadable: cfg's
        there."""
        data = self.core.current_map()
        if data is None:
            return cfg, []
        found = areas_for(data, drivable)
        unknown = sum(a is None for a in found)
        own = _areas(data) if unknown else [a for a in found if a is not None]
        cfgs = []
        for area in own:
            try:
                own = cfg.with_overrides(area_settings(area))
                own.validate()  # (with_overrides takes a value of the wrong type)
                cfgs.append(own)
            except (ValueError, TypeError):  # PlanningError too
                cfgs.append(cfg)
        said = [f'{unknown} of the drivable areas no area of the map (to 1 mm): the strictest settings of its areas '
                f'kept to'] if unknown else []
        if not cfgs:
            return cfg, said
        strict = {n: max(getattr(c, n) for c in cfgs) for n in TRANSIT_STRICT}
        strict['edges'] = 'hard' if any(c.edges == 'hard' for c in cfgs) else cfg.edges
        return cfg.with_overrides(strict), said

    # planner.calib.evaluate

    def calib_evaluate(self, params: dict) -> dict:
        """planner.calib.evaluate, see the top."""
        root, many = self.calib_root(), 'paths' in params
        paths = params.get('paths') if many else [params.get('path')]
        if many and ('path' in params or not isinstance(paths, list) or not 1 <= len(paths) <= MAX_RECORDINGS):
            raise PlanningError(f'paths must be a list of 1 to {MAX_RECORDINGS} paths, without path')
        top, real = os.path.realpath(root), []
        for path in paths:
            if not isinstance(path, str) or not os.path.isabs(path):
                raise PlanningError(f'{"paths" if many else "path"} must be absolute paths')
            real.append(os.path.realpath(path))
            if os.path.commonpath([real[-1], top]) != top:
                raise PlanningError(f'{"paths" if many else "path"} must lie under {root}')
        limits = core.calib_limits(params['limits']) if 'limits' in params else None
        for path, got in zip(paths, real):
            if not os.path.isfile(got):
                raise _internal(f'no recording at {path}')
        result = core.run_calib(real if many else real[0], timeout=CALIB_TIMEOUT * len(real), limits=limits)
        if 'error' in result:
            raise _internal(f'the calibration not evaluated: {result["error"]}')
        return result


class TransitCore(base.NodeCore):
    """NodeCore of role transit (see the top): no files of its own, no methods, nothing planned ahead; the planner.*
    settings the planner stored at source (only read, see follow)."""

    def __init__(self, node, mower_width: float, settings: dict, source: str):
        self.source, self.seen = source, None
        base.NodeCore.__init__(self, node, mower_width, settings, '', '', '', 0)
        self.methods = {}
        self.follow()

    def plan_ahead_later(self, changed=True):
        pass

    def follow(self):
        """The settings with the planner's stored ones from now on where source changed since (none: the launch's);
        one it can't read or that don't go together: as before, tried again next time."""
        if not self.source:
            return
        try:
            st = os.stat(self.source)
            seen = (st.st_mtime_ns, st.st_size, st.st_ino)
        except OSError:
            seen = None
        if seen == self.seen:
            return
        stored = {}
        try:
            if seen is not None:
                with open(self.source) as f:
                    stored = json.load(f)
                if not isinstance(stored, dict):
                    raise ValueError('not an object')
            known = set(PlannerConfig.names()) | set(core.NODE_SETTINGS) | set(INTERNAL) | set(RETIRED)
            with self.set_lock:
                self.current = self.setup(self.launch_width, self.launch, {
                    n: v for n, v in stored.items() if n in known})
        except (OSError, ValueError) as e:  # (PlanningError too)
            self.logwarn('MowBite Planner: the planner\'s settings not taken (%s): %s', self.source, e)
            return
        self.seen = seen


def geometry_values(params: dict) -> tuple:
    """(version, {setting: value}) of robot.geometry's params (bridge/params): GEOMETRY_KEYS as the planner's
    settings (robot_outline [] none: None, else ((x, y), ...)). ValueError where one is missing or isn't one."""
    version = params.get('version')
    if isinstance(version, bool) or not isinstance(version, int):
        raise ValueError(f'version must be an integer, got {version!r}')
    out = {}
    for name in GEOMETRY_KEYS:
        v = params.get(name)
        if name == 'robot_outline':
            if not isinstance(v, list) or not all(isinstance(p, list) and len(p) == 2 and all(_finite(c) for c in p)
                                                  for p in v):
                raise ValueError(f'robot_outline must be a list of [x, y], got {v!r}')
            out[name] = tuple((float(x), float(y)) for x, y in v) or None
        elif not _finite(v):
            raise ValueError(f'{name} must be a number, got {v!r}')
        else:
            out[name] = float(v)
    return version, out


def os_code() -> str:
    """A digest of this package's code (arrives and ~/plan_transit are here, not in mowbite_planner's code_version)."""
    global _OS_CODE
    if _OS_CODE is None:
        digest = hashlib.sha1()
        here = os.path.dirname(os.path.abspath(__file__))
        for name in sorted(os.listdir(here)):
            if name.endswith('.py'):
                with open(os.path.join(here, name), 'rb') as f:
                    digest.update(name.encode() + b'\0' + f.read())
        _OS_CODE = digest.hexdigest()
    return _OS_CODE


_OS_CODE = None


def max_outside_of(asked: float) -> float:
    """A request's max_outside: MAX_OUTSIDE where it's < 0 (or no number), ValueError over MAX_OUTSIDE_ASKED."""
    if not asked >= 0.0:
        return MAX_OUTSIDE
    if not asked <= MAX_OUTSIDE_ASKED:
        raise ValueError(f'max_outside {asked:g} m is more than {MAX_OUTSIDE_ASKED:g} m')
    return float(asked)


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _internal(message: str) -> PlanningError:
    """A PlanningError answered as JSON-RPC's internal error (not the caller's mistake)."""
    e = PlanningError(message)
    e.code = core.INTERNAL
    return e


def main(args=None):
    base.main(args, node_class=OsNode, executor_class=lambda: MultiThreadedExecutor(num_threads=THREADS))


if __name__ == '__main__':
    main()
