"""Planning in the house (remote.py): the plan's form read back on the mower is the plan planned there, every field to
the bit, its config and geometry worked out on the mower; the readers refuse what isn't a request or a plan; the mower
refuses a plan that breaks a rule. The matrix does the same for every plan of its (test_invariants.py)."""

import dataclasses
import json
import math
import os
import sys
import zlib

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from mowbite_planner import PlannerConfig, Pose2D, plan_coverage, remote  # noqa: E402
from mowbite_planner.config import LANE, PERIMETER, TRANSIT  # noqa: E402
from mowbite_planner.export import fingerprint  # noqa: E402
from mowbite_planner.remote import RemoteError  # noqa: E402

LAWN = [(0.0, 0.0), (5.0, 0.0), (5.0, 4.0), (0.0, 4.0)]
TREE = [(2.5 + 0.4 * math.cos(2 * math.pi * i / 12), 2.0 + 0.4 * math.sin(2 * math.pi * i / 12)) for i in range(12)]
BODY = dict(mower_width=0.18, perimeter_passes=3, robot_width=0.41, robot_front=0.43, robot_rear=0.18,
            blade_ahead=0.185)
CASES = {
    # the lane spacing auto took and the body turned round: config and geometry from two configs
    'reverse_auto': (dict(BODY, drive='reverse', lane_spacing_mode='auto'), {}),
    'radius0': (dict(BODY, turn_radius=0.0), {}),
    # the recorded loop (with an outline)
    'recorded': (dict(BODY, recorded_loop=True,
                      robot_outline=((0.43, 0.2), (0.43, -0.2), (-0.18, -0.2), (-0.18, 0.2))), {}),
    # no body: no body space, a drive beside the lawn with a part to keep out of
    'bare': (dict(mower_width=0.18, perimeter_passes=3),
             {'start': (5.5, 2.0, math.pi), 'end': (5.5, 2.0), 'drivable': [[(5, 1), (7, 1), (7, 3), (5, 3)]],
              'keep_out': [[(5, 2.5), (7, 2.5), (7, 3), (5, 3)]]}),
}
_plans = {}


def args_of(name):
    settings, more = CASES[name]
    return (remote.canon(LAWN), [remote.canon(TREE)], PlannerConfig(**settings), remote.canon(more.get('start')),
            remote.canon(more.get('end')), remote.canon(more.get('drivable', [])),
            remote.canon(more.get('keep_out', [])), (None,) * (1 + len(more.get('keep_out', []))))


def planned(name):
    if name not in _plans:
        _plans[name] = plan_coverage(*args_of(name))
    return _plans[name]


def read_back(name, form=None):
    plan = planned(name)
    form = form if form is not None else remote.unpack(remote.pack(remote.plan_json(plan, args_of(name)[2])))
    return remote.plan_from(form, args_of(name))


def wkb(geom):
    return None if geom is None else geom.wkb


@pytest.mark.parametrize('name', CASES)
def test_the_plan_read_back_is_the_plan(name):
    plan, got = planned(name), read_back(name)
    assert fingerprint(got) == fingerprint(plan)
    for f in dataclasses.fields(plan):
        a, b = getattr(plan, f.name), getattr(got, f.name)
        if f.name == 'levels':
            a, b = [wkb(g) for g in a], [wkb(g) for g in b]
        elif f.name not in remote.SENT + ('lane_spacing', 'config'):
            a, b = wkb(a), wkb(b)
        assert a == b, f.name
    assert remote.refused(got) == ''


def test_the_request_read_back_has_its_key():
    """The house works out the request's key from what it read: the mower's (the config's tuples and ints as they
    were); another code or setting, another key."""
    cfg = PlannerConfig(**dict(BODY, robot_outline=((0.43, -0.2), (0.43, 0.2), (-0.14, 0.2), (-0.14, -0.2)),
                               turn_types=('u_turn', 'bulb'), perimeter_passes=-1))
    args = (remote.canon(LAWN), [remote.canon(TREE)], cfg, (1.0, 1.0, 0.5), (1.0, 1.0), (), (), (0.2,))
    form = remote.request_json(args, (remote.canon(LAWN),), ())
    back = remote.request_from(json.loads(json.dumps(form)))
    assert back[0][2] == cfg and remote.plan_key('c', remote.request_json(*back)) == remote.plan_key('c', form)
    assert remote.plan_key('d', form) != remote.plan_key('c', form)
    other = remote.request_json((*args[:2], dataclasses.replace(cfg, turn_radius=0.3), *args[3:]))
    assert remote.plan_key('c', other) != remote.plan_key('c', remote.request_json(args))
    for bad in ({'config': {'nope': 1}}, {'config': {'turn_radius': [1]}}, {'boundary': [[0, 'x']]},
                {'margins': [True]}, {'start': [1, [2]]}):
        with pytest.raises(RemoteError):
            remote.request_from(dict(form, **bad))


def test_the_request_with_bodies():
    """The bodies the rings were recorded with go in the request where there are (its key another), read back as
    they were; none: the request as before."""
    cfg = PlannerConfig(**BODY)
    args = (remote.canon(LAWN), [remote.canon(TREE)], cfg, None, None, (), (), (None,))
    bodies = ((remote.canon(LAWN), remote.canon(PlannerConfig(**dict(BODY, robot_width=0.3)).body_outline)),)
    plain, form = remote.request_json(args), remote.request_json(args, (), (), bodies)
    assert 'bodies' not in plain and remote.request_json(args, (), (), ()) == plain
    assert remote.plan_key('c', form) != remote.plan_key('c', plain)
    sent = json.loads(json.dumps(form))
    assert remote.bodies_from(sent) == bodies and remote.bodies_from(json.loads(json.dumps(plain))) == ()
    drawn = ((remote.canon(LAWN), 'hard'), (remote.canon(TREE), 'centre'))
    assert remote.bodies_from(json.loads(json.dumps(remote.request_json(args, (), (), drawn)))) == drawn
    for bad in ([[LAWN]], [[LAWN, 'x']], 'x', [[LAWN, [[0, 'a']]]]):
        with pytest.raises(RemoteError):
            remote.bodies_from(dict(sent, bodies=bad))


def test_the_reader_is_strict(monkeypatch):
    good = remote.plan_json(planned('radius0'), args_of('radius0')[2])
    for text in (b'{"a": NaN}', b'{"a": Infinity}', b'{"a": 1e999}', b'[' * 100 + b']' * 100, b'{"a": 1',
                 b'{"a": 12345678901234567890}'):
        with pytest.raises(RemoteError):
            remote.unpack(zlib.compress(text))
    with pytest.raises(RemoteError):  # (not zlib, cut off)
        remote.unpack(b'not zlib')
    with pytest.raises(RemoteError):
        remote.unpack(remote.pack(good)[:-10])
    monkeypatch.setattr(remote, 'MAX_TEXT', 1000)  # (a small packet unpacking into a lot)
    with pytest.raises(RemoteError):
        remote.unpack(zlib.compress(b'[' + b'0,' * 100000 + b'0]'))
    monkeypatch.undo()
    for change in ({'format': 'other'}, {'spacing': 0.1}, {'poses': good['poses'][:-1]},
                   {'segments': [['nope', 0, 1, False, '', 0, '', False]]},
                   {'segments': [good['segments'][0][:7]]}, {'cells': [[0.0]]}, {'warnings': [1]},
                   {'stats': []}, {'section_starts': [-1]}):
        with pytest.raises(RemoteError):
            read_back('radius0', dict(good, **change))


def test_a_pose_faces_the_way_driven():
    """Straight on within FACING; on a tight arc (a corner of a few cm, the step's chord halfway between both headings)
    too; sideways not, nor between two headings half a turn apart."""
    step = 0.025
    assert remote.faces(Pose2D(0, 0, 0.0), Pose2D(step, 0, 0.0), 0.0)
    arc = [Pose2D(0.04 * math.sin(t), 0.04 - 0.04 * math.cos(t), t) for t in (0.0, 0.6, 1.2)]
    for a, b in zip(arc, arc[1:]):
        travel = math.atan2(b.y - a.y, b.x - a.x)
        assert math.degrees(abs(travel - a.yaw)) > 15 and remote.faces(a, b, travel)
    assert not remote.faces(Pose2D(0, 0, 0.0), Pose2D(0, step, 0.0), 0.5 * math.pi)
    assert not remote.faces(Pose2D(0, 0, 0.0), Pose2D(0, step, math.pi), 0.5 * math.pi)


def test_a_plan_breaking_a_rule_is_refused():
    """Its form (segments, sections, headings) and report.rules with the mower's geometry and body."""
    got = read_back('radius0')
    poses, segs = got.poses, got.segments
    lane = next(s for s in segs if s.kind == LANE)
    i = (lane.start + lane.end) // 2
    p = poses[i]
    out = list(poses)
    out[i] = Pose2D(p.x - 3.0 * math.cos(p.yaw + 0.5 * math.pi), p.y - 3.0 * math.sin(p.yaw + 0.5 * math.pi), p.yaw)
    for broken in (dict(poses=out), dict(poses=poses[:i] + [Pose2D(p.x, p.y, p.yaw + 0.5)] + poses[i + 1:]),
                   dict(section_starts=[0, i]), dict(segments=[segs[1], segs[0]] + segs[2:]),
                   dict(segments=[dataclasses.replace(s, reverse=True) for s in segs]),
                   dict(segments=[dataclasses.replace(s, kind=TRANSIT) for s in segs], poses=out),
                   dict(poses=poses[:i] + [poses[i - 1]] + poses[i + 1:])):
        assert remote.refused(dataclasses.replace(got, **broken)), broken.keys()


def test_a_plans_stats_and_recorded_loops_are_its_own():
    """stats from elsewhere: the path's lengths worked out here, planning_time and leftovers of their type, else no
    plan (RemoteError: summary and the answer read them); recorded_loops only of this map's recorded loop and its
    PERIMETER segments, else refused (the body checked against where it was as the map was recorded there)."""
    plan = planned('radius0')
    form = remote.unpack(remote.pack(remote.plan_json(plan, args_of('radius0')[2])))
    got = read_back('radius0', dict(form, stats=dict(form['stats'], path_length=1.0)))
    assert got.stats['path_length'] == pytest.approx(plan.stats['path_length'])
    for bad in ({}, dict(form['stats'], planning_time='x'), dict(form['stats'], leftovers={'area': 'x'})):
        with pytest.raises(remote.RemoteError):
            read_back('radius0', dict(form, stats=bad))
    assert not remote.refused(read_back('radius0', form))
    assert remote.refused(read_back('radius0', dict(form, recorded_loops=['loop-0'])))
    plan = planned('recorded')
    form = remote.unpack(remote.pack(remote.plan_json(plan, args_of('recorded')[2])))
    assert plan.recorded_loops == ('loop-0',) and not remote.refused(read_back('recorded', form))
    assert remote.refused(read_back('recorded', dict(form, recorded_loops=['loop-0', 'ring-1'])))
    # (a ring of the plan taken for the recorded loop: its body checked against the recording's space, the loop's
    # against the map's)
    ring = next(s for s in plan.segments if s.kind == PERIMETER and s.source not in plan.recorded_loops)
    assert remote.refused(read_back('recorded', dict(form, recorded_loops=[ring.source])))
