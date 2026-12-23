"""The calibration (mowbite_planner.calib) on drives of the simulator (calibsim.py): its targets over several seeds
(ticks_per_m within 1 %, wheel_distance_m within 2 %, the antenna within 2 cm, the IMU within 1 deg), on OpenMower v2
too (its twist's w no rotation, its tacho as ticks), no wheel distance without ticks, no value without the least data,
the warnings, the reader's limits, and the recorder: its counting as it comes, the tacho."""

import gzip
import json
import math
import os
import re
import sys
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..'), HERE]

import calibsim  # noqa: E402
from mowbite_planner import calib, calibfit, calibread, calibrecord, core  # noqa: E402
from mowbite_planner.calib import CalibError, evaluate  # noqa: E402


def values(result):
    return {v['name']: v for v in result['values']}


def errors(mower, result, spin=True):
    """Each value's error against the simulator's truth: relative for ticks and wheel distance, else in its unit;
    None where there's no value."""
    truth = {'ticks_per_m': mower.true_ticks, 'wheel_distance_m': mower.true_wheel_distance(spin),
             'antenna_offset_x': mower.antenna[0], 'antenna_offset_y': mower.antenna[1], 'imu_roll': mower.imu[0],
             'imu_pitch': mower.imu[1]}
    out = {}
    for name, v in values(result).items():
        if v['value'] is None:
            out[name] = None
        elif name in ('ticks_per_m', 'wheel_distance_m'):
            out[name] = abs(v['value'] / truth[name] - 1)
        else:
            out[name] = abs(v['value'] - truth[name])
    return out


TARGETS = {'ticks_per_m': 0.01, 'wheel_distance_m': 0.02, 'antenna_offset_x': 0.02, 'antenna_offset_y': 0.02,
           'imu_roll': math.radians(1.0), 'imu_pitch': math.radians(1.0)}


def within(results, always=('ticks_per_m', 'wheel_distance_m')):
    """Every value there is within its target, those in always there in every run, the rest in all but one."""
    missing = {}
    for errs in results:
        for name, err in errs.items():
            if err is None:
                missing[name] = missing.get(name, 0) + 1
            else:
                assert err < TARGETS[name], (name, err)
    assert not [n for n in always if n in missing], missing
    assert all(n <= 1 for n in missing.values()), missing


def run(tmp_path, mower, **kw):
    return evaluate(mower.recording(str(tmp_path / ('%s-%d.jsonl.gz' % (mower.mode, mower.seed))), **kw))


def test_program_targets(tmp_path):
    """MowBite OS's program, slip, delay, a wandering pivot, gyro off, sloping ground: all six values."""
    got = []
    for seed in range(4):
        m = calibsim.program(seed)
        result = run(tmp_path, m)
        got.append(errors(m, result))
        assert result['version'] == calib.FORMAT and result['based_on']['runs'] == 4
        assert set(values(result)) == set(TARGETS)
        info = result['info']
        assert abs(info['gnss_delay_s'] - m.delay) < 0.03 and abs(info['gyro_scale'] / m.gyro_scale - 1) < 0.005
        assert abs(info['gyro_bias'] - m.gyro_bias) < 0.001 and info['slope_deg'] > 0
    within(got, always=('ticks_per_m', 'wheel_distance_m', 'imu_roll', 'imu_pitch'))


def test_joystick_targets(tmp_path):
    """OpenMower by joystick: half the speed asked for, the stick only pushed on; on v2 its tacho made ticks lines."""
    got = []
    for seed in range(4):
        m = calibsim.joystick(seed, odometry='v2' if seed in (1, 2) else 'ticks')
        result = run(tmp_path, m)
        got.append(errors(m, result))
        assert set(values(result)) == set(calib.VALUES) - {'imu_roll', 'imu_pitch'}
        assert abs(result['info']['speed_ratio'] / (m.speed * m.basis[0] / m.true_ticks) - 1) < 0.05
    within(got)


@pytest.mark.parametrize('odometry', ['v2-twist', 'twist'])
def test_no_ticks_no_wheel_distance(tmp_path, odometry):
    """Only a twist (OpenMower v2's w half the wheels' difference in m/s; or a right one): its w isn't taken, the
    turns from the gyro, everything but the wheel distance, ready without it."""
    m = calibsim.joystick(4, odometry=odometry)
    result = run(tmp_path, m)
    got = values(result)
    assert got['wheel_distance_m']['value'] is None and got['wheel_distance_m']['warning'] == calib.NO_TICKS
    errs = errors(m, result)
    assert all(errs[n] < TARGETS[n] for n in ('ticks_per_m', 'antenna_offset_x', 'antenna_offset_y')), errs
    assert result['ready'] and result['based_on']['turns'] >= 6 and result['based_on']['runs'] == 7
    assert abs(result['info']['gyro_scale'] / m.gyro_scale - 1) < 0.005
    assert result['info']['ticks_per_m_left'] is None and result['info']['ticks_source'] is None


def test_ticks_integrated(tmp_path):
    """Ticks that are the wheels' speed summed up (MowBite OS on a Tron): the wheel distance from them, not each wheel's
    ticks a metre (they show the speed's own calibration)."""
    m = calibsim.program(0, wheel_diff=0.04)
    path = m.recording(str(tmp_path / 'p.jsonl.gz'))
    with gzip.open(path, 'rt') as f:
        lines = f.read().split('\n')
    lines[0] = json.dumps(dict(json.loads(lines[0]), ticks_source='integrated'))
    with gzip.open(path, 'wt') as f:
        f.write('\n'.join(lines))
    result = evaluate(path)
    info = result['info']
    assert info['ticks_source'] == 'integrated' and info['ticks_per_m_left'] is None
    assert values(result)['wheel_distance_m']['ok'] and not [w for w in result['warnings'] if 'smaller' in w]


def test_ticks_off_not_taken(tmp_path):
    """Ticks that don't fit the twist (a side's sign off): not taken, said why."""
    m = calibsim.joystick(0, odometry='v2')
    path = m.recording(str(tmp_path / 'v2.jsonl.gz'))
    with gzip.open(path, 'rt') as f:
        lines = [json.loads(line) for line in f]
    for line in lines:
        if line.get('k') == 'ticks':
            line['r'] = -line['r']
    with gzip.open(path, 'wt') as f:
        f.write('\n'.join(json.dumps(line) for line in lines) + '\n')
    result = evaluate(path)
    assert any(w.startswith('the wheel ticks don\'t fit the drive\'s twist') for w in result['warnings'])
    assert values(result)['wheel_distance_m']['warning'] == calib.NO_TICKS and values(result)['ticks_per_m']['ok']


def test_mow_targets(tmp_path):
    """A mow's lanes and U-turns in arcs: the wheel distance in arcs, everything good."""
    m = calibsim.mow(0, lane_m=3.0)
    result = run(tmp_path, m)
    within([errors(m, result, spin=False)], always=list(TARGETS)[:4])
    assert result['ready'] and all(v['quality'] == 'good' for v in result['values'])
    assert result['based_on']['runs'] >= 40 and result['based_on']['turns'] >= 20


def test_wheels_apart(tmp_path):
    """One wheel 4 % bigger: the runs bend, the values hold, a warning says which and how much."""
    for diff, side in ((0.04, 'left'), (-0.04, 'right')):
        m = calibsim.joystick(0, wheel_diff=diff)
        result = run(tmp_path, m)
        within([errors(m, result)], always=list(TARGETS)[:4])
        warned = [w for w in result['warnings'] if w.startswith('left/right: the %s wheel' % side)]
        assert len(warned) == 1 and abs(float(re.search(r'([0-9.]+) % smaller', warned[0])[1]) - 4.0) < 0.5, warned
        info = result['info']
        assert info['ticks_source'] == 'counter'
        truth = m.ticks * (1 + diff / 2) / (1 - m.slip), m.ticks * (1 - diff / 2) / (1 - m.slip)
        assert abs(info['ticks_per_m_left'] / truth[0] - 1) < 0.01
        assert abs(info['ticks_per_m_right'] / truth[1] - 1) < 0.01


def test_on_the_spot_and_arcs_apart(tmp_path):
    """Turns on the spot slipping more than arcs: both wheel distances in a warning."""
    m = calibsim.mow(1, lane_m=3.0, on_spot=range(0, 43, 2), spin_slip=0.06, arc_slip=0.01)
    result = run(tmp_path, m)
    warned = [w for w in result['warnings'] if w.startswith('wheel distance on the spot')]
    assert warned and 'proposed: both' in warned[0]


def test_too_few_data_no_value(tmp_path):
    """One run and one turn: no value, why in each, not ready."""
    m = calibsim.joystick(0, spins=(1,), run_m=5.0)
    result = run(tmp_path, m)
    assert not result['ready']
    for v in result['values']:
        assert v['value'] is None and not v['ok'] and v['warning'].startswith('too few')
    assert values(result)['ticks_per_m']['warning'].startswith('too few straight runs: 1 of 4')


def one_mower(seed, **kw):
    """MowBite OS's program on one mower (the same truth whatever the seed, only the noise apart)."""
    truth = dict(ticks=1012.0, wheel_distance=0.41, antenna=(-0.05, 0.02), wheel_diff=0.002, slip=0.01,
                 spin_slip=0.02, arc_slip=0.01, imu=(0.01, -0.01), slope=(0.01, 0.0))
    return calibsim.program(seed, **dict(truth, **kw))


def test_no_wheel_ticks_on_the_platform(tmp_path):
    """The header's wheel_ticks false: the wheel distance skipped (not counted for ready), the rest as without it."""
    m = one_mower(0, odometry='twist')
    plain = evaluate(m.recording(str(tmp_path / 'plain.jsonl.gz')))
    result = evaluate(one_mower(0, odometry='twist').recording(str(tmp_path / 'tron.jsonl.gz'),
                                                                header={'wheel_ticks': False}))
    got = values(result)
    assert got['wheel_distance_m']['skipped'] and got['wheel_distance_m']['warning'] == calib.SKIPPED
    assert not any(v['skipped'] for n, v in got.items() if n != 'wheel_distance_m')
    assert values(plain)['wheel_distance_m']['warning'] == calib.NO_TICKS
    assert result['ready'] == plain['ready'] and 'wheel_distance_m' not in result['one_more_round']
    assert [v for n, v in got.items() if n != 'wheel_distance_m'] == \
        [v for n, v in values(plain).items() if n != 'wheel_distance_m']
    with pytest.raises(CalibError, match='wheel_ticks'):
        evaluate(m.recording(str(tmp_path / 'bad.jsonl.gz'), header={'wheel_ticks': 'no'}))


def test_recordings_together(tmp_path):
    """Two drives of one mower: one recording alone as ever, both together every run and turn of them (sigma
    smaller, within the targets), info from the newest; a list of one the same as the path."""
    m0, m1 = one_mower(0), one_mower(1)
    p0, p1 = (m.recording(str(tmp_path / ('%d.jsonl.gz' % m.seed))) for m in (m0, m1))
    alone = [evaluate(p) for p in (p0, p1)]
    assert evaluate([p1]) == alone[1]
    both = evaluate([p1, p0])  # (in the order they were taken whatever the order given)
    assert both['based_on']['recordings'] == 2 and both['based_on']['runs'] == 8
    assert both['based_on']['m'] == pytest.approx(sum(a['based_on']['m'] for a in alone), abs=0.15)
    assert both['info']['gnss_delay_s'] == alone[1]['info']['gnss_delay_s']
    for name in ('ticks_per_m', 'antenna_offset_x', 'antenna_offset_y'):  # (ticks at their floor in all)
        assert values(both)[name]['sigma'] <= min(values(a)[name]['sigma'] for a in alone), name
    assert values(both)['antenna_offset_x']['sigma'] < max(values(a)['antenna_offset_x']['sigma'] for a in alone)
    errs = errors(m1, both)
    assert all(errs[n] < TARGETS[n] for n in TARGETS), errs
    assert both['ready'] and both['one_more_round'] == []


def test_recordings_with_other_settings_left_out(tmp_path):
    """A value taken between two drives: only the newest one evaluated, said which settings changed."""
    m0, m1 = one_mower(0), one_mower(1)
    m1.params = dict(m1.params, antenna_offset_x=-0.05)
    p0, p1 = (m.recording(str(tmp_path / ('%d.jsonl.gz' % m.seed))) for m in (m0, m1))
    result = evaluate([p0, p1])
    assert result['based_on']['recordings'] == 1
    assert result['warnings'][0] == '1 older recording left out: taken with other settings than the newest ' \
        '(antenna_offset_x)'
    assert dict(result, warnings=result['warnings'][1:]) == evaluate(p1)


def test_which_recordings_together():
    """The newest MAX_RECORDINGS by when they started, of them those since the settings last changed."""
    def rec(started, x=0.0, **more):
        return types.SimpleNamespace(header=dict({'source': 'mowbite-os', 'mode': 'program', 'started': started,
                                                  'params': dict.fromkeys(calibread.PARAMS, 1.0)}, **more),
                                     started=started) if not x else \
            types.SimpleNamespace(header=dict(rec(started).header, params=dict(
                dict.fromkeys(calibread.PARAMS, 1.0), antenna_offset_x=x)), started=started)
    said = []
    got = calib._together([rec(t) for t in (5, 1, 4, 3, 2, 6)], said)
    assert [r.started for r in got] == [3, 4, 5, 6] and said == ['6 recordings: the newest 4 evaluated']
    said = []
    got = calib._together([rec(1), rec(2, x=0.5), rec(3), rec(4)], said)
    assert [r.started for r in got] == [3, 4] and said[0].startswith('2 older recordings left out')
    said = []
    assert [r.started for r in calib._together([rec(1), rec(2, wheel_ticks=False)], said)] == [2]
    assert said == ['1 older recording left out: taken with other settings than the newest (wheel_ticks)']


def test_one_more_round(tmp_path, monkeypatch):
    """A value poor by at most MORE times what it needs: one more drive likely does; not where more data doesn't
    shrink sigma (the antenna's left and right turns apart), not one fit already. The Tron's of 28.11.; in a result
    (its target made tighter than the drive's sigma)."""
    path = one_mower(0, odometry='twist').recording(str(tmp_path / 'r.jsonl.gz'), header={'wheel_ticks': False})
    monkeypatch.setitem(calib.FLOOR, 'ticks_per_m', 0.0)  # (the drive's sigma under the floor)
    plain = values(evaluate(path))['ticks_per_m']
    unit, _, relative, limits, large = calib.VALUES['ticks_per_m']
    monkeypatch.setitem(calib.VALUES, 'ticks_per_m', (unit, 2 * plain['sigma'] / (1.2 * plain['value']), relative,
                                                      limits, large))
    result = evaluate(path)
    assert not result['ready'] and result['one_more_round'] == ['ticks_per_m']
    assert values(result)['ticks_per_m']['quality'] == 'poor'
    monkeypatch.undo()
    assert calib._more('ticks_per_m', 928.1, 5.73) and calib._more('antenna_offset_x', 0.063, 0.0101)
    assert not calib._more('antenna_offset_y', 0.026, 0.0173)
    assert not calib._more('antenna_offset_x', 0.063, 0.0101, fixed=0.0101)
    assert not calib._more('ticks_per_m', 928.1, 4.0) and not calib._more('ticks_per_m', 928.1, math.inf)



def test_fixed_not_counted(tmp_path, monkeypatch):
    """A value fixed on the mower (the header's fixed): skipped (no value, old kept, its own reason), neither for
    ready nor for one_more_round; the rest as without it."""
    m = one_mower(0)
    path = m.recording(str(tmp_path / 'r.jsonl.gz'))
    fixed = one_mower(0).recording(str(tmp_path / 'f.jsonl.gz'), header={'fixed': ['antenna_offset_y']})
    monkeypatch.setitem(calib.FLOOR, 'antenna_offset_y', 0.02)  # (left and right far apart: never fit)
    plain = evaluate(path)
    assert not plain['ready'] and values(plain)['antenna_offset_y']['quality'] == 'poor'
    result = evaluate(fixed)
    got = values(result)['antenna_offset_y']
    assert result['ready'] and 'antenna_offset_y' not in result['one_more_round']
    assert got['skipped'] and got['value'] is None and not got['ok'] and got['warning'] == calib.FIXED
    assert got['old'] == m.params['antenna_offset_y'] and got['sigma'] is None
    assert [v for v in result['values'] if v['name'] != 'antenna_offset_y'] == \
        [v for v in plain['values'] if v['name'] != 'antenna_offset_y']
    assert not [w for w in result['warnings'] if 'fixed' in w]
    assert evaluate(one_mower(0).recording(str(tmp_path / 'n.jsonl.gz'), header={'fixed': []})) == plain


def test_fixed_contradicted(tmp_path):
    """A fixed value the drive says is off by over 2 sigma: a warning with the estimate and its sigma."""
    m = one_mower(0)
    m.params = dict(m.params, antenna_offset_y=0.10)  # (the truth 0.02)
    result = evaluate(m.recording(str(tmp_path / 'r.jsonl.gz'), header={'fixed': ['antenna_offset_y']}))
    said = [w for w in result['warnings'] if w.startswith('antenna_offset_y is fixed at 0.1')]
    assert len(said) == 1, result['warnings']
    estimate, sigma = (float(x) for x in re.search(r'the drive says ([-0-9.]+) \+- ([0-9.]+) m', said[0]).groups())
    assert abs(estimate - 0.02) < 0.02 and 0 < sigma < 0.04 and abs(estimate - 0.10) > 2 * sigma
    assert values(result)['antenna_offset_y']['warning'] == calib.FIXED


def test_fixed_apart_is_other_settings(tmp_path):
    """Recordings with other values fixed are not evaluated together (SAME); none and [] are the same."""
    p0 = one_mower(0).recording(str(tmp_path / '0.jsonl.gz'))
    p1 = one_mower(1).recording(str(tmp_path / '1.jsonl.gz'), header={'fixed': ['antenna_offset_y']})
    result = evaluate([p0, p1])
    assert result['based_on']['recordings'] == 1
    assert result['warnings'][0] == '1 older recording left out: taken with other settings than the newest (fixed)'
    p2 = one_mower(1).recording(str(tmp_path / '2.jsonl.gz'), header={'fixed': []})
    assert evaluate([p0, p2])['based_on']['recordings'] == 2


@pytest.mark.parametrize('fixed, why', [
    (['antenna_offset_z'], 'fixed: antenna_offset_z is not a value'),
    ('antenna_offset_y', 'fixed is not a list'),
    ([1], 'fixed: 1 is not a value'),
])
def test_fixed_unknown(tmp_path, fixed, why):
    with pytest.raises(CalibError, match=why):
        calibread.read(written(tmp_path, header=dict(HEADER, fixed=fixed)))
    assert set(calibread.NAMES) == set(calib.VALUES)


def test_spinning_wheels(tmp_path):
    """MowBite OS starting a turn on the spot again (a stop, then its wheels turning without the body): their turn
    left out of the wheel distance, the antenna and the gyro's scale as without it."""
    errs = []
    for seed in range(2):
        m = one_mower(seed, stall=1.5)
        result = run(tmp_path, m)
        errs.append(errors(m, result))
        assert abs(result['info']['gyro_scale'] / m.gyro_scale - 1) < 0.005
    within(errs, always=list(TARGETS))

def test_cut_off(tmp_path, capsys):
    """Without the end line (its writer gone: ended, crashed, cut off in the middle of the stream or not) refused with
    why, no evaluation; interim (still recorded) and cut (asked for: OpenMower's node after a restart) read up to there,
    cut said so."""
    m = calibsim.program(0)
    path = m.recording(str(tmp_path / 'cut.jsonl.gz'), end=None, cut=60000)
    whole = m.recording(str(tmp_path / 'whole.jsonl.gz'), end=None)
    rec = calibread.read(path, unfinished=True)
    assert rec.cut and rec.end is None and not calibread.read(whole, unfinished=True).cut
    for refused in (lambda: calibread.read(path), lambda: calibread.read(whole), lambda: evaluate(path),
                    lambda: evaluate(whole), lambda: evaluate(rec)):
        with pytest.raises(CalibError) as e:
            refused()
        assert str(e.value) == calibread.NO_END == \
            'no end line: the recording stops in the middle (its writer ended before it), not evaluated'
    assert calib.main([path]) == 1 and json.loads(capsys.readouterr().out) == {'error': calibread.NO_END}
    result = evaluate(path, cut=True)
    assert any(w.startswith('the recording stops in the middle') for w in result['warnings'])
    assert not [w for w in evaluate(path, interim=True)['warnings'] if w.startswith('the recording stops')]
    assert calib.main(['--cut', path]) == 0 and json.loads(capsys.readouterr().out)['values']


def test_imu_frame_not_base_link(tmp_path):
    m = calibsim.program(0, imu_frame='imu_link')
    v = values(run(tmp_path, m))
    assert v['imu_roll']['value'] is None and 'not in base_link' in v['imu_roll']['warning']
    assert v['ticks_per_m']['ok']


def test_quality_and_limits():
    entry = calib._entry('ticks_per_m', 2000.0, 4.0, 2025.0, None)
    assert entry['quality'] == 'good' and entry['ok'] and entry['value'] == 2000.0 and entry['warning'] is None
    assert calib._entry('ticks_per_m', 2000.0, 8.0, 2025.0, None)['quality'] == 'fair'
    poor = calib._entry('ticks_per_m', 2000.0, 12.0, 2025.0, None)
    assert poor['quality'] == 'poor' and poor['value'] is None and poor['warning'].startswith('too uncertain')
    assert calib._entry('ticks_per_m', 2500.0, 4.0, 2025.0, None)['warning'].startswith('large change from 2025')
    out = calib._entry('antenna_offset_y', 0.35, 0.002, 0.0, None)
    assert out['value'] == 0.35 and not out['ok'] and out['warning'].startswith('out of range')


def test_limits_given(tmp_path, capsys):
    """An IMU that sits steep from the works (0.079 rad, here 0.095): out of the fixed limits and never ready, within
    those given ready; the other values, and with limits the value is within anyway, as without. Two recordings
    together, and python3 -m, the same."""
    limits = {'imu_pitch': [-0.008, 0.166]}
    paths = [one_mower(seed, imu=(0.01, 0.095)).recording(str(tmp_path / ('%d.jsonl.gz' % seed)), header={
        'imu': {'roll': 0.0, 'pitch': 0.079}}) for seed in (0, 1)]
    for given in (paths[0], paths):
        plain, result = evaluate(given), evaluate(given, limits=limits)
        assert not plain['ready'] and not values(plain)['imu_pitch']['ok']
        assert values(plain)['imu_pitch']['warning'].endswith('plausible -0.087 to 0.087')
        got = values(result)['imu_pitch']
        assert result['ready'] and got['ok'] and got['warning'] is None and got['old'] == 0.079
        assert got['value'] == pytest.approx(0.095, abs=TARGETS['imu_pitch'])
        assert dict(plain, ready=True, values=None) == dict(result, values=None)
        assert [v for v in plain['values'] if v['name'] != 'imu_pitch'] == \
            [v for v in result['values'] if v['name'] != 'imu_pitch']
    tight = values(evaluate(paths[0], limits={'imu_roll': [0.05, 0.06], 'imu_pitch': [0.0, 0.09]}))
    assert tight['imu_roll']['warning'].endswith('plausible 0.05 to 0.06') and not tight['imu_roll']['ok']
    assert tight['imu_pitch']['warning'].endswith('plausible 0 to 0.09') and not tight['imu_pitch']['ok']
    assert calib.main(['--limits=' + json.dumps(limits)] + paths) == 0
    assert json.loads(capsys.readouterr().out) == json.loads(json.dumps(result))
    assert core.run_calib(paths, limits=limits) == json.loads(json.dumps(result))


def test_limits_checked():
    """core.calib_limits: the IMU's two as given, each may be missing, other names left out; else refused."""
    both = {'imu_roll': [-0.087, 0.087], 'imu_pitch': [0, 0.166]}
    assert core.calib_limits(both) == both and core.calib_limits({}) == {}
    assert core.calib_limits({'imu_pitch': [-0.008, 0.166], 'ticks_per_m': 'x'}) == {'imu_pitch': [-0.008, 0.166]}
    assert set(core.CALIB_LIMITED) <= set(calib.VALUES)
    for given in (None, [], 'x', {'imu_roll': None}, {'imu_roll': 0.1}, {'imu_roll': [0.1]}, {'imu_roll': [0, 1, 2]},
                  {'imu_roll': [0.1, 0.1]}, {'imu_roll': [0.1, -0.1]}, {'imu_roll': [False, True]},
                  {'imu_roll': ['0', '1']}, {'imu_roll': [math.nan, 1.0]}, {'imu_roll': [0.0, math.inf]},
                  {'imu_pitch': [None, 0.1], 'imu_roll': [0.0, 0.1]}):
        with pytest.raises(core.PlanningError, match='limits'):
            core.calib_limits(given)


HEADER = {'format': 'mowbite-calib/1', 'source': 'openmower', 'mode': 'joystick', 'started': 1.7e9,
          'params': {'ticks_per_m': 2025.0, 'wheel_distance_m': 0.3556, 'antenna_offset_x': -0.1,
                     'antenna_offset_y': 0.0}}


def written(tmp_path, *lines, header=HEADER, raw=None):
    text = raw if raw is not None else '\n'.join([json.dumps(header)] + list(lines)) + '\n'
    path = tmp_path / ('rec%d.jsonl.gz' % len(list(tmp_path.iterdir())))
    path.write_bytes(gzip.compress(text.encode() if isinstance(text, str) else text))
    return str(path)


@pytest.mark.parametrize('line, why', [
    ('{"t": 1, "k": "twist", "v": NaN, "w": 0}', 'not a number'),
    ('{"t": 1, "k": "twist", "v": Infinity, "w": 0}', 'not a number'),
    ('{"t": 1, "k": "twist", "v": 1e999, "w": 0}', 'out of range'),
    ('{"t": 1, "k": "twist", "v": 0.1}', 'w is not a number'),
    ('{"t": 1, "k": "twist", "v": true, "w": 0}', 'v is not a number'),
    ('{"t": 1, "k": "gps", "x": 0, "y": 0, "z": 0, "acc": 0.01, "fix": "rtk"}', 'fix must be one of'),
    ('{"t": 1, "k": "imu", "gx": {"a": 1}}', 'nested'),
    ('[1, 2]', 'not an object'),
    ('{"t": 1, "k": "twist", "v": 0, "w": 0, "x": "' + 'a' * 5000 + '"}', 'longer than'),
    ('{"t": 1, "k": "phase", "name": "dance", "edge": "start"}', 'phase name or edge'),
    ('{"t": 1}', 'no kind'),
    ('{"t": 12345678901234567890, "k": "cmd", "v": 0, "w": 0}', 'integer too long'),
    ('[' * 2000 + ']' * 2000, 'line 2'),
])
def test_reader_refuses(tmp_path, line, why):
    with pytest.raises(CalibError, match=why):
        calibread.read(written(tmp_path, line))


@pytest.mark.parametrize('header, why', [
    (dict(HEADER, format='other/1'), 'not a mowbite-calib/1 recording'),
    (dict(HEADER, mode='drive'), 'mode must be one of'),
    (dict(HEADER, params={'ticks_per_m': 2025.0}), 'wheel_distance_m is not a number'),
    (dict(HEADER, basis={'ticks_per_m': 0, 'wheel_distance_m': 0.4}), 'ticks_per_m must be over 0'),
    (dict(HEADER, program={'a': {'b': {'c': 1}}}), 'nested deeper than 3'),
    (dict(HEADER, ticks_source='guessed'), 'ticks_source must be one of'),
])
def test_reader_refuses_header(tmp_path, header, why):
    with pytest.raises(CalibError, match=why):
        calibread.read(written(tmp_path, header=header))


def test_reader_limits_and_order(tmp_path, monkeypatch):
    path = written(tmp_path, '{"t": 2, "k": "cmd", "v": 0, "w": 0}', '{"t": 1, "k": "cmd", "v": 1, "w": 0}',
                   '{"t": 3, "k": "news", "text": "skipped"}', '{"t": 4, "k": "end", "why": "stop"}')
    rec = calibread.read(path)
    assert list(rec.columns['cmd']['t']) == [1.0, 2.0] and list(rec.columns['cmd']['v']) == [1.0, 0.0]
    assert rec.skipped == 1 and rec.end == {'t': 4.0, 'why': 'stop', 'reason': None} and not rec.cut
    with pytest.raises(CalibError, match='after the end line'):
        calibread.read(written(tmp_path, '{"t": 4, "k": "end", "why": "stop"}', '{"t": 5, "k": "cmd", "v": 0, "w": 0}'))
    monkeypatch.setattr(calibread, 'MAX_FILE', 10)
    with pytest.raises(CalibError, match='too big'):
        calibread.read(path)
    monkeypatch.setattr(calibread, 'MAX_FILE', 1 << 20)
    monkeypatch.setattr(calibread, 'MAX_LINES', 3)
    with pytest.raises(CalibError, match='too long'):
        calibread.read(path)
    plain = tmp_path / 'plain'
    plain.write_text('plain')
    with pytest.raises(CalibError, match='not gzip'):
        calibread.read(str(plain))
    with pytest.raises(CalibError, match='no header'):
        calibread.read(written(tmp_path, raw=''))


def test_no_odometry_or_rtk(tmp_path):
    end = '{"t": 99, "k": "end", "why": "stop"}'
    result = evaluate(written(tmp_path, '{"t": 1, "k": "imu", "gx": 0, "gy": 0, "gz": 0, "ax": 0, "ay": 0, "az": 9.8}',
                              end))
    assert not result['ready'] and all(v['warning'] == 'no odometry' for v in result['values'])
    path = written(tmp_path, *['{"t": %d, "k": "twist", "v": 0.2, "w": 0}' % t for t in range(1, 50)])
    assert evaluate(path, cut=True)['warnings'] == [
        'the recording stops in the middle (no end line): evaluated up to there',
        'no rotation: neither imu nor ticks lines']
    path = written(tmp_path, *['{"t": %d, "k": "twist", "v": 0.2, "w": 0}' % t for t in range(1, 50)] +
                   ['{"t": %d, "k": "imu", "gx": 0, "gy": 0, "gz": 0, "ax": 0, "ay": 0, "az": 9.8}' % t
                    for t in range(1, 50)] + [end])
    assert all(v['warning'] == 'no RTK fixed' for v in evaluate(path)['values'])


def test_cli(tmp_path, capsys):
    m = calibsim.program(1)
    path = m.recording(str(tmp_path / 'p.jsonl.gz'))
    assert calib.main([path]) == 0
    out = json.loads(capsys.readouterr().out)
    assert out['ready'] and len(out['values']) == 6
    assert calib.main([written(tmp_path, '{"t": 1, "k": "twist", "v": NaN, "w": 0}')]) == 1
    assert 'not a number' in json.loads(capsys.readouterr().out)['error']
    assert calib.main([]) == 2 and calib.main([path, '--fast']) == 2
    assert calib.main([path, '--limits={}', '--limits={}']) == 2


def test_record_lines():
    """A number not finite: null where it may be, else the line is left out (the reader would refuse the file)."""
    assert calibrecord.line('gps', 1.0, {'x': 1.23456, 'vh': math.nan, 'fix': 'fixed'}) == \
        '{"t":1.0,"k":"gps","x":1.2346,"vh":null,"fix":"fixed"}'
    assert calibrecord.line('twist', 1.0, {'v': math.inf, 'w': 0.0}) is None
    assert calibrecord.line('twist', math.nan, {'v': 0.1, 'w': 0.0}) is None


def test_record_counts_like_the_evaluation(tmp_path):
    """Counted as it comes from the gyro and the RTK track (OpenMower v2: its twist's w no rotation, only the twist's
    sign taken): a joystick drive's runs and turns about as the evaluation finds them, enough at its end and not before
    its last turn."""
    m = calibsim.joystick(2, odometry='v2-twist')
    rec = calibread.read(m.recording(str(tmp_path / 'j.jsonl.gz')))
    counts = calibrecord.Counts(calib.MIN['joystick'])
    enough_at = None
    for t, kind, *got in as_it_comes(rec):
        given(counts, t, kind, got)
        if enough_at is None and counts.enough():
            enough_at = t
    result = evaluate(rec)
    runs, m = counts.counted()
    assert runs == result['based_on']['runs'] == 7
    assert abs(m - result['based_on']['m']) < 2.0 and len(counts.turns[True]) == len(counts.turns[False]) == 3
    assert abs(sum(counts.turns[True]) / (2 * math.pi) - 3 * 1.05) < 0.1  # (2.1 pi each, the gyro a bit off)
    assert enough_at is not None and enough_at > rec.columns['twist']['t'][-1] - 60
    # the progress by the names of what the mode needs, all of it there (the stand at the start: 12 s less the ends)
    got, need = counts.progress(), calibrecord.needed('joystick')
    assert set(need) - {'run_m'} <= set(got) and got['turns_left'] == got['turns_right'] == 3
    assert all(got[name] >= least for name, least in need.items() if name != 'run_m'), (got, need)
    assert need == {'m': 20.0, 'runs': 4, 'run_m': 5.0, 'still_s': 10.0, 'turns_left': 3, 'turns_right': 3,
                    'rotation_left': 2.5, 'rotation_right': 2.5, 'tight_left': 2.0, 'tight_right': 2.0}


def test_record_counts_a_mow(tmp_path):
    """A mow's lanes and U-turns in arcs counted like the evaluation finds them."""
    m = calibsim.mow(0, lane_m=3.0, odometry='v2')
    rec = calibread.read(m.recording(str(tmp_path / 'm.jsonl.gz')))
    counts = calibrecord.Counts(calib.MIN['mow'])
    for t, kind, *got in as_it_comes(rec):
        given(counts, t, kind, got)
    turns = len(counts.turns[True]) + len(counts.turns[False])
    assert counts.counted()[0] >= 40 and turns >= 40 and counts.enough(), counts.progress()


def as_it_comes(rec, fixed=lambda t: True):
    """A recording's imu (t, 'imu', gz), twist (t, 'twist', v) and GNSS lines (t, 'gps', x, y, counts for the
    evaluation) in time order, the GNSS ones without RTK fixed where fixed(t) says so."""
    imu, twist, gps = rec.columns['imu'], rec.columns['twist'], rec.columns['gps']
    lines = [(float(t), 'imu', float(g)) for t, g in zip(imu['t'], imu['gz'])]
    lines += [(float(t), 'twist', float(v)) for t, v in zip(twist['t'], twist['v'])]
    lines += [(float(t), 'gps', float(x), float(y), bool(f == 0 and acc <= calibfit.RTK_ACC and fixed(t)))
              for t, x, y, f, acc in zip(gps['t'], gps['x'], gps['y'], rec.fixes, gps['acc'])]
    return sorted(lines, key=lambda line: (line[0], line[1]))


def given(counts, t, kind, got):
    if kind == 'imu':
        counts.imu(t, *got)
    elif kind == 'twist':
        counts.odometry(*got)
    else:
        counts.gps(t, *got)


def test_record_counts_only_with_rtk_fixed(tmp_path):
    """Without RTK fixed nothing counts (a mow begun in the dock: it waits for it); losing it drops what goes on (the
    run, the turn after the run before, the stand), what was counted stays."""
    rec = calibread.read(calibsim.joystick(2, odometry='v2').recording(str(tmp_path / 'j.jsonl.gz')))

    def counted(fixed):
        counts = calibrecord.Counts(calib.MIN['joystick'])
        for t, kind, *got in as_it_comes(rec, fixed):
            given(counts, t, kind, got)
        return counts.progress()

    full = counted(lambda t: True)
    assert counted(lambda t: False) == {k: 0 if isinstance(v, int) else 0.0 for k, v in full.items()}
    t0, t1 = float(rec.columns['twist']['t'][0]), float(rec.columns['twist']['t'][-1])
    late = counted(lambda t: t > t0 + 0.5 * (t1 - t0))  # (fixed from halfway on)
    assert 0 < late['runs'] < full['runs'] and late['m'] < full['m'] and late['still_s'] < full['still_s']
    gap = counted(lambda t: not t0 + 0.4 * (t1 - t0) < t < t0 + 0.45 * (t1 - t0))  # (lost for a while)
    assert gap['runs'] < full['runs'] or gap['turns'] < full['turns']
    assert all(gap[k] <= full[k] for k in full)


def test_record_counts_the_stands():
    """Standing counts like the evaluation's stands (STAND_S s at least, STAND_TRIM off each end), the one going on
    too; RTK's noise standing doesn't move it, the gyro turning does; without them it isn't enough."""
    counts = calibrecord.Counts(dict(calib.MIN['joystick'], runs=0, m=0.0, turns=0, rotation=0.0, antenna=0.0))
    noise = [(0.003 * math.sin(k), 0.003 * math.cos(1.7 * k)) for k in range(400)]

    def at(t, x=0.0, gz=0.0, v=0.0):
        counts.imu(t, gz)
        counts.odometry(v)
        counts.gps(t, x + noise[int(t * 10) % 400][0], noise[int(t * 10) % 400][1], True)

    for k in range(126):  # (12.5 s still, then moving)
        at(k * 0.1)
    assert counts.still_s() == pytest.approx(11.0) and counts.enough()
    for k in range(10):
        at(12.6 + k * 0.1, 0.2 * (k + 1) * 0.1, v=0.2)
    for k in range(25):  # (2.5 s: too short for a stand)
        at(13.6 + k * 0.1, 0.2)
    for k in range(40):  # (4 s turning on the spot: no stand)
        at(16.1 + k * 0.1, 0.2, gz=0.3)
    at(20.1, 0.4, v=0.2)
    at(20.2, 0.6, v=0.2)
    assert counts.progress()['still_s'] == 11.0
    assert not calibrecord.Counts(calib.MIN['joystick']).enough()


def test_tacho():
    """OpenMower's tacho as ticks lines: a pair once both sides are new, wrapping both ways, the right mirrored, a jump
    (an ESC started again) left out."""
    tacho = calibrecord.Tacho()
    top = 1 << 32
    assert tacho.add('l', top - 2) is None and tacho.add('l', top - 1) is None
    assert tacho.add('r', 3) == (1, 0)
    assert tacho.add('r', top - 5) is None  # (right: 8 down is 8 on)
    assert tacho.add('l', 4) == (6, 8)
    assert tacho.add('l', 1) is None and tacho.add('r', top - 2) == (3, 5)  # (backwards)
    assert tacho.add('l', 1000000) is None and tacho.add('r', top - 2) == (3, 5)  # (a jump)
    assert tacho.add('r', top - 12) is None and tacho.add('l', 1000010) == (13, 15)


def test_recorder(tmp_path, monkeypatch):
    rec = calibrecord.Recorder(str(tmp_path / 'calib'))
    params = {'ticks_per_m': 2025.0, 'wheel_distance_m': 0.3556, 'antenna_offset_x': -0.1, 'antenna_offset_y': 0.0}
    with pytest.raises(calibrecord.Refused, match='mode must be one of'):
        rec.start('program', params, 'base_link', 'x', 100.0)
    rec.start('joystick', params, 'base_link', 'x', 100.0)
    with pytest.raises(calibrecord.Refused, match='recorded already'):
        rec.start('joystick', params, 'base_link', 'x', 100.0)
    rec.add('twist', 100.5, v=0.2, w=0.0)
    rec.add('gps', 100.6, x=1.0, y=2.0, z=0.0, acc=0.01, fix='fixed', vh=None, mh=None, ve=None, vn=None)
    assert rec.tick(101.0) is None
    rec.flush()
    got = calibread.read(rec.path, unfinished=True)  # (read while it's written: cut off there)
    assert got.cut and list(got.columns['gps']['x']) == [1.0] and got.params == params
    with pytest.raises(CalibError, match='^no end line'):  # (as it stands when its writer is ended now)
        calibread.read(rec.path)
    assert rec.tick(100.0 + calibrecord.LIMIT_S['joystick']) == ('time', None)
    monkeypatch.setattr(calibrecord, 'MAX_BYTES', 1)
    assert rec.tick(102.0) == ('size', None)
    assert rec.end('size', 103.0) is None and not rec.recording
    rec.add('twist', 104.0, v=0.2, w=0.0)  # (after the end: dropped)
    got = calibread.read(rec.path)
    assert not got.cut and got.end['why'] == 'size' and list(got.columns['twist']['t']) == [100.5]
    with open(rec.result, 'w') as f:
        f.write('{}')
    monkeypatch.setattr(calibrecord, 'FREE', 1 << 60)
    with pytest.raises(calibrecord.Refused, match='MB free'):
        rec.start('mow', params, 'base_link', 'x', 200.0)
    monkeypatch.setattr(calibrecord, 'FREE', 0)
    rec.start('mow', params, 'base_link', 'x', 200.0)  # (the one before gone, its result too)
    rec.flush()
    assert not os.path.exists(rec.result) and calibread.read(rec.path, unfinished=True).columns['twist']['t'].size == 0
    assert rec.end('stop', 201.0) is None


def test_tilt_needs_stands_to_tell_it_from_the_ground(tmp_path):
    """A recording too short to tell the IMU's tilt from the ground's (one place stood on in two headings: no stand
    left over to see the noise by): roll and pitch not ok, saying why (they were 'good' on noise taken as the floor)."""
    m = calibsim.Mower(0, source='mowbite-os', mode='program', basis=(1000.0, 0.40), ticks=1000.0,
                       wheel_distance=0.40, antenna=(-0.1, 0.0),
                       params={'ticks_per_m': 1000.0, 'wheel_distance_m': 0.40, 'antenna_offset_x': -0.1,
                               'antenna_offset_y': 0.0})
    m.stand(10)
    m.line(3.0, 0.2, 0.1)
    m.stand(5)
    m.spin(3 * math.pi, 0.3)
    m.stand(5)
    m.line(3.0, 0.2, 0.1)
    path = str(tmp_path / 'short.jsonl.gz')
    m.recording(path)
    got = values(evaluate(path))
    for name in ('imu_roll', 'imu_pitch'):
        assert not got[name]['ok'] and got[name]['quality'] != 'good'


def test_a_broken_recording_is_a_calib_error(tmp_path):
    """A recording broken in the middle (100 bytes of it overwritten) is no recording: CalibError, whatever the
    gzip stream makes of it (zlib.error came through), never another exception."""
    import random
    path = str(tmp_path / 'good.jsonl.gz')
    calibsim.program(0).recording(path)
    data = open(path, 'rb').read()
    for k in range(60):
        rng = random.Random(k)
        at = rng.randrange(20, len(data) - 120)
        broken = data[:at] + bytes(rng.randrange(256) for _ in range(100)) + data[at + 100:]
        p = str(tmp_path / 'broken.jsonl.gz')
        with open(p, 'wb') as f:
            f.write(broken)
        try:
            calibread.read(p)
        except CalibError:
            pass
