"""mower_logic's wait for its plan (deadline.py): when a simpler plan is due, when none, and what's simpler."""

import os
import sys
import threading
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from mowbite_planner import core, deadline, progress  # noqa: E402
from mowbite_planner.config import PlannerConfig  # noqa: E402


@pytest.mark.parametrize('home,simple', [(None, deadline.SIMPLE_AFTER), (40.0, 40.0),
                                         (deadline.SIMPLE_AFTER + 50.0, deadline.SIMPLE_AFTER)])
def test_deadline(home, simple):
    now = [1000.0]
    d = deadline.Deadline(lambda: now[0])
    if home is not None:
        now[0] += home
        d.call_home()
        now[0] += 1.0
        d.call_home()  # (again: the first counts)
    none = simple + deadline.SIMPLE_WAIT
    for t, want in ((simple - 0.1, (False, False)), (simple, (True, False)), (none - 0.1, (True, False)),
                    (none, (True, True))):
        now[0] = 1000.0 + t
        if home is None or t >= home:
            assert (d.simple(), d.over()) == want
    assert not d.over(1.0) and (d.take(), d.take()) == (True, False)


def test_simpler_keeps_what_keeps_the_mower_in():
    cfg = PlannerConfig(lane_spacing_mode='auto', angle_strategy='optimal', route_order='optimized', edges='hard',
                        edge_margin=0.07, spin_margin=0.03, robot_width=0.4, robot_front=0.43, robot_rear=0.14)
    got = deadline.simpler(cfg)
    changed = {n for n in PlannerConfig.names() if getattr(got, n) != getattr(cfg, n)}
    assert changed == {'lane_spacing_mode', 'angle_strategy', 'route_order', 'mop_up'}
    assert deadline.simpler(got) == got and got.body_fit


def test_stops_nested():
    """A planning in one stoppable in another ends by either."""
    for outer, inner in ((True, False), (False, True)):
        with progress.stoppable(lambda: outer), progress.stoppable(lambda: inner):
            with pytest.raises(progress.Stopped):
                progress.check()
    with progress.stoppable(lambda: False), progress.stoppable(lambda: False):
        progress.check()


def test_worker_late():
    """Whoever waits no longer (late): Late, a job not begun yet is dropped; its own TimeoutError is its own."""
    worker, go, ran = core.Worker(), threading.Event(), []
    first = threading.Thread(target=worker.run, args=(core.MOWER, go.wait, 20.0))
    first.start()
    time.sleep(0.05)
    with pytest.raises(core.Late):
        worker.submit(core.MOWER, ran.append, 1, late=lambda: True)
    assert worker.waiting()[0] == 0
    go.set()
    first.join()

    def fails():
        raise TimeoutError('its own')
    with pytest.raises(TimeoutError, match='its own'):
        worker.submit(core.MOWER, fails, late=lambda: False)
    assert worker.submit(core.MOWER, lambda: 5, late=lambda: False) == (5, False) and ran == []
