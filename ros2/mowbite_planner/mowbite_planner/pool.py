"""The processes of their own that plan (set_workers): an area's plans round its slots by the edge at once, the plans of
callers on threads of their own at once, the same plans as in the caller's. Started fresh (spawn), not forked from a
process with threads of its own, at the lowest priority (POOL_NICE), gone with the process that started them. A planning
stopped from outside (progress.stoppable) ends the ones at its plans."""

import functools
import multiprocessing
import os
import threading
from concurrent.futures import Future, ProcessPoolExecutor, ThreadPoolExecutor, TimeoutError as FutureTimeout
from concurrent.futures.process import BrokenProcessPool
from typing import Any, Callable, Dict, List, Optional, Sequence

from .progress import Stopped, check

_WORKERS = 0
_POOL: Optional[ProcessPoolExecutor] = None
_POOL_LOCK = threading.Lock()
# the plans handed to the pool and not done yet (a stopped planning's: the processes end, _stop_pool), s between two
# looks whether a planning waiting for one is to stop
_HANDED: set = set()
STOP_POLL = 0.2
# the pool's processes plan at this nice (19: the lowest priority), what shares the computer with them keeps its time
# (MowBite OS's loops in the same container: 50 Hz ticks more than 5 ms late 14 -> 2-3 in 30 s, mkay1337 24.11.),
# planning takes as long where nothing else wants the CPU
POOL_NICE = 19


def set_workers(n: int) -> None:
    """Plans in up to n processes of their own from now on, 0 (the default): all in this one."""
    global _WORKERS, _POOL
    with _POOL_LOCK:
        if _POOL is not None and int(n) != _WORKERS:
            _POOL.shutdown()  # (it ends what it's at: not waiting, Python 3.8 complains when the pipes close)
            _POOL = None
        _WORKERS = max(0, int(n))


def _nice() -> None:  # (this thread's alone on Linux)
    try:
        os.nice(POOL_NICE)
    except OSError:  # (not allowed: as it is)
        pass


def beside(fn: Callable, items: Sequence) -> List[Any]:
    """[fn(item) for item in items], in as many threads as there are processes to plan in (in those themselves one after
    the other): for GEOS working long on geometries of one item alone (never on one another thread has too)."""
    if _WORKERS < 2 or len(items) < 2:
        return [fn(item) for item in items]
    with ThreadPoolExecutor(min(_WORKERS, len(items)), initializer=_nice) as threads:
        return list(threads.map(fn, items))


def _low() -> None:  # (each process of the pool as it starts)
    _nice()
    threading.Thread(target=_end_with_parent, daemon=True).start()


def _end_with_parent() -> None:
    """Ends this process when the one that started it is gone: killed (out of memory, say) it can't end them itself."""
    multiprocessing.parent_process().join()
    os._exit(1)


def _pool() -> Optional[ProcessPoolExecutor]:
    global _POOL
    with _POOL_LOCK:
        if _POOL is None and _WORKERS > 0:
            _POOL = ProcessPoolExecutor(_WORKERS, mp_context=multiprocessing.get_context('spawn'), initializer=_low)
        return _POOL


def _stop_pool() -> None:
    """A planning stopped: where the pool is still at its plans, its processes end at once (a new one when next
    asked)."""
    global _POOL
    with _POOL_LOCK:
        pool = _POOL
        if pool is None or all(f.done() for f in list(_HANDED)):
            return
        _POOL = None
    # (not Python 3.14's terminate_workers: it shuts the pool down first, a process may get by it then and plan on)
    for process in list((getattr(pool, '_processes', None) or {}).values()):
        process.terminate()
    pool.shutdown()  # (at once, they're gone; not waiting for its thread, Python 3.8's fails on the closed pipe)


def _drop(pool: ProcessPoolExecutor) -> None:
    """pool can't plan any more (broken or shut down): not asked again, a new one when next asked."""
    global _POOL
    with _POOL_LOCK:
        if _POOL is pool:
            _POOL = None
    pool.shutdown()


def later(fn: Callable, args: tuple, kw: Dict[str, Any]) -> 'Future':
    """fn(args, kw) in a process of the pool where there's one (a future of it), else at once; a broken pool is
    replaced (_drop)."""
    for _ in range(2):  # (one of its processes died meanwhile, or it's shut down: once more in a new one)
        pool = _pool()
        if pool is None:
            break
        try:
            future = pool.submit(fn, args, kw)
            _HANDED.add(future)
            future.add_done_callback(_HANDED.discard)
            return future
        except (BrokenProcessPool, RuntimeError):
            _drop(pool)
    check()
    done: Future = Future()
    try:
        done.set_result(fn(args, kw))
    except BaseException as e:  # noqa: BLE001 - handed on by result()
        done.set_exception(e)
    return done


def result(future: 'Future', fn: Callable, args: tuple, kw: Dict[str, Any]) -> Any:
    """later's result, Stopped where the planning waiting for it is to stop."""
    try:
        while True:
            try:
                return future.result(STOP_POLL)
            except FutureTimeout:
                check()
    except BrokenProcessPool:  # (a process of the pool died, say out of memory: in this one, the pool anew)
        check()
        with _POOL_LOCK:
            global _POOL
            _POOL = None
        return fn(args, kw)


def stops_pool(fn):
    """fn, the pool's processes ended where it's stopped while they're at its plans (_stop_pool)."""
    @functools.wraps(fn)
    def stoppable(*args, **kw):
        try:
            return fn(*args, **kw)
        except Stopped:
            _stop_pool()
            raise
    return stoppable
