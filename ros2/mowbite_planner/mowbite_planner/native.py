"""The planner's inner loops in C++ (planner.cpp, built into libmowbite_native.so beside this file): the same answers as
the Python here to the bit, only sooner. Where it isn't built, doesn't load or is another version (LIB None) the Python
works everything out itself. MOWBITE_NATIVE=0 turns it off.

  native.py [folder]   builds it (into folder); where that fails it says so, no error: the planner goes without"""

import ctypes
import os
import shutil
import subprocess
import sys
import sysconfig
from array import array
from ctypes import POINTER, c_double, c_int32, c_int64, c_uint32, c_void_p, py_object
from itertools import chain
from typing import List, Optional, Sequence, Tuple

import numpy

VERSION = 7  # raised with every change of planner.cpp (what tells the code apart, remote.code_version, reads *.py only)
HERE, NAME = os.path.dirname(os.path.abspath(__file__)), 'libmowbite_native.so'
FILE = os.path.join(HERE, NAME)
FAR = 1e6  # m
# (no fused multiply-adds, no sincos() for sin() and cos(): other bits than Python's)
FLAGS = ('-std=c++14', '-O2', '-fPIC', '-shared', '-ffp-contract=off', '-fno-builtin-sin', '-fno-builtin-cos')

_D, _I = POINTER(c_double), POINTER(c_int64)
# what each function takes and answers
_CALLS = {
    'mb_steps_new': (c_void_p, [c_int32] * 3 + [c_void_p] * 6),
    'mb_steps_free': (None, [c_void_p]),
    'mb_tree_new': (c_void_p, [c_void_p] + [c_int64] * 4 + [c_int32] * 2 + [c_double, c_void_p, c_void_p, c_uint32,
                                                                                      c_int64] + [c_void_p] * 3),
    'mb_tree_free': (None, [c_void_p]),
    'mb_tree_grow': (None, [c_void_p] * 3 + [c_double, c_int64, _I]),
    'mb_tree_states': (None, [c_void_p, POINTER(c_void_p)]),
    'mb_tree_goals': (c_int64, [c_void_p] * 5 + [c_double, c_void_p, c_int64, c_void_p, c_void_p]),
    'mb_tree_first_in': (c_int64, [c_void_p, c_void_p, c_int64]),
    'mb_fits': (None, [c_void_p, c_void_p, c_int64, c_int64, c_void_p, c_int32, c_int32, c_void_p]),
    'mb_grid_in': (None, [c_void_p, c_int64, c_void_p, c_int64, c_void_p, c_int64, c_void_p]),
    'mb_body_new': (c_void_p, [c_void_p, c_int64, c_void_p, c_int32, c_void_p, c_int64] + [c_double] * 3),
    'mb_body_free': (None, [c_void_p]),
    'mb_body_fit': (None, [c_void_p, c_void_p, c_int64, c_void_p]),
    'mb_body_fitting': (c_int64, [c_void_p, c_void_p, c_int64]),
    'mb_body_turns': (c_int32, [c_void_p, c_double, c_double, c_void_p, c_int64, c_double, c_double, c_int32]),
    'mb_area_new': (c_void_p, [c_void_p, c_int64]),
    'mb_area_free': (None, [c_void_p]),
    'mb_area_has': (c_int32, [c_void_p, c_double, c_double]),
    'mb_area_way': (c_int32, [c_void_p, c_void_p, c_int64]),
    'mb_area_ways': (None, [c_void_p, c_double, c_double, c_void_p, c_int64, c_void_p]),
    'mb_area_meets': (c_int32, [c_void_p, c_void_p, c_int64]),
    'mb_area_near': (None, [c_void_p, c_void_p, c_int64, c_double, c_void_p]),
    'mb_order': (None, [c_int32] + [c_void_p] * 4 + [c_int64, c_void_p, c_void_p]),
    'mb_near': (None, [c_void_p, c_int64, c_int64, c_void_p, c_int64, c_double, c_void_p, c_void_p]),
    'mb_drive_step': (c_int32, [c_void_p] * 3 + [c_int32, c_double, c_int32] + [c_double] * 4 + [_D]),
    'mb_project': (None, [c_void_p, c_void_p, c_int64] + [c_double] * 5 + [_D]),
    'mb_rounded': (c_int64, [c_void_p, c_void_p, c_void_p, c_int64, c_double, c_void_p]),
    'mb_chamfer': (c_int64, [c_void_p, c_void_p, c_void_p, c_int64, c_int64, c_double]),
    'mb_turning': (None, [c_void_p, c_int64] + [c_double] * 3 + [c_void_p]),
    'mb_python': (c_int32, []),
}
# those that make or read Python's lists (POSES), there where it's built for the Python that runs
_POSES = {
    'mb_arc': (py_object, [py_object] + [c_double] * 5 + [c_int64]),
    'mb_straight': (py_object, [py_object] + [c_double] * 5 + [c_int64]),
    'mb_extend': (py_object, [py_object, py_object, c_double]),
    'mb_body_fits': (py_object, [c_void_p, py_object]),
    'mb_body_fitting_of': (c_int64, [c_void_p, py_object]),
    'mb_area_way_of': (c_int32, [c_void_p, py_object]),
}


def _load(path: str) -> Optional[ctypes.PyDLL]:
    if os.environ.get('MOWBITE_NATIVE') == '0':
        return None
    try:
        lib = ctypes.PyDLL(path)  # (the interpreter's lock kept: no two threads in it at once)
        lib.mb_version.restype = c_int32
        if lib.mb_version() != VERSION:
            return None
        for calls in (_CALLS, _POSES):
            if calls is _POSES and not _python(lib):
                break
            for name, (res, args) in calls.items():
                call = getattr(lib, name)
                call.restype, call.argtypes = res, args
    except (OSError, AttributeError):
        return None
    return lib


def _python(lib: ctypes.PyDLL) -> bool:
    return lib.mb_python() == sys.hexversion >> 16


LIB = _load(FILE)
POSES = LIB if LIB is not None and _python(LIB) else None


def build(folder: str = HERE) -> str:
    """Builds planner.cpp into folder: '' or why that didn't work (what was there before stays then)."""
    cxx = os.environ.get('CXX') or next((c for c in ('c++', 'g++', 'clang++') if shutil.which(c)), None)
    if cxx is None:
        return 'no C++ compiler'
    into, why = os.path.join(folder, NAME), ''
    # (the C++ library linked in where there is one to: an image may come without)
    for more in (('-static-libstdc++', '-static-libgcc'), ()):
        try:
            done = subprocess.run([cxx, *FLAGS, *more, '-I' + sysconfig.get_paths()['include'],
                                   os.path.join(HERE, 'planner.cpp'), '-o', into + '.new'],
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=600)
            why = done.stdout.decode(errors='replace')[-2000:] or 'it failed' if done.returncode else \
                '' if _load(into + '.new') is not None else 'built, but it does not load'
        except (OSError, subprocess.SubprocessError) as e:
            why = str(e)
        if not why:
            os.replace(into + '.new', into)
            return ''
    if os.path.exists(into + '.new'):
        os.remove(into + '.new')
    return why


def view(at: int, count: int, dtype) -> numpy.ndarray:
    """The count values at an address, not copied: only till who owns them changes them."""
    if not count:
        return numpy.zeros(0, dtype)
    kind = numpy.dtype(dtype)
    return numpy.frombuffer((ctypes.c_char * (count * kind.itemsize)).from_address(at), kind)


def edges(geom) -> Optional[numpy.ndarray]:
    """x1, y1, x2, y2 of every edge of a Polygon or MultiPolygon, None for anything else (or as far out as FAR)."""
    if geom.geom_type not in ('Polygon', 'MultiPolygon') or geom.is_empty:
        return None
    out = []
    for p in getattr(geom, 'geoms', [geom]):
        for ring in (p.exterior, *p.interiors):
            c = numpy.asarray(ring.coords)[:, :2]
            out.append(numpy.hstack([c[:-1], c[1:]]))
    got = numpy.ascontiguousarray(numpy.vstack(out), float)
    return got if (abs(got) < FAR).all() else None


class Area:
    """An area asked about points and ways in it: 1 (in it), 0 or 2 (too close to its edges to say, GEOS has to)."""

    def __init__(self, geom) -> None:
        self.at, self.free = None, LIB.mb_area_free
        sides = edges(geom) if hasattr(geom, 'geom_type') else geom
        if sides is not None:
            self.at = LIB.mb_area_new(sides.ctypes.data, len(sides))

    @classmethod
    def along(cls, lines: Sequence) -> Optional['Area']:
        """Of lines ((x, y), one after the other) in place of an area's edges, for near() alone."""
        if LIB is None:
            return None
        ways = [numpy.array(line, float).reshape(-1, 2) for line in lines]
        sides = numpy.ascontiguousarray(numpy.vstack([numpy.hstack([w[:-1], w[1:]]) for w in ways] or
                                                     [numpy.zeros((0, 4))]))
        return cls.of(sides) if len(sides) and (abs(sides) < FAR).all() else None

    @classmethod
    def of(cls, geom) -> Optional['Area']:
        """None where it isn't built or can't take geom."""
        got = cls(geom) if LIB is not None else None
        return got if got is not None and got.at is not None else None

    def __del__(self) -> None:
        if self.at is not None:
            self.free(self.at)

    def has(self, x: float, y: float) -> int:
        return LIB.mb_area_has(self.at, x, y)

    def way(self, pts: Sequence) -> int:
        """The way along pts ((x, y), one after the other)."""
        if POSES is not None:
            return POSES.mb_area_way_of(self.at, pts)
        flat = array('d', chain.from_iterable(pts))
        return LIB.mb_area_way(self.at, flat.buffer_info()[0], len(pts)) if len(flat) == 2 * len(pts) else 2

    def meets(self, pts: Sequence) -> int:
        """Whether any of the way along pts lies in it."""
        flat = array('d', chain.from_iterable(pts))
        return LIB.mb_area_meets(self.at, flat.buffer_info()[0], len(pts)) if len(flat) == 2 * len(pts) else 2

    def near(self, pts: Sequence, r: float) -> bytearray:
        """For each of pts whether it's within r of its edges."""
        flat, out = array('d', chain.from_iterable(pts)), bytearray(len(pts))
        if len(flat) != 2 * len(pts):
            raise ValueError('points are (x, y)')
        if pts:
            LIB.mb_area_near(self.at, flat.buffer_info()[0], len(pts), r,
                             ctypes.addressof(ctypes.c_char.from_buffer(out)))
        return out

    def ways(self, p: Sequence[float], others: Sequence) -> Optional[bytearray]:
        """The straight ways from p to each of others."""
        flat, out = array('d', chain.from_iterable(others)), bytearray(len(others))
        if len(flat) != 2 * len(others):
            return None
        LIB.mb_area_ways(self.at, p[0], p[1], flat.buffer_info()[0], len(others),
                         ctypes.addressof(ctypes.c_char.from_buffer(out)))
        return out


class Body:
    """The body (and the blade) checked against the space at poses (footprint.Footprint): True, False or None where
    it's too close to touching to say, GEOS has to then."""

    def __init__(self, space, corners: Sequence, blade) -> None:
        self.at, self.free = None, LIB.mb_body_free  # (free: LIB is gone already as the interpreter ends)
        sides, zone = edges(space), None if blade is None else edges(blade.zone)
        if sides is None or blade is not None and zone is None:
            return
        flat = array('d', chain.from_iterable(corners))
        self.at = LIB.mb_body_new(sides.ctypes.data, len(sides), flat.buffer_info()[0], len(corners),
                                  None if zone is None else zone.ctypes.data, 0 if zone is None else len(zone),
                                  *((0.0, 0.0, 0.0) if blade is None else (blade.ahead, blade.left, blade.turn)))

    @classmethod
    def of(cls, space, corners: Sequence, blade) -> Optional['Body']:
        """None where it isn't built or can't take the space."""
        got = cls(space, corners, blade) if LIB is not None else None
        return got if got is not None and got.at is not None else None

    def __del__(self) -> None:
        if self.at is not None:
            self.free(self.at)

    def fit(self, poses: Sequence) -> bytearray:
        """For each (x, y, yaw) 1 (it fits), 0 or 2 (not to say)."""
        n, out = len(poses), bytearray(len(poses))
        flat = array('d', chain.from_iterable(poses))
        if n and len(flat) != 3 * n:
            raise ValueError('poses are (x, y, yaw)')
        if n:
            LIB.mb_body_fit(self.at, flat.buffer_info()[0], n, ctypes.addressof(ctypes.c_char.from_buffer(out)))
        return out

    def fits(self, poses: Sequence) -> Optional[List[bool]]:
        """The same as True and False, None where it's not to say of one of them (or not built for this Python)."""
        return POSES.mb_body_fits(self.at, poses) if POSES is not None else None

    def chamfer(self, area: 'Area', ways: numpy.ndarray, first: int, step: float) -> int:
        """The first of the straight ways (x, y, x, y) from first on that it may fit on in area (trace._chamfer)."""
        return LIB.mb_chamfer(self.at, area.at, ways.ctypes.data, first, len(ways), step)

    def fitting(self, poses: Sequence) -> int:
        """At how many of poses before the first where it doesn't, -1 where that's not to say."""
        if POSES is not None:
            return POSES.mb_body_fitting_of(self.at, poses)
        flat = array('d', chain.from_iterable(poses))
        if len(flat) != 3 * len(poses):
            raise ValueError('poses are (x, y, yaw)')
        return LIB.mb_body_fitting(self.at, flat.buffer_info()[0], len(poses))

    def rounded(self, area: 'Area', tries: Sequence, step: float) -> Tuple[int, bool]:
        """The first of the tries (x, y, yaw, x, y, yaw, radius, turning at most) whose way (maneuvers.dubins' with
        loops False) it fits on in area (how many there are: none), False where that's too close to say."""
        flat, sure = array('d', chain.from_iterable(tries)), ctypes.c_int32()
        if len(flat) != 8 * len(tries):
            raise ValueError('tries are two poses, a radius and an angle')
        return LIB.mb_rounded(self.at, area.at, flat.buffer_info()[0], len(tries), step, ctypes.addressof(sure)), \
            bool(sure.value)

    def turns(self, x: float, y: float, yaws: Sequence[float], back: Optional[Sequence[float]]) -> Optional[bool]:
        """Turning on the spot from each of yaws to the next anywhere from (x, y) to back from there (None: at each of
        yaws at (x, y) only), the body alone."""
        flat = array('d', yaws)
        got = LIB.mb_body_turns(self.at, x, y, flat.buffer_info()[0], len(flat), *(back or (0.0, 0.0)),
                                0 if back is None else 1)
        return None if got == 2 else bool(got)


if __name__ == '__main__':
    WHY = build(*sys.argv[1:2])
    print(f'mowbite_planner: the C++ is not built, planning in Python only: {WHY}' if WHY else
          'mowbite_planner: the C++ is built')
