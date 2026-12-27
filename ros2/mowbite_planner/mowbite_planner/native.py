"""The planner's inner loops in C++ (native/planner.cpp, built into libmowbite_native.so beside this file): the same
answers as the Python here to the bit, only sooner. Where it isn't built, doesn't load or is another version (LIB None)
the Python works everything out itself. MOWBITE_NATIVE=0 turns it off."""

import ctypes
import os
from array import array
from ctypes import POINTER, c_double, c_int32, c_int64, c_void_p
from itertools import chain
from typing import Optional, Sequence

import numpy

VERSION = 1
FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'libmowbite_native.so')

_D, _I = POINTER(c_double), POINTER(c_int64)
# what each function takes and answers
_CALLS = {
    'mb_steps_new': (c_void_p, [c_int32] * 3 + [c_void_p] * 6),
    'mb_steps_free': (None, [c_void_p]),
    'mb_tree_new': (c_void_p, [c_void_p] + [c_int64] * 4 + [c_int32] * 2 + [c_double, c_void_p, c_int64] +
                    [c_void_p] * 3),
    'mb_tree_free': (None, [c_void_p]),
    'mb_tree_grow': (None, [c_void_p] * 3 + [c_double, c_int64, _I]),
    'mb_tree_states': (None, [c_void_p, POINTER(c_void_p)]),
    'mb_tree_goals': (c_int64, [c_void_p] * 5 + [c_double, c_void_p, c_int64, c_void_p, c_void_p]),
    'mb_tree_first_in': (c_int64, [c_void_p, c_void_p, c_int64]),
    'mb_fits': (None, [c_void_p, c_int64, c_int64, c_void_p, c_int32, c_int32, c_void_p]),
    'mb_grid_in': (None, [c_void_p, c_int64, c_void_p, c_int64, c_void_p, c_int64, c_void_p]),
    'mb_body_new': (c_void_p, [c_void_p, c_int64, c_void_p, c_int32, c_void_p, c_int64] + [c_double] * 3),
    'mb_body_free': (None, [c_void_p]),
    'mb_body_fit': (None, [c_void_p, c_void_p, c_int64, c_void_p]),
    'mb_body_fitting': (c_int64, [c_void_p, c_void_p, c_int64]),
    'mb_body_turns': (c_int32, [c_void_p, c_double, c_double, c_void_p, c_int64, c_double, c_double, c_int32]),
    'mb_project': (None, [c_void_p, c_void_p, c_int64] + [c_double] * 5 + [_D]),
}


def _load(path: str) -> Optional[ctypes.PyDLL]:
    if os.environ.get('MOWBITE_NATIVE') == '0':
        return None
    try:
        lib = ctypes.PyDLL(path)  # (the interpreter's lock kept: no two threads in it at once)
        lib.mb_version.restype = c_int32
        if lib.mb_version() != VERSION:
            return None
        for name, (res, args) in _CALLS.items():
            call = getattr(lib, name)
            call.restype, call.argtypes = res, args
    except (OSError, AttributeError):
        return None
    return lib


LIB = _load(FILE)


def view(at: int, count: int, dtype) -> numpy.ndarray:
    """The count values at an address, not copied: only till who owns them changes them."""
    if not count:
        return numpy.zeros(0, dtype)
    kind = numpy.dtype(dtype)
    return numpy.frombuffer((ctypes.c_char * (count * kind.itemsize)).from_address(at), kind)


def edges(geom) -> Optional[numpy.ndarray]:
    """x1, y1, x2, y2 of every edge of a Polygon or MultiPolygon, None for anything else."""
    if geom.geom_type not in ('Polygon', 'MultiPolygon') or geom.is_empty:
        return None
    out = []
    for p in getattr(geom, 'geoms', [geom]):
        for ring in (p.exterior, *p.interiors):
            c = numpy.asarray(ring.coords)[:, :2]
            out.append(numpy.hstack([c[:-1], c[1:]]))
    return numpy.ascontiguousarray(numpy.vstack(out), float)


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
        if n:
            LIB.mb_body_fit(self.at, flat.buffer_info()[0], n, ctypes.addressof(ctypes.c_char.from_buffer(out)))
        return out

    def fitting(self, poses: Sequence) -> int:
        """At how many of poses before the first where it doesn't, -1 where that's not to say."""
        flat = array('d', chain.from_iterable(poses))
        return LIB.mb_body_fitting(self.at, flat.buffer_info()[0], len(poses))

    def turns(self, x: float, y: float, yaws: Sequence[float], back: Optional[Sequence[float]]) -> Optional[bool]:
        """Turning on the spot from each of yaws to the next anywhere from (x, y) to back from there (None: at each of
        yaws at (x, y) only), the body alone."""
        flat = array('d', yaws)
        got = LIB.mb_body_turns(self.at, x, y, flat.buffer_info()[0], len(flat), *(back or (0.0, 0.0)),
                                0 if back is None else 1)
        return None if got == 2 else bool(got)
