"""The search's tree (nooks.py): the states got to from some on, the cheapest first, and the steps between them; in C++
where it's built (native.py)."""

import ctypes
import math
from typing import Any, List, Optional, Tuple

import numpy

from . import native
from .progress import check

HEADINGS = 72
KEY = 2  # a state stands for KEY cells either way
BUCKET = 0.04  # m of cost looked at at once
GROWN = 200000  # states grown at once at most (in C++, between looks at whether the planning is stopped)

State = Tuple[float, float, int]  # cells, heading


class Steps:
    """The steps from a state to the next, one after the other: x and y (cells) and the heading after each part of
    them by the heading before, the first and last part of each, how many and what each costs."""

    def __init__(self, ways: List[Tuple]) -> None:
        self.cost = numpy.array([w[0] for w in ways])
        self.dx, self.dy, self.to = (numpy.hstack([w[k] for w in ways]) for k in (1, 2, 3))
        self.parts = numpy.array([w[1].shape[1] for w in ways])
        self.last = numpy.cumsum(self.parts) - 1
        self.first = self.last - self.parts + 1
        self.native = None
        if native.LIB is not None:
            dx, dy = (numpy.ascontiguousarray(v, float) for v in (self.dx, self.dy))
            to, first, last = (numpy.ascontiguousarray(v, numpy.int32) for v in (self.to, self.first, self.last))
            self.free = native.LIB.mb_steps_free
            self.native = native.LIB.mb_steps_new(*dx.shape[:1], len(ways), dx.shape[1], *(v.ctypes.data for v in (
                dx, dy, to, self.cost, first, last)))

    def __del__(self) -> None:
        if getattr(self, 'native', None) is not None:
            self.free(self.native)


class Tree:
    """The states got to from some on, the cheapest first, grown as far as it's asked for: all of about the same cost
    at once."""

    def __init__(self, w: Any, steps: Steps, x, y, h) -> None:
        self.w, self.steps = w, steps
        self.seen = numpy.zeros(len(w.stuck), bool)
        none = numpy.full(len(x), -1)
        self.todo = {0: [(x, y, h, none, none, numpy.zeros(len(x)))]}
        self.next, self.last, self.size = 0, 0, 0  # the next cost to look at, the last there is any at
        self.kept: List[Tuple] = []
        self.off: Optional[numpy.ndarray] = None  # states the way to is no good after all

    @property
    def whole(self) -> bool:
        """Whether that's all there are."""
        return self.next > self.last

    def needs(self, cost: float) -> bool:
        """Whether there may be more up to cost (m) than so far."""
        return self.next <= min(self.last, cost / BUCKET)

    def states(self) -> Tuple:
        """x, y, heading, the state before, the step from there, cost of all so far."""
        if len(self.kept) > 1:
            self.kept = [tuple(numpy.concatenate(v) for v in zip(*self.kept))]
        return self.kept[0]

    def grow(self, cost: float) -> int:
        """All states up to cost (m): how many were looked at."""
        w, steps, (n, m), before = self.w, self.steps, self.w.shape, self.size
        while self.needs(cost):
            check()  # (a planning stopped from outside ends here, progress.stoppable)
            b, self.next = self.next, self.next + 1
            if b not in self.todo:
                continue
            x, y, h, par, by, cost_at = (numpy.concatenate(v) for v in zip(*self.todo.pop(b)))
            k = w.key(x, y, h)
            ids = numpy.arange(len(k), dtype=numpy.int32)
            w.first[k[::-1]] = ids[::-1]
            new = ~self.seen[k] & (w.first[k] == ids)  # (one a place and heading)
            x, y, h, par, by, cost_at, k = (v[new] for v in (x, y, h, par, by, cost_at, k))
            self.seen[k] = True
            ids = self.size + numpy.arange(len(k))
            self.size += len(k)
            # (small types: there are millions)
            self.kept.append((x, y, h.astype(numpy.int16), par.astype(numpy.int32), by.astype(numpy.int8), cost_at))
            xs, ys, hs = x[:, None] + steps.dx[h], y[:, None] + steps.dy[h], steps.to[h]
            cells = (hs * n + (xs + 0.5).astype(int)) * m + (ys + 0.5).astype(int)
            good = w.ok[cells]
            if w.turns is not w.ok:
                good[:, steps.first[1]:] = w.turns[cells[:, steps.first[1]:]]  # (the first step goes straight on)
            i, q = numpy.nonzero(numpy.logical_and.reduceat(good, steps.first, axis=1))
            j = steps.last[q]
            x2, y2, h2 = xs[i, j], ys[i, j], hs[i, j]
            fresh = ~self.seen[w.key(x2, y2, h2)]
            x2, y2, h2, i, q = (v[fresh] for v in (x2, y2, h2, i, q))
            c2 = cost_at[i] + steps.cost[q]
            h2, q = h2.astype(numpy.int16), q.astype(numpy.int8)
            into = numpy.maximum(numpy.rint(c2 / BUCKET).astype(int), b + 1)
            order = numpy.argsort(into, kind='stable')
            ends = numpy.nonzero(numpy.diff(into[order], append=-1))[0] + 1
            for lo, hi in zip([0] + ends.tolist(), ends.tolist()):
                o = order[lo:hi]
                self.todo.setdefault(int(into[o[0]]), []).append((x2[o], y2[o], h2[o], ids[i[o]], q[o], c2[o]))
            if len(order):
                self.last = max(self.last, int(into[order[-1]]))
        return self.size - before

    def cut(self, i: int, bad: int) -> None:
        """The way to i is no good at its state bad: neither to all it leads on to."""
        par = self.states()[3]
        chain = [i]
        while par[chain[-1]] >= 0:
            chain.append(int(par[chain[-1]]))
        passed = 0
        off = numpy.zeros(len(par), bool)
        for j in chain[-2::-1]:
            passed += self.steps.parts[self.states()[4][j]]
            if passed >= bad:
                off[j] = True
                break
        before = numpy.where(par >= 0, par, numpy.arange(len(par)))
        for _ in range(int(math.log2(len(par) + 1)) + 1):
            off |= off[before]
            before = before[before]
        if self.off is not None:
            off[:len(self.off)] |= self.off
        self.off = off

    def goals(self, w: Any) -> Tuple[numpy.ndarray, numpy.ndarray]:
        """The states that are goals (w.goal) there may be a way out from: which, and what each is worth."""
        x, y, h, par = self.states()[:4]
        worth = numpy.where((par >= 0) & ~w.stuck[w.key(x, y, h)], w.goal(x, y, h), 0.0)
        if self.off is not None:
            worth[:len(self.off)][self.off] = 0.0
        hit = numpy.nonzero(worth > 0)[0]
        return hit, worth[hit]

    def first_in(self, cells: numpy.ndarray, done: int) -> Optional[int]:
        """The first state in one of cells (of those from done on, none of the others is)."""
        x, y = (v[done:] for v in self.states()[:2])
        hit = cells[(x + 0.5).astype(int), (y + 0.5).astype(int)]
        return done + int(numpy.argmax(hit)) if hit.any() else None

    def way(self, i: int) -> List[State]:
        """The states from the start to state i, each step's parts in it."""
        x, y, h, par, by, _ = self.states()
        parts: List[List[State]] = []
        while par[i] >= 0:
            j = par[i]
            k = slice(self.steps.first[by[i]], self.steps.last[by[i]] + 1)
            parts.append([(float(x[j] + a), float(y[j] + b), int(c)) for a, b, c in zip(
                self.steps.dx[h[j], k], self.steps.dy[h[j], k], self.steps.to[h[j], k])])
            i = j
        return [(float(x[i]), float(y[i]), int(h[i]))] + [s for part in reversed(parts) for s in part]


class _NativeTree(Tree):
    """The same, grown and kept in C++ (native.LIB)."""

    def __init__(self, w: Any, steps: Steps, x, y, h) -> None:
        super().__init__(w, steps, x, y, h)
        self.todo.clear()
        w.trees += 1  # (its number, see queued)
        self.free = native.LIB.mb_tree_free
        x, y, h = (numpy.ascontiguousarray(v, t) for v, t in ((x, float), (y, float), (h, numpy.int64)))
        self.tree = native.LIB.mb_tree_new(steps.native, *w.shape, *w.size, HEADINGS, KEY, BUCKET, self.seen.ctypes.data,
                                           w.queued.ctypes.data, w.trees, len(x), *(v.ctypes.data for v in (x, y, h)))

    def __del__(self) -> None:
        if getattr(self, 'tree', None) is not None:
            self.free(self.tree)

    def states(self) -> Tuple:
        if not self.kept:  # (looked at anew after it has grown only)
            at = (ctypes.c_void_p * 6)()
            native.LIB.mb_tree_states(self.tree, at)
            kinds = float, float, numpy.int16, numpy.int32, numpy.int8, float
            self.kept = [tuple(native.view(p, self.size, t) for p, t in zip(at, kinds))]
        return self.kept[0]

    def grow(self, cost: float) -> int:
        w, before, state = self.w, self.size, (ctypes.c_int64 * 3)()
        while self.needs(cost):
            check()  # (a planning stopped from outside ends here, progress.stoppable)
            native.LIB.mb_tree_grow(self.tree, w.ok.ctypes.data, w.turns.ctypes.data, cost, GROWN, state)
            self.kept = []
            self.next, self.last, self.size = state
        return self.size - before

    def goals(self, w: Any) -> Tuple[numpy.ndarray, numpy.ndarray]:
        which, worth = numpy.empty(self.size, numpy.int64), numpy.empty(self.size)
        off = self.off if self.off is not None else numpy.zeros(0, bool)
        n = native.LIB.mb_tree_goals(self.tree, *(v.ctypes.data for v in (w.stuck, w.gain, w.mine, w.blade)), w.least,
                                     off.ctypes.data, len(off), which.ctypes.data, worth.ctypes.data)
        return which[:n], worth[:n]

    def first_in(self, cells: numpy.ndarray, done: int) -> Optional[int]:
        i = native.LIB.mb_tree_first_in(self.tree, cells.ctypes.data, done)
        return i if i >= 0 else None


def tree(w, steps: Steps, x, y, h) -> Tree:
    """The states (x, y, heading) got to from in w (nooks._Raster), none yet."""
    return (Tree if steps.native is None else _NativeTree)(w, steps, x, y, h)
