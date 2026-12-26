"""How long OpenMower's mower_logic waits for a plan. It asks with no time limit of its own and stands there meanwhile,
the blade off; called home it drives there once it's answered. A failed call ends its whole job as if it were mowed, an
answer without paths leaves that area out, one with paths it has been called home for it doesn't begin, the area stays
to mow. So SIMPLE_AFTER s after it asked, or as it's called home, a simpler plan (simpler) instead of the one that isn't
done, SIMPLE_WAIT s later none."""

import threading
import time
from typing import Callable, Optional

from .config import PlannerConfig

# s: real gardens take 86 s at most on a Raspberry Pi CM4, the simpler plan a third to a fifth of it
SIMPLE_AFTER = 300.0
SIMPLE_WAIT = 120.0
# s more till it's answered without the planning having ended (it stops at its next step)
LATE = 10.0


class Deadline:
    """One request of mower_logic's, from now on."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self.clock, self.began = clock, clock()
        self.home: Optional[float] = None
        self.lock, self.taken = threading.Lock(), False

    def call_home(self) -> None:
        """The mower's called home."""
        if self.home is None:
            self.home = self.clock()

    def _simple_from(self) -> float:
        after = self.began + SIMPLE_AFTER
        return after if self.home is None else min(after, self.home)

    def simple(self) -> bool:
        """Whether it's time for the simpler plan."""
        return self.clock() >= self._simple_from()

    def over(self, more: float = 0.0) -> bool:
        """Whether it's time to answer without one (more s ago)."""
        return self.clock() >= self._simple_from() + SIMPLE_WAIT + more

    def take(self) -> bool:
        """Whether whoever asks answers it: the first to."""
        with self.lock:
            first, self.taken = not self.taken, True
        return first


def simpler(cfg: PlannerConfig) -> PlannerConfig:
    """cfg for a plan that's there sooner: one lane spacing, nothing mowed up after the lanes, one lane direction and
    the areas' parts in the nearest order. What keeps the body and the blade in is as in cfg."""
    return cfg.with_overrides({'lane_spacing_mode': 'fixed', 'mop_up': False, 'route_order': 'nearest',
                               'angle_strategy': 'longest_edge' if cfg.angle_strategy == 'optimal' else
                               cfg.angle_strategy})
