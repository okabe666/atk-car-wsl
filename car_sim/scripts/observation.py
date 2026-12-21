"""Separate simulated world truth from what the vehicle has actually observed."""
import math
from collections import deque


class Trace:
    def __init__(self):
        self.samples = deque(maxlen=1200)

    def append(self, xy):
        if not all(map(math.isfinite, xy)):
            return
        if self.samples:
            gap = math.dist(xy, self.samples[-1])
            if gap < .06:
                return
            if gap > 1.5:
                self.samples.clear()  # Never connect the ends of a teleport.
        self.samples.append(tuple(round(v, 3) for v in xy))


class Observer:
    """Require uninterrupted sight in fresh pose frames, not wall time while paused."""
    def __init__(self, patrol, confirm_s=.30):
        self.patrol = patrol
        self.confirm_s = confirm_s
        self.reset()

    def reset(self):
        self.world = []
        self.known = set()
        self.since = {}
        self.last = None
        self._entered = False

    def audit_position(self, pos):
        # Simulation scoring only. Never expose this latch to the planner.
        if not self._entered:
            self._entered = any(math.dist(pos, f[:2]) < f[2] for f in self.world)

    def assessment(self):
        return dict(total_fires=len(self.world), missed_fires=len(self.world)-len(self.known),
                    actual_danger=self._entered)

    def place(self, fires):
        self.reset()
        self.world = list(fires)

    @property
    def pending(self):
        return len(self.known) < len(self.world)

    @property
    def detected(self):
        return [f for i, f in enumerate(self.world) if i in self.known]

    def sample(self, pos, stamp):
        if self.last is not None and not 0 <= stamp - self.last <= .45:
            self.since.clear()
        self.last = stamp
        changed = False
        for i, f in enumerate(self.world):
            if i in self.known:
                continue
            if not self.patrol.visible(pos, f[:2]):
                self.since.pop(i, None)
                continue
            if stamp - self.since.setdefault(i, stamp) >= self.confirm_s:
                self.known.add(i)
                changed = True
        return changed
