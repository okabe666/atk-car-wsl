"""Warehouse line-of-sight coverage and safe, gain-driven observation stops."""
import math

import numpy as np

from drill_rules import EXIT
from route_grid import _RES, _X0, _Y0


NO_VIEWPOINT = '剩余区域未找到安全观测点'
_DOOR_Y = 10.45
_STALE = 300.0
_WARNING = 0.8
_MARGIN = 0.08  # Allow for a stop up to 7 cm short of its waypoint.


def _rectangles(blocked):
    """Losslessly coalesce identical horizontal runs on consecutive rows."""
    rects = []
    previous = {}
    for y, row in enumerate(blocked):
        current = {}
        edges = np.flatnonzero(np.diff(np.r_[False, row, False]))
        for left, right in edges.reshape(-1, 2):
            rect = previous.get((left, right))
            if rect is None:
                rect = [left, right, y, y+1]
                rects.append(rect)
            rect[3] = y+1
            current[left, right] = rect
        previous = current
    return np.asarray(rects, dtype=float).reshape(-1, 4).T


def _connected(mask, start):
    """Flood horizontal runs from EXIT; equivalent to no-corner-cut movement."""
    reached = np.zeros_like(mask)
    rows, cols = np.nonzero(np.diff(np.pad(mask, ((0, 0), (1, 1))), axis=1))
    runs = [[] for _ in range(len(mask))]
    for row, left, right in zip(rows[::2], cols[::2], cols[1::2]):
        runs[row].append((left, right))
    x, y = start
    queue = [(y, x, x+1)]
    while queue:
        row, lo, hi = queue.pop()
        if 0 <= row < len(mask):
            for a, b in runs[row]:
                if a < hi and b > lo and not reached[row, a]:
                    reached[row, a:b] = True
                    queue.extend(((row-1, a, b), (row+1, a, b)))
    return reached


def _shadows(axis, origin, lo, hi, left, right, width):
    """Project observer-facing edges onto scanlines behind them, in cell units.

    Every ray entering a closed rectangle crosses one of its two near faces.
    Include BOTH ends of each projected interval (supercover corner contacts).
    A difference array accumulates overlapping intervals without tracing rays.
    """
    face = np.where(lo > 0, lo, hi)
    ids = (lo > 0) | (hi < 0)
    ratio = axis[None, :] / face[ids, None]
    edge, line = np.nonzero(ratio >= 1.)
    k = ratio[edge, line]
    a = np.ceil(left[ids][edge]*k + origin - .5 - 1e-8).clip(0, width)
    b = np.floor(right[ids][edge]*k + origin + .5 + 1e-8).clip(0, width)
    offsets = line * (width+1)
    size = axis.size * (width+1)
    diff = (np.bincount(offsets + a.astype(np.intp), minlength=size) -
            np.bincount(offsets + b.astype(np.intp), minlength=size))
    return diff.cumsum().reshape(axis.size, width+1)[:, :-1] != 0


class Scout:
    def __init__(self, patrol):
        self.patrol = patrol
        self.grid = grid = patrol.grid
        h, w = grid.arr.shape
        self._xs, self._ys = grid.world(np.arange(w), np.arange(h))
        target = grid.walkable & (self._ys[:, None] < _DOOR_Y)
        self._cells = np.flatnonzero(target)
        self._index = np.full(target.shape, -1, np.int32)
        self._index.ravel()[self._cells] = np.arange(len(self._cells))
        self._walls = _rectangles(grid.arr < 250)
        self._since = np.full(len(self._cells), np.inf)
        self._seen = np.full(len(self._cells), -np.inf)
        self._view = np.empty(0, np.int32)
        self._stamp = None
        self._finished = False
        self._fires = None
        # Only choose() accesses the following planner state. No front-end
        # arrays are mutated by the worker, including during candidate warmup.
        self._candidates = None
        self._used = set()
        self._escape = None
        self._forecast = None

    def _visible(self, pos, margin=0.):
        if not self.patrol._free(pos):
            return np.empty(0, np.int32)
        x, y = pos
        radius = self.patrol.radius - margin
        cx, cy = round((x-_X0)/_RES, 10), round((y-_Y0)/_RES, 10)
        span = math.ceil(radius/_RES)
        x0, y0 = max(0, int(cx)-span), max(0, int(cy)-span)
        x1, y1 = int(cx)+span+1, int(cy)+span+1
        ids = self._index[y0:y1, x0:x1]
        h, w = ids.shape
        dx, dy = self._xs[x0:x1]-x, self._ys[y0:y1]-y
        visible = (ids >= 0) & (dy[:, None]**2 + dx**2 <= radius**2)
        # Inflating only the candidate visibility obstacles bounds the entire
        # line segment for every observer offset within the stopping error.
        pad = margin/_RES
        a, b, c, d = self._walls
        near = (a <= x1+pad) & (b >= x0-pad) & (c <= y1+pad) & (d >= y0-pad)
        l, r = a[near]-cx-pad, b[near]-cx+pad
        s, n = c[near]-cy-pad, d[near]-cy+pad
        if ((l <= 0) & (r >= 0) & (s <= 0) & (n >= 0)).any():
            # A pose exactly on an obstacle boundary needs the patrol's
            # endpoint tie-breaking. Normal driving has 45 cm clearance.
            if margin:
                return np.empty(0, np.int32)
            return np.array([ids[i, j] for i, j in zip(*np.nonzero(visible))
                             if self.patrol.visible(pos, self.grid.world(int(j+x0), int(i+y0)))], np.int32)
        visible &= ~_shadows(np.arange(h)+y0+.5-cy, cx-x0, s, n, l, r, w)
        visible &= ~_shadows(np.arange(w)+x0+.5-cx, cy-y0, l, r, s, n, h).T
        return ids[visible]

    def reset_window(self):
        """Break continuity on pause without discarding confirmed observations."""
        self._since.fill(np.inf)

    def view_only(self, pos):
        """Track the sensor during evacuation or pause; never grant coverage."""
        self.reset_window()
        self._view = self._visible(pos)

    def sample(self, pos, stamp):
        """Only fresh pose timestamps advance dwell time and observation age."""
        if not math.isfinite(stamp) or stamp == self._stamp:
            return
        view = self._visible(pos)
        if self._stamp is None or not 0 < stamp-self._stamp <= .45 + 1e-9:
            self._since.fill(np.inf)
        # Invalidate every disappeared cell, even a one-frame occlusion.
        started = np.minimum(self._since[view], stamp)
        self._since[self._view] = np.inf
        self._since[view] = started
        self._seen[view[stamp-started >= .30-1e-9]] = stamp
        self._stamp, self._view = stamp, view

    def finish(self):
        """The foreground has accepted the planner's no-more-stops result."""
        self._finished = True

    def snapshot(self):
        return np.frombuffer(np.isfinite(self._seen).tobytes(), dtype=bool)

    def _hazards(self, fires):
        key = tuple(map(tuple, fires))
        if key != self._fires:
            rows, cols = np.divmod(self._cells, self.grid.arr.shape[1])
            xs, ys = self._xs[cols], self._ys[rows]
            danger = np.zeros(xs.size, bool)
            warning = np.zeros(xs.size, bool)
            for x, y, radius in key:
                d2 = (xs-x)**2 + (ys-y)**2
                danger |= d2 <= radius**2
                warning |= d2 <= (radius+_WARNING)**2
            self._danger, self._warning = danger, warning & ~danger
            self._fires = key
        return self._danger, self._warning

    def _stale(self):
        return np.isfinite(self._seen) & (self._seen < (self._stamp or 0)-_STALE)

    def summary(self, fires):
        danger, warning = self._hazards(fires)
        count = np.count_nonzero(np.isfinite(self._seen))
        total, area = self._cells.size, _RES**2
        return dict(coverage=100.*count/total, covered_area=count*area,
                    unknown_area=(total-count)*area, danger_area=np.count_nonzero(danger)*area,
                    warning_area=np.count_nonzero(warning)*area,
                    stale_area=np.count_nonzero(self._stale())*area)

    def layer(self, fires):
        danger, warning = self._hazards(fires)
        cells = np.where(np.isfinite(self._seen), np.uint8(2), np.uint8(4 if self._finished else 1))
        cells[self._stale()] = 3
        cells[warning] = 6
        cells[danger] = 5
        cells[self._view] |= 128
        image = np.zeros_like(self.grid.arr, dtype=np.uint8)
        image.ravel()[self._cells] = cells
        return image

    def _stops(self):
        # A regular net plus proven patrol corridors (including narrow gaps).
        points = set(self.patrol.points)
        for a, b in zip(self.patrol.route, self.patrol.route[1:]):
            steps = max(1, math.ceil(math.dist(a, b)/1.15))
            for i in range(steps):
                points.add(tuple(u+(v-u)*i/steps for u, v in zip(a, b)))
        for row, col in zip(*np.nonzero(self._index[::24, ::24] >= 0)):
            row, col = int(row)*24, int(col)*24
            if self.grid.walkable[row-2:row+3, col-2:col+3].all():
                points.add(self.grid.world(col, row))
        return {p: self._visible(p, _MARGIN) for p in sorted(points)}

    def _prepare(self, forecast):
        if self._forecast == forecast:
            return
        if self._candidates is None:
            self._candidates = self._stops()
        # A fire can strand an entire aisle. Exclude it once, not after an
        # exhaustive failed A* for each of the high-gain points inside it.
        connected = _connected(self.grid.mask(forecast), self.grid.cell(*EXIT))
        self._safe = connected.copy()
        for dy in (-2, 0, 2):
            for dx in (-2, 0, 2):
                self._safe &= np.roll(connected, (dy, dx), axis=(0, 1))
        self._views = {p: view for p, view in self._candidates.items()
                       if self.grid._valid(p, self._safe)}
        # Favour cells with few available viewpoints (back of racks, corners).
        hits = np.zeros(self._cells.size, np.int32)
        for view in self._views.values():
            hits[view] += 1
        self._weights = 1./np.sqrt(np.maximum(hits, 1))
        self._forecast = forecast

    def _fill_blind(self, pos, snapshot):
        # Visibility between cell centres is symmetric. Look OUT from remaining
        # blind cells for safely reachable vantage points, rather than reducing
        # the sensing margin or assuming that an unseen cell is blocked.
        unseen = np.flatnonzero(~snapshot)
        options = self._safe.ravel()[self._cells].copy()
        rows, cols = np.divmod(self._cells, self.grid.arr.shape[1])
        options &= (self._xs[cols]-pos[0])**2 + (self._ys[rows]-pos[1])**2 >= .18**2
        for pt in self._used:
            col, row = self.grid.cell(*pt)
            options[self._index[row, col]] = False
        # Bound worker latency even if an entire wing cannot be confirmed.
        candidates = set()
        for idx in unseen[np.linspace(0, unseen.size-1, min(unseen.size, 48), dtype=int)]:
            target = self.grid.world(int(cols[idx]), int(rows[idx]))
            view = self._visible(target, _MARGIN)
            valid = view[options[view]]
            if valid.size:
                # One near the target and one near the vehicle per blind patch.
                for x, y in (target, pos):
                    d2 = (self._xs[cols[valid]]-x)**2 + (self._ys[rows[valid]]-y)**2
                    best = valid[d2.argmin()]
                    candidates.add(self.grid.world(int(cols[best]), int(rows[best])))
        for pt in sorted(candidates):
            if pt not in self._candidates:
                self._candidates[pt] = self._visible(pt, _MARGIN)
            self._views[pt] = self._candidates[pt]

    def _rank(self, pos, snapshot):
        weights = np.where(snapshot, 0., self._weights)
        ranked = []
        for point, view in self._views.items():
            dist = math.dist(pos, point)
            if point in self._used or dist < .18:
                continue
            gain = weights[view].sum()
            if gain:
                # Prefer finishing nearby aisles over repeatedly crossing the
                # warehouse; leave north-side observations for the way out.
                cost = 2.5 + dist + .4*max(0., math.dist(pos, EXIT)-math.dist(point, EXIT))
                ranked.append((-gain / cost**1.8, point))
        return sorted(ranked)

    def _retreat(self, pos, fires):
        # The actual stop will normally be a few cm short of the planned one.
        cached = self._escape
        if cached and math.dist(pos, cached[0]) <= .10:
            # A cancelled background result is not evidence of arrival.
            self._used.add(cached[0])
            path = [pos, *cached[1:]]
            if self.grid.path_clear(path, fires):
                return path
        return self.grid.plan(pos, EXIT, fires)

    def choose(self, pos, fires, snapshot, forecast):
        """Worker only. Plan against known fires; never read live coverage."""
        pos = tuple(pos)
        fires, forecast = tuple(map(tuple, fires)), tuple(map(tuple, forecast))
        escape = self._retreat(pos, fires)
        if not escape:
            return None, None, '当前退路已被阻断'
        if forecast != fires and not self.grid.path_clear(escape, forecast):
            return None, escape, '预计火势会截断退路，立即撤离'
        if snapshot.all():
            return None, escape, '仓内已全部确认'
        self._prepare(forecast)
        ranked = self._rank(pos, snapshot)
        if not ranked:
            self._fill_blind(pos, snapshot)
            ranked = self._rank(pos, snapshot)
        for _, point in ranked:
            route = self.grid.plan(pos, point, forecast)
            if not route:
                continue
            retreat = self.grid.plan(point, EXIT, forecast)
            if retreat:
                self._escape = retreat
                return route, retreat, '前往安全观测点补盲'
        return None, escape, NO_VIEWPOINT
