"""Warehouse routes in world metres. PGM row zero is south, not north."""
from functools import lru_cache
from heapq import heappop, heappush
import math

import numpy as np
from PIL import Image, ImageDraw


_X0, _Y0, _RES = -14.3, -15.5, 0.05
_RADIUS = 9
_DIAG = math.sqrt(2)


class RouteGrid:
    def __init__(self, pgm_path):
        with Image.open(pgm_path) as image:
            self.arr = np.array(image.convert('L'), dtype=np.uint8)
        self._h, self._w = self.arr.shape
        free = self.arr >= 250
        safe = free.copy()
        # Disk in pixel coordinates, identical to the board map generator.
        for dy in range(-_RADIUS, _RADIUS + 1):
            for dx in range(-_RADIUS, _RADIUS + 1):
                if dx * dx + dy * dy > _RADIUS ** 2:
                    continue
                y, x = max(0, dy), max(0, dx)
                h, w = self._h - abs(dy), self._w - abs(dx)
                if h > 0 and w > 0:
                    safe[y:y+h, x:x+w] &= free[y-dy:y-dy+h, x-dx:x-dx+w]

        # Four-connectivity is equivalent to eight-connectivity without corner cuts.
        col, row = self.cell(0, 0)
        component = Image.fromarray(safe.astype(np.uint8)).copy()
        if 0 <= col < self._w and 0 <= row < self._h and safe[row, col]:
            ImageDraw.floodfill(component, (col, row), 2)
        self.walkable = np.asarray(component) == 2
        self.walkable.setflags(write=False)

        # Prefer the middle of narrow passages, without closing them further.
        self._base = np.where(self.walkable, 1.0, math.inf)
        inner = self.walkable
        for penalty in (0.45, 0.20, 0.10):
            pad = np.pad(inner, 1)
            inner = np.logical_and.reduce([pad[i:i+self._h, j:j+self._w]
                                           for i in range(3) for j in range(3)])
            self._base[~inner] += penalty

    @staticmethod
    def cell(x, y):
        # Preserve the UI's tie breaking for centimetre-rounded board coordinates.
        return (round((x - _X0) / _RES - 0.5), round((y - _Y0) / _RES - 0.5))

    @staticmethod
    def world(col, row):
        return (_X0 + (col + 0.5) * _RES, _Y0 + (row + 0.5) * _RES)

    def _layers(self, fires):
        return self._cached_layers(tuple(tuple(f) for f in fires))

    @lru_cache(maxsize=2)
    def _cached_layers(self, fires):
        if not fires:
            return self.walkable, self._base
        cost = self._base.copy()
        xs, ys = self.world(np.arange(self._w), np.arange(self._h)[:, None])
        for x, y, radius in fires:
            if not all(map(math.isfinite, (x, y, radius))) or radius < 0:
                raise ValueError('Expected finite fire coordinates and a nonnegative radius')
            # Distance to the entire cell, not just its centre. Even a grazing
            # segment must remain outside the danger disk plus the car margin.
            dx = np.maximum(abs(xs - x) - _RES / 2, 0)
            dy = np.maximum(abs(ys - y) - _RES / 2, 0)
            gap = np.hypot(dx, dy) - radius - _RADIUS * _RES
            cost[gap <= 1e-10] = math.inf
            cost += 6.0 * np.clip(1.0 - gap / 0.8, 0, 1) ** 2
        mask = np.isfinite(cost)
        mask.setflags(write=False)
        return mask, cost

    def mask(self, fires=()):
        """Read-only bool array, indexed [row, col]. Fires may split the map."""
        return self._layers(fires)[0]

    def _valid(self, point, mask):
        if not all(map(math.isfinite, point)):
            return False
        col, row = self.cell(*point)
        return bool(0 <= col < self._w and 0 <= row < self._h and mask[row, col])

    def valid(self, point, fires=()):
        return self._valid(point, self.mask(fires))

    def path_clear(self, points, fires=()):
        if points is None or len(points) == 0:
            return False
        mask, cost = self._layers(fires)
        return (all(self._valid(p, mask) for p in points) and
                all(math.isfinite(self._segment(a, b, cost))
                    for a, b in zip(points, points[1:])))

    @staticmethod
    def _segment(a, b, cost):
        """Integrate cell costs over an exact supercover, including corner contacts.

        Endpoints have already been checked using the UI's cell convention.
        Start in the first *interior* cell when a board point is on an edge.
        """
        x, y = round((a[0] - _X0) / _RES, 10), round((a[1] - _Y0) / _RES, 10)
        dx = round((b[0] - _X0) / _RES, 10) - x
        dy = round((b[1] - _Y0) / _RES, 10) - y
        if not dx and not dy:
            return 0.0
        sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        col = math.ceil(x) - 1 if dx < 0 else math.floor(x)
        row = math.ceil(y) - 1 if dy < 0 else math.floor(y)
        tx = (col + (dx > 0) - x) / dx if dx else math.inf
        ty = (row + (dy > 0) - y) / dy if dy else math.inf
        step_x = 1 / abs(dx) if dx else math.inf
        step_y = 1 / abs(dy) if dy else math.inf
        vertical_edge = not dx and x == col
        horizontal_edge = not dy and y == row
        # A vertex endpoint may belong to the cell diagonally opposite the
        # segment's interior. Check its two side cells just as for an inner tie.
        start_col, start_row = RouteGrid.cell(*a)
        if col != start_col and row != start_row:
            if not (math.isfinite(cost[start_row, col]) and math.isfinite(cost[row, start_col])):
                return math.inf
        if (vertical_edge and not 0 < col < cost.shape[1]) or \
                (horizontal_edge and not 0 < row < cost.shape[0]):
            return math.inf
        t = total = 0.0
        while True:
            weight = cost[row, col]
            if vertical_edge:
                weight = max(weight, cost[row, col - 1])
            if horizontal_edge:
                weight = max(weight, cost[row - 1, col])
            if not math.isfinite(weight):
                return math.inf
            end = min(tx, ty, 1.0)
            total += weight * (end - t)
            if end >= 1.0 - 1e-12:
                end_col, end_row = RouteGrid.cell(*b)
                if col != end_col and row != end_row:
                    if not (math.isfinite(cost[end_row, col]) and math.isfinite(cost[row, end_col])):
                        return math.inf
                return total * math.hypot(dx, dy)
            # At a shared vertex both side neighbours must also be clear.
            if abs(tx - ty) < 1e-12:
                if not (math.isfinite(cost[row, col + sx]) and
                        math.isfinite(cost[row + sy, col])):
                    return math.inf
            if tx <= end + 1e-12:
                col += sx
                tx += step_x
            if ty <= end + 1e-12:
                row += sy
                ty += step_y
            t = end

    def _search(self, start, goal, cost):
        # Sentinel border keeps the eight-neighbour loop branch-light.
        weights = memoryview(np.pad(cost, 1, constant_values=math.inf).ravel())
        stride = self._w + 2
        start_id = (start[1]+1) * stride + start[0]+1
        gx, gy = goal[0]+1, goal[1]+1
        goal_id = gy * stride + gx
        moves = [(d, 0, 0, 1.0) for d in (-1, 1, -stride, stride)]
        moves += [(x+y, x, y, _DIAG) for x in (-1, 1) for y in (-stride, stride)]
        best = {start_id: 0.0}
        parent = {}
        queue = [(0.0, 0.0, start_id)]
        closed = bytearray(len(weights))
        while queue:
            _, g, i = heappop(queue)
            if closed[i]:
                continue
            if i == goal_id:
                cells = []
                while True:
                    y, x = divmod(i, stride)
                    cells.append(self.world(x-1, y-1))
                    if i == start_id:
                        return cells[::-1]
                    i = parent[i]
            closed[i] = 1
            for delta, side_x, side_y, length in moves:
                j = i + delta
                if closed[j] or not math.isfinite(weights[j]):
                    continue
                if side_x and not (math.isfinite(weights[i+side_x]) and
                                   math.isfinite(weights[i+side_y])):
                    continue
                new_g = g + length * (weights[i] + weights[j]) * 0.5
                if new_g >= best.get(j, math.inf):
                    continue
                best[j] = new_g
                parent[j] = i
                y, x = divmod(j, stride)
                dx, dy = abs(x-gx), abs(y-gy)
                # Mildly weighted octile heuristic for interactive replanning.
                h = max(dx, dy) + (_DIAG-1) * min(dx, dy)
                heappush(queue, (new_g + 1.1*h, new_g, j))
        return None

    def plan(self, start, goal, fires=()):
        """Return ordered world points, preserving both endpoints, or None."""
        mask, cost = self._layers(fires)
        start, goal = tuple(start), tuple(goal)
        if not (self._valid(start, mask) and self._valid(goal, mask)):
            return None
        if self._segment(start, goal, cost) <= math.dist(start, goal) / _RES + 1e-8:
            return [start, goal]
        # Search backwards: when fire seals the exit, exhaust only the small
        # safe-room component instead of exploring the entire warehouse.
        cells = self._search(self.cell(*goal), self.cell(*start), cost)
        if cells is None:
            return None
        cells.reverse()
        # Keep the endpoint-to-centre stubs until shortcutting: changing only
        # the first/last point of an already simplified path can clip a wall.
        raw = [start, *cells, goal]
        prefix = [0.0]
        for a, b in zip(raw, raw[1:]):
            prefix.append(prefix[-1] + self._segment(a, b, cost))
        if not math.isfinite(prefix[-1]):
            return None
        route = [start]
        i = 0
        while i < len(raw) - 1:
            # Binary search a clear shortcut. A shortcut may never undo a
            # fire detour by increasing integrated cost, even in free space.
            lo, hi = i + 1, len(raw)
            while lo + 1 < hi:
                j = (lo + hi) // 2
                if self._segment(raw[i], raw[j], cost) <= prefix[j] - prefix[i] + 1e-8:
                    lo = j
                else:
                    hi = j
            route.append(raw[lo])
            i = lo
        return route
