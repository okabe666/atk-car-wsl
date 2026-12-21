"""Fixed warehouse patrol. World metres, +X east, +Y north (PGM row 0 south)."""
import json
import math
from pathlib import Path

import numpy as np


_HOME = (0.0, 0.0)
# A 0.30 m observation span allows >0.7 s at 0.42 m/s for a 0.30 s confirmation.
_SPAN = 0.30
_STEP = 0.10
_RANGE_MARGIN = 0.20


def _config_path():
    source = Path(__file__).resolve().parents[1] / 'config/patrol.json'
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('car_sim')) / 'config/patrol.json'


class Patrol:
    def __init__(self, grid):
        self.grid = grid
        config = json.loads(_config_path().read_text(encoding='utf-8'))
        self.radius = float(config.get('radius', 4.0))
        if not math.isfinite(self.radius) or self.radius <= _RANGE_MARGIN:
            raise ValueError('Invalid patrol observation radius')
        self.points, self.labels = [], []
        self.route = [_HOME]
        for label, x, y in config['checkpoints']:
            point = (float(x), float(y))
            # Never simplify across a checkpoint, even if the next one is closer.
            leg = grid.plan(self.route[-1], point)
            if not leg or point == self.route[-1]:
                raise ValueError(f'Invalid patrol leg to {label}: {point}')
            self.points.append(point)
            self.labels.append(label)
            self.route.extend(leg[1:])
        if not self.points or self.points[-1] != _HOME:
            raise ValueError('Patrol must end at the origin')

        # Only actual car-height collisions/unknown space block sight, not the
        # extra clearance applied to the vehicle in grid.walkable.
        self._sight = np.where(grid.arr >= 250, 1.0, math.inf)
        samples = []
        self._windows = []
        for a, b in zip(self.route, self.route[1:]):
            length = math.dist(a, b)
            if length < _SPAN:
                continue
            # Sample complete straight portions, never straddle turns or reversals.
            count = max(1, math.ceil((length - _SPAN) / _STEP))
            ux, uy = (b[0]-a[0])/length, (b[1]-a[1])/length
            for i in range(count+1):
                offset = (length-_SPAN)*i/count
                window = tuple((a[0]+ux*(offset+d), a[1]+uy*(offset+d))
                               for d in (0.0, _STEP, 2*_STEP, _SPAN))
                self._windows.append(window)
                samples.append(window[0] + window[-1])
        self._x0, self._y0, self._x1, self._y1 = np.asarray(samples).T

    def _free(self, point):
        if not all(map(math.isfinite, point)):
            return False
        c, r = self.grid.cell(*point)
        h, w = self._sight.shape
        return 0 <= c < w and 0 <= r < h and math.isfinite(self._sight[r, c])

    def _clear(self, pos, target):
        # RouteGrid's exact supercover includes corner and edge contacts.
        return math.isfinite(self.grid._segment(pos, target, self._sight))

    def visible(self, pos, target):
        """Instantaneous 360-degree line of sight, including the range boundary."""
        return (math.dist(pos, target) <= self.radius and self._free(pos)
                and self._free(target) and self._clear(pos, target))

    def observable(self, target):
        """Require several consecutive clear samples, not a single grazing view."""
        if not self._free(target):
            return False
        x, y = target
        # A disk is convex: checking the two ends bounds the whole window.
        worst = np.maximum((self._x0-x)**2 + (self._y0-y)**2,
                           (self._x1-x)**2 + (self._y1-y)**2)
        nearby = np.flatnonzero(worst <= (self.radius-_RANGE_MARGIN)**2)
        for i in nearby[np.argsort(worst[nearby])]:
            if all(self._clear(p, target) for p in self._windows[i]):
                return True
        return False
