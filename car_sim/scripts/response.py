"""Incident policy and display transport. Never consult undiscovered fires here."""
import base64
import math
import zlib

import numpy as np

from drill_rules import distance_to_path


def encode_layer(layer):
    return base64.b64encode(zlib.compress(layer.tobytes(), 1)).decode('ascii')


class BoardCoverage:
    """North-first, MSB first. A lost row is repaired on the next refresh cycle."""
    def __init__(self, grid):
        x = (-1430 + ((2*np.arange(150)+1)*2935+150)//300)/100
        y = (-1550 + ((319-2*np.arange(160))*3120+160)//320)/100
        self.cols = [grid.cell(v, 0)[0] for v in x]
        self.rows = [grid.cell(0, v)[1] for v in y]
        self.epoch = 0
        self.reset()

    def reset(self):
        self.epoch = self.epoch % 65535 + 1
        self.last_info = self.last_rows = self.last_repair = -100.
        self.info = None
        self.cursor = 0
        self.desired = np.zeros((160, 19), dtype=np.uint8)
        self.sent = self.desired.copy()

    def update(self, layer):
        cells = layer[np.ix_(self.rows, self.cols)] & 127
        self.desired = np.packbits(cells == 2, axis=1)

    def frames(self, t, phase, percent):
        info = (phase or 'off', int(percent))
        if (info != self.info and t-self.last_info >= .6) or t-self.last_info >= 2:
            self.last_info, self.info = t, info
            yield f'#SCOUT {self.epoch} {info[0]} {info[1]}'
        if not phase or t-self.last_rows < .29:
            return
        dirty = np.flatnonzero(np.any(self.sent != self.desired, axis=1))
        if dirty.size:
            row = int(dirty[0])
        elif t-self.last_repair >= .6:
            row = self.cursor
            self.cursor = (row+4) % 160
            self.last_repair = t
        else:
            return
        self.last_rows = t
        self.sent[row:row+4] = self.desired[row:row+4]
        yield f'#COV {self.epoch} {row} ' + self.sent[row:row+4].tobytes().hex()


def route_seconds(path, rate):
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    # Reserve time for braking, alignment and software rendering below real time.
    return (length / .85 + max(1, len(path)-1)*2.) / max(.15, min(1., rate))


class SurveyMetrics:
    """Distance-based statistics, not counts of messages or stationary frames."""
    def __init__(self):
        self.anchor = None
        self.length = self.repeated = 0.
        self.tail = self.tail_at = None
        self.visited = {}
        self.plan_ms = []
        self.skipped = self.redirects = 0
        self.check_gain_at = 0.

    def sample(self, pos, coverage, stamp):
        pos = tuple(pos[:2])
        if self.anchor is not None:
            gap = math.dist(pos, self.anchor)
            # Ignore sub-centimetre wheel settling and break at pose resets.
            if .01 <= gap < 1.5:
                n = math.ceil(gap/.05)
                for k in range(1, n+1):
                    u = k/n
                    cell = tuple(math.floor((x+(y-x)*u)/.25) for x,y in zip(self.anchor,pos))
                    self.length += gap/n
                    entry = self.visited.get(cell)
                    # A fresh entry after at least 1 m away, not time spent
                    # turning or jittering within the same 25 cm cell.
                    again = entry is not None and (self.length-entry[0] >= 1. or entry[1])
                    if again:
                        self.repeated += gap/n
                    self.visited[cell] = (self.length, again)
            if gap >= .01:
                self.anchor = pos
        else:
            self.anchor = pos
        if self.tail is None and coverage >= 99.:
            self.tail, self.tail_at = self.length, stamp

    def summary(self, end):
        return dict(scout_length=round(self.length, 2),
                    repeat_pct=round(100*self.repeated/max(self.length, .01), 2),
                    tail_length=None if self.tail is None else round(self.length-self.tail, 2),
                    tail_seconds=None if self.tail_at is None else round(max(0., end-self.tail_at), 2),
                    mean_plan_ms=round(sum(self.plan_ms)/max(1,len(self.plan_ms)), 1),
                    max_plan_ms=round(max(self.plan_ms, default=0.), 1),
                    skipped_dwells=self.skipped, early_redirects=self.redirects)


class Response:
    def __init__(self, scout, cfg, started):
        self.scout = scout
        self.metrics = SurveyMetrics()
        self.strategy = cfg['strategy']
        self.started = started
        self.deadline = started+cfg['budget'] if self.strategy == 'timed' else None
        self.max_radius = cfg['radius']+1.2 if cfg['spread'] else None
        self.phase = 'scout'
        self.reason = ''
        self.escape_at = None
        self.retreat = '正在检查退路'
        self.layer = ''
        self.stats = {}
        self.last_display = -100.
        self.last_sample = -100.
        self.last_gain = 0
        self.empty_stops = 0
        self.stops = 0
        self.eta = None
        if self.strategy == 'direct':
            self.evacuate('立即撤离策略', started)

    def evacuate(self, reason, t):
        if self.phase == 'escape':
            return
        self.phase = 'escape'
        self.reason = reason
        self.escape_at = t
        self.retreat = '重新核验出口'
        self.eta = None

    def time_up(self, t):
        return self.phase == 'scout' and self.deadline is not None and t >= self.deadline

    def forecast(self, fires):
        # A detour must also be safe at the maximum configured spread. An
        # immediate escape, on the other hand, must use the current geometry.
        return tuple((x,y,max(r,self.max_radius or r)) for x,y,r in fires)

    def check_detour(self, route, retreat, fires, rate, next_growth, t):
        self.eta = route_seconds(retreat, rate)
        total = route_seconds(route, rate) + self.eta + 3.
        if self.max_radius:
            for x,y,r in fires:
                gap = distance_to_path((x,y), route + retreat[1:]) - r - .45
                if gap <= self.max_radius-r:
                    sim_left = max(0., (next_growth or t)-t) + 5*max(0, math.ceil(gap/.2)-1)
                    closes = sim_left / max(.15, min(1., rate))
                    if total >= closes:
                        return '预计火势会影响退路，提前撤离'
        self.retreat = '已核验 · 预计 %.0f 秒' % self.eta
        return ''

    def progress(self, t):
        return round((self.escape_at if self.escape_at is not None else t)-self.started, 1)

    def observe_stop(self, fires):
        self.stops += 1
        area = self.scout.summary(fires)['covered_area']
        self.empty_stops = 0 if area > self.last_gain else self.empty_stops+1
        self.last_gain = area
        if self.empty_stops >= 3 or self.stops >= 100:
            return '多次补盲无进展或到达检查上限，剩余区域未确认'
        return ''

    def display(self, t, fires, board):
        if t-self.last_display < .45:
            return
        image = self.scout.layer(fires)
        self.layer = encode_layer(image)
        self.stats = self.scout.summary(fires)
        self.last_display = t
        if board:
            board.update(image)

    def pace(self, pos, fires, confirming):
        gap = min(math.dist(pos, (x, y))-r for x,y,r in fires)
        if confirming or gap < 1.1:
            return .45
        base = 1.1 if self.phase == 'scout' else 1.3
        return min(base, math.sqrt(2*.65*(gap-.65)))
