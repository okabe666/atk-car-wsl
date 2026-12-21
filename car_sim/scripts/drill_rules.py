"""Pure warehouse drill policy. World coordinates and radii are in metres."""
import math
import random

import numpy as np

EXIT = (0.0, 14.5)
DEFAULTS = dict(count=1, radius=1.2, minimum=10, maximum=30,
                auto=True, spread=False, alarm=True, strategy='scout', budget=120)


def settings(raw):
    cfg = {k: raw.get(k, v) for k, v in DEFAULTS.items()}
    if cfg['strategy'] not in ('scout', 'direct', 'timed'):
        raise ValueError('应急策略无效')
    if type(cfg['budget']) is not int or not 1 <= cfg['budget'] <= 3600:
        raise ValueError('限时侦察须为 1–3600 秒的整数')
    for k in ('count', 'minimum', 'maximum'):
        if type(cfg[k]) is not int:
            raise ValueError('数量和倒计时须为整数')
    if not (1 <= cfg['count'] <= 3 and 1 <= cfg['minimum'] <= cfg['maximum'] <= 3600):
        raise ValueError('火源 1–3 个；倒计时 1–3600 秒，下限不能大于上限')
    if not 0.6 <= float(cfg['radius']) <= 2.5:
        raise ValueError('禁入半径范围 0.6–2.5 m')
    for k in ('auto', 'spread', 'alarm'):
        if type(cfg[k]) is not bool:
            raise ValueError('演练开关值无效')
    cfg['radius'] = round(float(cfg['radius']), 2)
    return cfg


def point(value):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError('需要二维坐标')
    x, y = map(float, value)
    if not (abs(x) <= 15 and abs(y) <= 16):
        raise ValueError('坐标超出地图范围')
    return x, y


def board_target(grid, value):
    """Only select actual white LCD cells, retaining the firmware's cm rounding."""
    x, y = point(value)
    if not grid.valid((x, y)):
        raise ValueError('目标在障碍或安全边界内，请重选白色区域')
    c, r = int((x + 14.3)*150/29.35), int((y + 15.5)*160/31.2)
    target = ((-1430 + ((2*c+1)*2935+150)//300)/100,
              (-1550 + ((2*r+1)*3120+160)//320)/100)
    if not grid.valid(target):
        raise ValueError('该格在实板上禁选，请向空地内侧移动')
    return target


def distance_to_path(p, route):
    best = math.inf
    for (ax, ay), (bx, by) in zip(route, route[1:]):
        dx, dy = bx-ax, by-ay
        t = min(1, max(0, ((p[0]-ax)*dx+(p[1]-ay)*dy) / max(1e-8, dx*dx+dy*dy)))
        best = min(best, math.hypot(p[0]-ax-t*dx, p[1]-ay-t*dy))
    return best


def choose_fires(grid, pose, cfg, specified=None, route=(), rng=None, observable=None):
    """Pick a zone first. Never substitute the origin if placement fails."""
    rng = rng or random.SystemRandom()
    radius, count = cfg['radius'], cfg['count']
    if specified is not None and len(specified) != count:
        raise ValueError('指定火点数量和设置不符')
    if pose[1] >= 12.4 and abs(pose[0]) < 2.2:
        raise ValueError('车辆已在安全室，请先回到原点')

    def allowed(p, fires):
        return (abs(p[0]) < 6.9 and -10.25 < p[1] < 10.2 and grid.valid(p)
                and math.dist(p, pose) >= max(1.5, radius+0.55)
                and all(math.dist(p, q[:2]) > radius+q[2]+0.15 for q in fires))

    if specified is not None:
        fires = []
        for value in specified:
            p = point(value)
            if not allowed(p, fires):
                raise ValueError('火点须在仓库白区，避开车辆、出口外侧与其他火点')
            fires.append((*p, radius))
        # Designated drills may intentionally block the only exit.
        return fires

    rows, cols = np.nonzero(grid.walkable)
    pools = [[], [], [], []]
    for idx in rng.sample(range(len(rows)), min(2500, len(rows))):
        x, y = grid.world(int(cols[idx]), int(rows[idx]))
        p = round(float(x), 2), round(float(y), 2)
        if not allowed(p, []) or y+radius > 10.0:
            continue
        if y > 1.3 and (x > 1.4 or -3.8 < x < 0):
            pools[0].append(p)  # stacked cargo
        elif x < -3.7 or (x > 2.2 and y < 1.4):
            pools[1].append(p)  # rack aisles
        else:
            pools[2].append(p)
        if route and distance_to_path(p, route) < radius:
            pools[3].append(p)
    weights = [w if pool else 0 for pool, w in zip(pools, (35, 30, 20, 15))]
    if sum(weights):
        for _ in range(18):
            fires = []
            for _ in range(60):
                p = rng.choice(rng.choices(pools, weights=weights)[0])
                if allowed(p, fires):
                    fires.append((*p, radius))
                if len(fires) == count:
                    break
            if len(fires) != count:
                continue
            if observable and not all(observable(f[:2]) for f in fires):
                continue
            if grid.plan(pose, EXIT, fires):
                return fires
    raise ValueError('找不到保留逃生路线的合法火点，请缩小半径或减少数量')


def compact_path(points, budget=12):
    # Keep turns instead of sampling at uniformly spaced indices.
    if len(points) <= budget:
        return points
    keep = [0, len(points)-1]
    while len(keep) < budget:
        _, idx = max((distance_to_path(points[i], (points[a], points[b])), i)
                     for a, b in zip(keep, keep[1:]) for i in range(a+1, b))
        keep.append(idx)
        keep.sort()
    return [points[i] for i in keep]
