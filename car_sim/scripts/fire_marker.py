"""Synchronous, visual-only fire markers for the Gazebo Harmonic warehouse."""
import json
import math
import re
import shutil
import subprocess
import threading
import time
import uuid


_GZ = shutil.which('gz') or '/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz'
_WORLD = '/world/default/'
# GroundB's top is at 0.0344 m; leave clearance above both it and the exit floor.
_BASE = 0.09
_RED = '1 0.008 0.003 1'
_ORANGE = '1 0.18 0.005 1'
_YELLOW = '1 0.82 0.02 1'
_WHITE = '1 1 1 1'


def _sdf(name, radius):
    """Local geometry only. EntityFactory supplies the world pose exactly once."""
    parts = [f"<sdf version='1.11'><model name='{name}'><static>true</static><link name='beacon'>"]

    def visual(label, color, xyz, shape, rpy=(0, 0, 0)):
        pose = ' '.join(f'{n:.9g}' for n in (*xyz, *rpy))
        parts.append(f"<visual name='{label}'><pose>{pose}</pose><cast_shadows>false</cast_shadows>"
                     f'<geometry>{shape}</geometry><material><ambient>{color}</ambient>'
                     f'<diffuse>{color}</diffuse><emissive>{color}</emissive></material></visual>')

    def box(label, color, xyz, size, yaw=0):
        visual(label, color, xyz, f'<box><size>{size}</size></box>', (0, 0, yaw))

    # Tangent strips, not a filled disc: leave the car and path visible inside.
    count = 32
    width = min(0.23, radius * 0.24)
    length = (2 * radius + width) * math.tan(math.pi / count)
    for i in range(count):
        a = math.tau * i / count
        box(f'ring_{i}', _RED if i % 4 < 2 else _YELLOW,
            (radius * math.cos(a), radius * math.sin(a), 0),
            f'{width:.9g} {length:.9g} 0.014', a)

    # Offset and lean the tongues so the hot cores aren't hidden inside a cone.
    # Each entry is (x, y, height, base radius, pitch, yaw, colour).
    tongues = [
        (0, 0, 3.25, .33, .07, 1.4, _RED),
        (-.28, .10, 2.17, .22, .16, 2.8, _ORANGE),
        (.25, .08, 2.53, .21, .13, .45, _ORANGE),
        (.06, -.24, 2.42, .25, .09, -1.4, _ORANGE),
        (-.21, -.23, 1.58, .19, .17, -2.4, _YELLOW),
        (.23, -.20, 1.22, .18, .21, -.7, _YELLOW),
        (.04, .29, 1.92, .20, .14, 1.6, _YELLOW),
        (-.04, -.36, 1.04, .14, .09, -1.7, _WHITE),
    ]
    for i, (x, y, h, r, pitch, yaw, color) in enumerate(tongues):
        d = h * math.sin(pitch) / 2
        visual(f'flame_{i}', color, (x + d * math.cos(yaw), y + d * math.sin(yaw), h / 2),
               f'<cone><radius>{r}</radius><length>{h}</length></cone>', (0, pitch, yaw))
    for i, (x, y, z) in enumerate([(-.28, .15, 2.7), (.18, -.08, 3.6),
                                   (-.12, .06, 4.45), (.09, 0, 5.3), (0, 0, 6.1)]):
        visual(f'ember_{i}', _ORANGE if i % 2 else _YELLOW, (x, y, z),
               '<ellipsoid><radii>0.066 0.066 0.16</radii></ellipsoid>')

    # ShelfF tops out at 6.53 m. A compact five-faced beacon is legible both
    # from directly above (+Y is up on the map) and from any aisle direction.
    z = 7.55
    # Layer a white keyline and saturated red plate. Keep the top and all
    # four sides readable even under the software renderer's flat lighting.
    box('outline', _WHITE, (0, 0, z), '1.68 1.68 1.68')
    box('warning', _RED, (0, 0, z+.85), '1.52 1.52 0.04')
    box('top_bar', _WHITE, (0, .19, z+.89), '0.30 0.74 0.045')
    box('top_dot', _WHITE, (0, -.45, z+.89), '0.30 0.28 0.045')
    for i, (x, y) in enumerate([(0,-1), (1,0), (0,1), (-1,0)]):
        box(f'side_{i}', _RED, (x*.85, y*.85, z), '1.52 0.04 1.52', i * math.pi / 2)
        box(f'side_bar_{i}', _WHITE, (x*.89, y*.89, z+.19), '0.30 0.045 0.74', i * math.pi / 2)
        box(f'side_dot_{i}', _WHITE, (x*.89, y*.89, z-.45), '0.30 0.045 0.28', i * math.pi / 2)
    parts.append('</link></model></sdf>')
    return ''.join(parts)


def _gz(*args):
    try:
        result = subprocess.run([_GZ, *args], capture_output=True, text=True,
                                encoding='utf-8', errors='replace', timeout=4)
    except subprocess.TimeoutExpired:
        raise RuntimeError(f'gz {args[0]} timed out after 4 s') from None
    except OSError as exc:
        raise RuntimeError(f'gz {args[0]}: {exc}') from exc
    if result.returncode or not result.stdout.strip():
        reason = (result.stderr or result.stdout).strip()[:300] or 'empty response'
        raise RuntimeError(f'gz {args[0]} ({result.returncode}): {reason}')
    return result.stdout


def _command(service, request_type, request):
    reply = _gz('service', '-s', _WORLD + service, '--reqtype', 'gz.msgs.' + request_type,
                '--reptype', 'gz.msgs.Boolean', '--timeout', '2500', '--req', request)
    if not re.fullmatch(r'\s*data:\s*true\s*', reply):
        raise RuntimeError(f'{service} rejected: {reply.strip()[:180]}')


def _poses(names):
    # scene/info caches the original SDF pose even after set_pose. Read one
    # fresh full Pose_V instead (not dynamic_pose/info, which omits statics).
    text = _gz('topic', '-e', '-n', '1', '-t', _WORLD + 'pose/info')
    # At high publish rates gz topic can print a second queued frame even
    # with -n 1. Never mix entity lists from different simulation ticks.
    frames = re.split(r'^header \{\n  stamp \{', text, flags=re.M)
    if len(frames) < 2 or not text.rstrip().endswith('}'):
        raise RuntimeError('Invalid pose/info snapshot')
    text = frames[-1]
    poses = {}
    for block in re.findall(r'^pose \{\n(.*?)^\}', text, re.M | re.S):
        match = re.search(r'^  name: "([^"]+)"$', block, re.M)
        if not match or match[1] not in names:
            continue
        name = match[1]
        if name in poses or '  position {' not in block or '  orientation {' not in block:
            raise RuntimeError(f'Invalid or ambiguous pose for {name}')
        # Protobuf text omits scalar zeros. Keep position and quaternion separate.
        pos, rot = block.split('  orientation {', 1)
        try:
            xyz = dict(re.findall(r'^    ([xyz]): (\S+)', pos, re.M))
            quat = dict(re.findall(r'^    ([xyzw]): (\S+)', rot, re.M))
            poses[name] = tuple(float(xyz.get(k, 0)) for k in 'xyz') + tuple(
                float(quat.get(k, 0)) for k in 'xyzw')
        except ValueError as exc:
            raise RuntimeError(f'Invalid pose for {name}: {exc}') from exc
    return poses


def _matches(pose, fire):
    if pose is None:
        return False
    x, y, _ = fire
    return all(abs(a - b) < 1e-5 for a, b in zip(pose[:6], (x, y, _BASE, 0, 0, 0))) and abs(abs(pose[6]) - 1) < 1e-5


def _verify(expected, removed=()):
    # A true UserCommands response acknowledges queuing, not execution.
    deadline = time.monotonic() + 2.0
    while True:
        poses = _poses(set(expected).union(removed))
        bad = [f'{name}: expected {fire[:2]} z={_BASE}, got {poses.get(name)}'
               for name, fire in expected.items() if not _matches(poses.get(name), fire)]
        bad.extend(f'{name} still present' for name in removed if name in poses)
        if not bad:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError('; '.join(bad))
        time.sleep(.05)


class FireMarkers:
    """One owner per simulation worker. Call clear() before shutting down."""

    def __init__(self):
        self._active = {}
        self._owned = set()
        self._lock = threading.Lock()

    def _create(self, markers):
        requests = []
        for name, (x, y, radius) in markers.items():
            requests.append('data { name: "%s" allow_renaming: false sdf: %s '
                            'pose { position { x: %s y: %s z: %s } orientation { w: 1 } } }'
                            % (name, json.dumps(_sdf(name, radius)), x, y, _BASE))
        # Keep uncertain names until a later snapshot proves they are gone.
        self._owned.update(markers)
        _command('create_multiple', 'EntityFactory_V', ' '.join(requests))

    def _discard_except(self, keep):
        stale = self._owned.difference(keep)
        if not stale:
            return
        errors = []
        for name in stale:
            try:
                _command('remove', 'Entity', f'name: "{name}" type: MODEL')
            except RuntimeError as exc:
                errors.append(str(exc))
        try:
            _verify(keep, stale)
        except RuntimeError as exc:
            raise RuntimeError('; '.join([*errors, str(exc)])) from exc
        self._owned.difference_update(stale)

    def _restore(self):
        # Removal can partially succeed. Recreate missing old markers before
        # dropping any staged ones; retain the entire ownership set on error.
        poses = _poses(self._owned)
        missing = {name: fire for name, fire in self._active.items() if name not in poses}
        if missing:
            self._create(missing)
        for name, fire in self._active.items():
            if name in poses and not _matches(poses[name], fire):
                x, y, _ = fire
                _command('set_pose', 'Pose', f'name: "{name}" position {{ x: {x} y: {y} z: {_BASE} }} '
                         'orientation { w: 1 }')
        if self._owned.difference(self._active):
            self._discard_except(self._active)
        elif self._active:
            _verify(self._active)

    def replace(self, fires):
        """Replace up to three (x_m, y_m, radius_m) markers, or raise RuntimeError."""
        if not isinstance(fires, list) or len(fires) > 3:
            raise RuntimeError('Expected a list of at most three fires')
        try:
            wanted = [(float(x), float(y), float(r)) for x, y, r in fires]
        except (ValueError, TypeError, OverflowError) as exc:
            raise RuntimeError(f'Invalid fire coordinates or radius: {exc}') from exc
        if any(not all(map(math.isfinite, fire)) or fire[2] <= 0 for fire in wanted):
            raise RuntimeError('Fire coordinates must be finite and radii finite and positive')
        if not wanted:
            return self.clear()
        with self._lock:
            keep = {}
            for name, fire in self._active.items():
                if fire in wanted:
                    wanted.remove(fire)
                    keep[name] = fire
            new = {'fire_marker_' + uuid.uuid4().hex: fire for fire in wanted}
            goal = {**keep, **new}
            try:
                if new:
                    self._create(new)
                _verify(goal)
                self._discard_except(goal)
            except RuntimeError as exc:
                try:
                    self._restore()
                except RuntimeError as rollback:
                    raise RuntimeError(f'{exc}; rollback failed: {rollback}') from exc
                raise
            self._active = goal

    def clear(self):
        """Remove only this instance's entities; failed removals remain retryable."""
        with self._lock:
            self._discard_except({})
            self._active.clear()
