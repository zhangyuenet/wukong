#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Measure how well an AI engine outlines the target home in a photo from above.

    python3 sim/outline_check.py                       # every scene, the engine in use
    python3 sim/outline_check.py tree_corner row_end   # some scenes
    python3 sim/outline_check.py --engine claude:<model> --photos log/outline_check/<run>
    python3 sim/outline_check.py tree_corner --flight log/eval_m2/<run>/tree_corner/mission

An operator of an inspection drone marks the structure before the close flight:
on a picture from above, a polygon round the roof. This asks the model to do that,
and measures the answer against the scene's truth. For each scene Gazebo renders
photos looking straight down from over the target (no drone flies: a fixed camera
with the photo camera's lens, at each of VIEWS). The model gets one photo with the
point below the camera marked, and answers with the outline of the target's roofs
in the picture, the other buildings, the trees and the roof's height. The outline
is compared with the truth's roof outlines projected into the same picture:

    edge error   metres between the model's outline and the true one, both ways,
                 at the eave's height: the median and the 95th percentile
    IoU          the two outlines' overlap
    on others    the share of the model's outline lying on another building's roof

Rendering needs Gazebo and a display, as a flight does (docs/DEV_SETUP.md), and
takes about a minute a scene; --photos reuses the photos of an earlier run. Asking
needs the engine's API key: one request with a picture for each scene and view.

--flight scores what a flight's model marked on the photos its drone took from
above (HouseTask, outline.json), by the pose the drone believed and by its true pose.

Prints each answer's measures and a summary by view, and writes photos, the marked
pictures sent, the answers drawn over the truth (*_scored.jpg) and results.json
under --out (default log/outline_check/<time>-<engine>).
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import glob
import json
import math
import os
import signal
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
GENERATED = os.path.join(HERE, 'generated')

sys.path.insert(0, os.path.join(ROOT, 'src', 'wukong_mission'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'wukong_perception'))
from wukong_mission import outline  # noqa: E402, I100
from wukong_mission.outline import KINDS, mark, PIC_H, PIC_W  # noqa: E402, F401

PHOTO_W, PHOTO_H = 1920, 1080      # the photo camera (sim/vehicle.py)
PHOTO_HFOV = 1.204                 # rad

Point = Tuple[float, float]        # (north, east)
Roof = Tuple[List[Point], float]   # a roof's outline and the height of its eave


@dataclass(frozen=True)
class View:
    """One photo of a scene: where the camera is, and what is drawn on it."""

    name: str
    height: float                  # m above the takeoff point's ground
    offset: Point = (0.0, 0.0)     # the camera's place from the target's centre (m)
    grid: bool = True
    camera: Optional[str] = None   # the view whose photo this one uses, if not its own


# 18 m is the height the scenes' maps allow today; 30 and 45 m are heights at which
# the whole lot fits the lens. One view without the grid and one off the centre show
# what the marking and the aim are worth.
VIEWS = (
    View('h18', 18.0),
    View('h30', 30.0),
    View('h45', 45.0),
    View('h30_plain', 30.0, grid=False, camera='h30'),
    View('h30_off', 30.0, offset=(-3.0, 2.0)),
)


@dataclass
class Truth:
    """What a scene's truth says about its buildings and trees."""

    target: List[Roof]
    others: List[Roof]
    top: float                     # the target's highest point (m)
    trees: List[Point]
    whole: Optional[List[Roof]] = None   # the row the target is one home of


def _unit_roof(building: dict) -> Tuple[Roof, List[Roof]]:
    """Return the target unit's part of a row's roof, and the other units' parts."""
    corners = np.array(building['footprints'][0]['corners'], float)
    eave = float(building['footprints'][0]['eave_height'])
    units = building['units']
    origin = np.array(units[0]['from'], float)
    ends = np.array([u[k] for u in units for k in ('from', 'to')], float)
    axis = ends[-1] - origin
    axis /= np.linalg.norm(axis)
    perp = np.array([-axis[1], axis[0]])
    along, across = (corners - origin) @ axis, (corners - origin) @ perp
    cuts = (ends - origin) @ axis

    def part(unit: dict) -> Roof:
        a = sorted(float((np.array(unit[k], float) - origin) @ axis) for k in ('from', 'to'))
        lo = along.min() if a[0] <= cuts.min() + 1e-6 else a[0]
        hi = along.max() if a[1] >= cuts.max() - 1e-6 else a[1]
        rect = [(lo, across.min()), (hi, across.min()), (hi, across.max()), (lo, across.max())]
        return [tuple(origin + axis * p + perp * q) for p, q in rect], eave

    mine = [part(u) for u in units if u.get('target')]
    return mine[0], [part(u) for u in units if not u.get('target')]


def load_truth(scene: str, generated: str = GENERATED) -> Truth:
    """Read a scene's truth.json: the target's roofs, the others', the trees."""
    with open(os.path.join(generated, scene, 'truth.json'), encoding='utf-8') as f:
        truth = json.load(f)
    if 'buildings' not in truth:           # a scene of one plain house
        house = truth['house']
        roof = ([tuple(c) for c in house['footprint_with_overhang']],
                float(house['eave_height']))
        return Truth([roof], [], float(house['ridge_height']), [])
    target: List[Roof] = []
    others: List[Roof] = []
    whole = None
    top = 0.0
    for b in truth['buildings']:
        roofs = [([tuple(c) for c in f['corners']], float(f['eave_height']))
                 for f in b['footprints']]
        if not b.get('target'):
            others += roofs
        elif b.get('kind') == 'row':
            mine, rest = _unit_roof(b)
            target.append(mine)
            others += rest
            whole = roofs
            top = float(b['height'])
        else:
            target += roofs
            top = float(b['height'])
    trees = [tuple(o['at']) for o in truth.get('obstacles', []) if 'at' in o]
    return Truth(target, others, top, trees, whole)


def centre(truth: Truth) -> Point:
    """Return the middle of the target's roofs' bounding box."""
    pts = np.array([c for roof, _ in truth.target for c in roof], float)
    return tuple((pts.min(axis=0) + pts.max(axis=0)) / 2)


def camera_at(truth: Truth, view: View) -> Tuple[float, float, float]:
    """Return the camera's (north, east, height) for a view of a scene."""
    n, e = centre(truth)
    return n + view.offset[0], e + view.offset[1], view.height


def focal() -> float:
    """Return the focal length in pixels of the picture sent."""
    return (PIC_W / 2) / math.tan(PHOTO_HFOV / 2)


def _pixels(points: np.ndarray, camera: Sequence[float]) -> np.ndarray:
    """
    Return the picture's (x, y) of points (north, east, height).

    camera: (north, east, height) of a camera looking straight down with north up, so
    x runs east and y runs south; or the pose of a photo the drone took with its
    gimbal camera (eight values, geometry.photo_project).
    """
    p = np.asarray(points, float).reshape(-1, 3)
    if len(camera) >= 8:
        from wukong_perception.geometry import photo_project
        return photo_project(p, camera)[:, :2] * (PIC_W / PHOTO_W)
    k = focal() / (camera[2] - p[:, 2])
    return np.column_stack([PIC_W / 2 + k * (p[:, 1] - camera[1]),
                            PIC_H / 2 - k * (p[:, 0] - camera[0])])


def project(points: Sequence[Point], height: float, camera: Sequence[float]) -> np.ndarray:
    """Return the picture's (x, y) of points (north, east) at a height (camera: _pixels)."""
    p = np.asarray(points, float).reshape(-1, 2)
    return _pixels(np.column_stack([p, np.full(len(p), float(height))]), camera)


WHOLE = 0.99                       # the share of the target in a picture that shows it whole
PAD = 1500                         # px drawn round the picture, to measure what it cuts off


@dataclass
class Seen:
    """What the truth shows in one picture, as masks of the picture's size."""

    target: np.ndarray             # the target's roofs as the picture shows them
    others: np.ndarray             # the other buildings' roofs
    per_m: np.ndarray              # pixels in a metre at the eave, where target is set
    in_picture: float              # the share of the target that falls in the picture


def _raster(polygons: Sequence[np.ndarray], values: Optional[Sequence[float]] = None,
            base: Optional[np.ndarray] = None) -> np.ndarray:
    """Return the padded picture with each polygon filled with its value (1 if none given)."""
    from PIL import Image, ImageDraw
    img = (Image.new('F', (PIC_W + 2 * PAD, PIC_H + 2 * PAD), 0.0) if base is None
           else Image.fromarray(base.astype(np.float32), 'F'))
    draw = ImageDraw.Draw(img)
    for k, poly in enumerate(polygons):
        if len(poly) >= 3:
            draw.polygon([(float(x) + PAD, float(y) + PAD) for x, y in poly],
                         fill=1.0 if values is None else float(values[k]))
    return np.asarray(img)


def _crop(padded: np.ndarray) -> np.ndarray:
    return padded[PAD:PAD + PIC_H, PAD:PAD + PIC_W]


def _inside(points: np.ndarray, polygon: Sequence[Point], grow: float) -> np.ndarray:
    """Say which points (north, east) lie in a convex polygon grown by grow metres."""
    poly = np.asarray(polygon, float)
    mid = poly.mean(axis=0)
    ok = np.ones(len(points), bool)
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        normal = np.array([-(b - a)[1], (b - a)[0]])
        normal /= np.linalg.norm(normal)
        if (mid - a) @ normal > 0:
            normal = -normal                       # pointing out of the polygon
        ok &= (points - a) @ normal <= grow
    return ok


def _silhouette(tris: np.ndarray, roofs: Sequence[Roof], camera: Sequence[float]
                ) -> np.ndarray:
    """Return the padded mask of what stands on roofs' ground, as the camera sees it."""
    if not len(tris) or not roofs:
        return np.zeros((PIC_H + 2 * PAD, PIC_W + 2 * PAD), bool)
    mid = tris.mean(axis=1)                        # ENU: x east, y north, z up
    ne = mid[:, [1, 0]]
    keep = np.zeros(len(tris), bool)
    for corners, _ in roofs:
        keep |= _inside(ne, corners, 0.3)          # the gutters hang just outside the roof
    keep &= mid[:, 2] < camera[2] - 1.0
    kept = tris[keep]
    px = _pixels(kept[:, :, [1, 0, 2]].reshape(-1, 3), camera).reshape(-1, 3, 2)
    return _raster(list(px)) > 0


def trace(mask: np.ndarray, tol: float = 2.0) -> List[Point]:
    """
    Return the outline of a mask's largest piece, as the picture's (x, y), without a close.

    Along the pixels' edges, then with the corners left out that lie within tol pixels of
    the line between those kept (Douglas and Peucker). Empty for an empty mask.
    """
    m = np.pad(np.asarray(mask, bool), 1)
    step = {}
    for (dy, dx), (a, b) in {(-1, 0): ((0, 0), (1, 0)), (0, 1): ((1, 0), (1, 1)),
                             (1, 0): ((1, 1), (0, 1)), (0, -1): ((0, 1), (0, 0))}.items():
        for y, x in np.argwhere(m & ~np.roll(m, (-dy, -dx), axis=(0, 1))).tolist():
            step.setdefault((x + a[0], y + a[1]), []).append((x + b[0], y + b[1]))
    best: List[Point] = []
    while step:
        at = first = next(iter(step))
        loop = [at]
        while at in step:
            nexts = step[at]
            at = nexts.pop()
            if not nexts:
                del step[loop[-1]]
            if at == first:
                break
            loop.append(at)
        best = max(best, loop, key=len)
    if not best:
        return []

    def kept(p: np.ndarray) -> List[np.ndarray]:
        if len(p) < 3:
            return [p[0]]
        along = (p[-1] - p[0]) / max(float(np.linalg.norm(p[-1] - p[0])), 1e-9)
        off = np.abs((p - p[0]) @ np.array([-along[1], along[0]]))
        k = int(off.argmax())
        return [p[0]] if off[k] <= tol else kept(p[:k + 1]) + kept(p[k:])
    loop = np.array(best, float) - 1.0             # the padding
    far = int(np.hypot(*(loop - loop[0]).T).argmax())
    closed = np.vstack([loop, loop[:1]])
    return [(float(x), float(y)) for x, y in kept(closed[:far + 1]) + kept(closed[far:])]


def perfect_answer(truth: Truth, pose: Sequence[float]) -> Dict[str, Any]:
    """
    Return what a faultless model would answer (outline.Overview) about a photo at pose.

    pose: where the photo was really taken, as a gimbal photo's. Each roof at the height
    of its eave; the crowns are left out (the truth has the trees' places, not their
    outlines as seen).
    """
    from wukong_perception.geometry import photo_project, RGB_GIMBAL
    scale = PIC_W / (2 * RGB_GIMBAL.cx)

    def pixels(roof: Roof) -> np.ndarray:
        pts = np.array([(n, e, roof[1]) for n, e in roof[0]], float)
        return photo_project(pts, pose)[:, :2] * scale

    def shape(poly: np.ndarray) -> List[Dict[str, float]]:
        return [{'x': x, 'y': y} for x, y in trace(_crop(_raster([poly])) > 0)]
    mine = [pixels(r) for r in truth.target]
    whole = _raster(mine) > 0
    inside = _crop(whole)
    return {'target': [{'x': x, 'y': y} for x, y in trace(inside)],
            'cut_by_picture': bool(inside.sum() < WHOLE * whole.sum()), 'hidden': [],
            'others': [s for s in (shape(pixels(r)) for r in truth.others) if s], 'trees': [],
            'top_height_m': truth.top, 'kind': 'row' if truth.whole else 'detached',
            'note': 'from the truth', 'seconds': 0.0}


def see(truth: Truth, tris: np.ndarray, camera: Sequence[float]) -> Seen:
    """
    Return what the truth shows in the picture taken from camera.

    tris: the scene's triangles (raycast.load_triangles). A roof's outline in a
    picture is not its eave rectangle: a gable's ridge is nearer the camera than its
    eaves and shows further out, so the masks are drawn from the triangles standing
    on each roof's ground. One home of a row is its row between the home's two ends.
    """
    target = _silhouette(tris, truth.whole or truth.target, camera)
    if truth.whole:                # between the lines where the home's roof ends
        target &= _raster([_band(truth.target[0], camera)]) > 0
    others = _silhouette(tris, truth.others, camera) & ~target
    roofs = sorted(truth.target, key=lambda r: r[1])    # a higher roof hides a lower one
    top_eave = roofs[-1][1]
    per_m = np.where(target, focal() / (camera[2] - top_eave), 0.0)
    per_m = _raster([project(c, h, camera) for c, h in roofs],
                    [focal() / (camera[2] - h) for _, h in roofs], base=per_m)
    per_m = np.where(target, per_m, 0.0)
    whole = float(target.sum())
    shown = _crop(target)
    return Seen(shown, _crop(others), _crop(per_m),
                round(float(shown.sum()) / whole, 3) if whole else 0.0)


def _band(roof: Roof, camera: Sequence[float]) -> np.ndarray:
    """Return a home's part of its row in the picture, stretched far across the row."""
    p = project(roof[0], roof[1], camera)          # along the row: p[0]->p[1], p[3]->p[2]
    across = (p[3] - p[0]) / np.linalg.norm(p[3] - p[0]) * 4 * PAD
    return np.array([p[0] - across, p[1] - across, p[2] + across, p[3] + across])


def _edge(mask: np.ndarray) -> np.ndarray:
    """Return the (y, x) of a mask's boundary pixels that are not on the picture's frame."""
    m = np.pad(mask, 1)
    inner = m[:-2, 1:-1] & m[2:, 1:-1] & m[1:-1, :-2] & m[1:-1, 2:]
    yx = np.argwhere(mask & ~inner)
    keep = ((yx[:, 0] > 0) & (yx[:, 0] < PIC_H - 1) & (yx[:, 1] > 0) & (yx[:, 1] < PIC_W - 1))
    return yx[keep]


def _nearest(a: np.ndarray, b: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Return, for each of a, the distance to the nearest of b and which one it is."""
    dist = np.empty(len(a))
    which = np.empty(len(a), int)
    for i in range(0, len(a), 512):
        d = np.linalg.norm(a[i:i + 512, None, :].astype(float) - b[None, :, :], axis=2)
        which[i:i + 512] = d.argmin(axis=1)
        dist[i:i + 512] = d.min(axis=1)
    return dist, which


def score(outline: Sequence[Sequence[float]], seen: Seen) -> Dict[str, Any]:
    """
    Measure an outline (picture x, y) against what the truth shows in the picture.

    Returns ok False and why if the outline is no polygon; else iou, the edge
    error's median, 95th percentile and largest value in metres (edge_m, edge_p95_m,
    edge_max_m), on_others (the share of the outline on other buildings' roofs) and
    in_picture (the share of the target the picture shows). Where the picture cuts
    the roof, the picture's frame is no edge of either outline.
    """
    poly = np.asarray(outline, float).reshape(-1, 2)
    if len(poly) < 3:
        return {'ok': False, 'why': 'fewer than three corners'}
    true = seen.target
    mine = _crop(_raster([poly])) > 0
    if not mine.any() or not true.any():
        return {'ok': False, 'why': 'the outline or the target is outside the picture'}
    te, me = _edge(true), _edge(mine)
    if not len(te) or not len(me):
        return {'ok': False, 'why': 'the outline has no edge inside the picture'}
    d_tm, _ = _nearest(te, me)
    d_mt, near = _nearest(me, te)
    per_m = seen.per_m[te[:, 0], te[:, 1]]
    err = np.concatenate([d_tm / per_m, d_mt / per_m[near]])
    return {
        'ok': True,
        'iou': round(float((true & mine).sum() / (true | mine).sum()), 3),
        'edge_m': round(float(np.median(err)), 2),
        'edge_p95_m': round(float(np.percentile(err, 95)), 2),
        'edge_max_m': round(float(err.max()), 2),
        'on_others': round(float((mine & seen.others).sum() / mine.sum()), 3),
        'in_picture': seen.in_picture,
    }


# ---------------------------------------------------------------- photos

def _camera_sdf(name: str, cam: Sequence[float], out_dir: str) -> str:
    # Pitched straight down, then turned so that the picture's top is north.
    return f"""
    <model name="{name}"><static>true</static>
      <pose>{cam[1]:.3f} {cam[0]:.3f} {cam[2]:.3f} 0 1.5707963 1.5707963</pose>
      <link name="link"><sensor name="cam" type="camera">
        <always_on>1</always_on><update_rate>2</update_rate>
        <camera><horizontal_fov>{PHOTO_HFOV}</horizontal_fov>
          <image><width>{PHOTO_W}</width><height>{PHOTO_H}</height></image>
          <clip><near>0.5</near><far>300</far></clip>
          <save enabled="true"><path>{out_dir}</path></save></camera>
      </sensor></link></model>"""


def _display_env() -> Dict[str, str]:
    """Return the environment Gazebo renders in: a display, and where our plugin is."""
    env = dict(os.environ)
    env.setdefault('DISPLAY', ':0')
    if 'XAUTHORITY' not in env:     # GNOME Wayland: Xwayland wants its own file
        auth = sorted(glob.glob(f'/run/user/{os.getuid()}/.mutter-Xwaylandauth.*'))
        if auth:
            env['XAUTHORITY'] = auth[0]
    plugins = os.path.join(GENERATED, 'plugins')
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = plugins + (
        ':' + env['GZ_SIM_SYSTEM_PLUGIN_PATH'] if env.get('GZ_SIM_SYSTEM_PLUGIN_PATH') else '')
    return env


def simulation_running() -> bool:
    """Say whether PX4 or Gazebo is running: two renderers at once stall each other."""
    for pattern in ('^gz sim', 'px4'):
        if subprocess.run(['pgrep', '-f', pattern], capture_output=True).returncode == 0:
            return True
    return False


def render(scene: str, truth: Truth, out_dir: str, engine: str = 'ogre',
           wait: float = 60.0, generated: str = GENERATED) -> Dict[str, str]:
    """
    Render a scene's views with Gazebo; return each camera's photo path by view name.

    Starts a Gazebo server on a copy of the scene's world with one fixed camera a
    view, waits for each camera's frames, and stops the server. Raises RuntimeError
    if a photo does not come within wait seconds.
    """
    from PIL import Image
    world = f'wukong_{scene}'
    with open(os.path.join(generated, scene, f'{world}.sdf'), encoding='utf-8') as f:
        sdf = f.read()
    own = [v for v in VIEWS if v.camera is None]
    extra = (f'\n    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
             f'<render_engine>{engine}</render_engine></plugin>'
             '\n    <plugin filename="gz-sim-scene-broadcaster-system" '
             'name="gz::sim::systems::SceneBroadcaster"/>')
    frames = {}
    for v in own:
        frames[v.name] = os.path.join(out_dir, f'.frames_{scene}_{v.name}')
        os.makedirs(frames[v.name], exist_ok=True)
        extra += _camera_sdf(f'overview_{v.name}', camera_at(truth, v), frames[v.name])
    cut = sdf.rindex('</world>')
    world_path = os.path.join(out_dir, f'.{scene}.sdf')
    with open(world_path, 'w', encoding='utf-8') as f:
        f.write(sdf[:cut] + extra + '\n  ' + sdf[cut:])
    env = _display_env()
    log_path = os.path.join(out_dir, f'.{scene}.gz.log')
    photos = {}
    with open(log_path, 'w', encoding='utf-8') as log:
        server = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', world_path],
                                  stdout=log, stderr=subprocess.STDOUT, env=env,
                                  start_new_session=True)
        try:
            # A camera renders only while something listens to it.
            listeners = [subprocess.Popen(
                ['gz', 'topic', '-e', '-t',
                 f'/world/{world}/model/overview_{v.name}/link/link/sensor/cam/image'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env,
                start_new_session=True) for v in own]
            deadline = time.time() + wait
            while time.time() < deadline and server.poll() is None:
                # The third frame: the first ones may come before the shadows do.
                if all(len(os.listdir(d)) >= 3 for d in frames.values()):
                    break
                time.sleep(1.0)
            else:
                raise RuntimeError(f'{scene}: Gazebo gave no photos within {wait:.0f} s '
                                   f'(see {log_path})')
        finally:
            for p in listeners + [server]:
                _stop(p)
    for v in own:
        frame = sorted(glob.glob(os.path.join(frames[v.name], '*.png')))[2]
        photos[v.name] = os.path.join(out_dir, f'{scene}_{v.name}.jpg')
        with Image.open(frame) as img:
            img.convert('RGB').save(photos[v.name], quality=92)
        for p in glob.glob(os.path.join(frames[v.name], '*')):
            os.remove(p)
        os.rmdir(frames[v.name])
    os.remove(world_path)
    os.remove(log_path)
    return photos


def _stop(process: subprocess.Popen) -> None:
    """Stop a process we started, and everything it started."""
    if process.poll() is not None:
        return
    for sig, patience in ((signal.SIGINT, 5.0), (signal.SIGKILL, 5.0)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=patience)
            return
        except subprocess.TimeoutExpired:
            continue
        except ProcessLookupError:
            return


def draw_scored(marked: str, out: str, outline: Sequence[Sequence[float]], seen: Seen
                ) -> str:
    """Write the picture with the true outline (green) and the model's (magenta) on it."""
    from PIL import Image, ImageDraw
    with Image.open(marked) as img:
        img = img.convert('RGB')
    px = np.asarray(img).copy()
    for dy, dx in ((0, 0), (0, 1), (1, 0)):
        e = _edge(seen.target)
        px[np.clip(e[:, 0] + dy, 0, PIC_H - 1), np.clip(e[:, 1] + dx, 0, PIC_W - 1)] = (0, 255, 0)
    img = Image.fromarray(px)
    p = [tuple(map(float, q)) for q in outline]
    if len(p) >= 2:
        ImageDraw.Draw(img).line(p + [p[0]], fill=(255, 0, 255), width=2)
    img.save(out, quality=90)
    return out


# ---------------------------------------------------------------- the question

def site_kind(scene: str, generated: str = GENERATED) -> Optional[str]:
    """Return what the owner said the home is before takeoff (the map's site.kind), if anything."""
    import yaml
    with open(os.path.join(generated, scene, 'map.yaml'), encoding='utf-8') as f:
        kind = ((yaml.safe_load(f) or {}).get('site') or {}).get('kind')
    return kind if kind in KINDS else None


def ask(engine: Any, marked: str, view: View, effort: str = 'medium',
        site: Optional[str] = None) -> Dict[str, Any]:
    """
    Ask the engine to outline the target in a marked picture; return its answer as a dict.

    The question is the flight's (wukong_mission.outline). site: what the owner said
    the home is (a key of KINDS), told to the model as the flight tells it what the
    owner answered.
    """
    return outline.ask(engine, marked, view.height, math.degrees(PHOTO_HFOV),
                       grid=view.grid, site=site, effort=effort)


# ---------------------------------------------------------------- the run

def scenes_all() -> List[str]:
    """Return every scene that has a scenario file."""
    return sorted(os.path.basename(p)[:-5]
                  for p in glob.glob(os.path.join(HERE, 'scenarios', '*.yaml')))


def prepare(scene: str, generated: str = GENERATED) -> None:
    """
    Generate a scene's world, map and truth from its scenario file if they are not there.

    sim/generated/ is not in the repository, and a flight generates only the scene it
    flies. A scene that is there is left as it is.
    """
    wanted = ('truth.json', 'map.yaml', f'wukong_{scene}.sdf')
    if all(os.path.exists(os.path.join(generated, scene, f)) for f in wanted):
        return
    source = os.path.join(HERE, 'scenarios', f'{scene}.yaml')
    if not os.path.exists(source):
        raise FileNotFoundError(f'no scene {scene}: neither {os.path.join(generated, scene)} '
                                f'nor {source}')
    print(f'[outline] generating {scene}', flush=True)
    subprocess.run([sys.executable, os.path.join(HERE, 'scenario.py'), source,
                    '--out', generated], check=True, stdout=subprocess.DEVNULL)


def measure(scene: str, view: View, marked: str, truth: Truth, tris: np.ndarray, engine: Any,
            out_dir: str, effort: str, round_no: int = 0, site: Optional[str] = None
            ) -> Dict[str, Any]:
    """
    Ask about one marked picture (mark) and score the answer; return the row of results.

    The picture is only read here: several rounds may ask about it at once.
    """
    from wukong_mission import llm
    seen = see(truth, tris, camera_at(truth, view))
    row: Dict[str, Any] = {'scene': scene, 'view': view.name, 'round': round_no, 'site': site}
    try:
        answer = ask(engine, marked, view, effort, site)
    except llm.LlmError as e:
        row.update(ok=False, why=str(e))
        return row
    outline = [(p['x'], p['y']) for p in answer['target']]
    row.update(score(outline, seen))
    row.update(
        answer=answer, top_error_m=round(answer['top_height_m'] - truth.top, 2),
        kind=answer['kind'], others=len(answer['others']), others_true=len(truth.others),
        trees=len(answer['trees']), trees_true=len(truth.trees), seconds=answer['seconds'])
    draw_scored(marked, os.path.join(out_dir, f'{scene}_{view.name}_scored{round_no or ""}.jpg'),
                outline, seen)
    return row


def _plan(truth: Truth, tris: np.ndarray, lo: np.ndarray, size: Tuple[int, int], res: float
          ) -> np.ndarray:
    """
    Return the mask of the target's true roofs seen from straight above, as a map has them.

    Drawn from the scene's triangles, not from the truth's footprints: those give a
    shed roof an overhang at its ends and its back that it has not (tree_corner's
    porch, 0.5 m at each end). One home of a row is its row within the home's part.
    size: (columns, rows); lo: the (north, east) of the first cell's corner.
    """
    from PIL import Image, ImageDraw

    def mask(polys: Sequence[np.ndarray]) -> np.ndarray:
        img = Image.new('1', size, 0)
        d = ImageDraw.Draw(img)
        for p in polys:
            d.polygon([(float((e - lo[1]) / res), float((n - lo[0]) / res)) for n, e in p], fill=1)
        return np.asarray(img, bool)
    mid = tris.mean(axis=1)[:, [1, 0]] if len(tris) else np.zeros((0, 2))
    keep = np.zeros(len(tris), bool)
    for corners, _ in truth.whole or truth.target:
        keep |= _inside(mid, corners, 0.3)         # the gutters hang just outside the roof
    out = mask(list(tris[keep][:, :, [1, 0]]))
    if truth.whole:
        out = out & mask([np.asarray(truth.target[0][0], float)])
    return out


def _true_plan(truth: Truth, tris: np.ndarray, more: Sequence[Point] = (), res: float = 0.05
               ) -> Tuple[np.ndarray, np.ndarray]:
    """Return _plan's mask, with room for the points more too, and its first corner."""
    roofs = [np.asarray(c, float) for c, _ in truth.target]
    pts = np.vstack([np.asarray(more, float).reshape(-1, 2)] + roofs)
    lo = pts.min(axis=0) - 2.0
    size = tuple(int(v) for v in np.ceil((pts.max(axis=0) + 2.0 - lo) / res)[::-1])
    return _plan(truth, tris, lo, size, res), lo


def score_plan(outline: Sequence[Point], truth: Truth, tris: np.ndarray, res: float = 0.05
               ) -> Dict[str, Any]:
    """
    Measure an outline on the map (north, east) against the target's true roofs in plan.

    The true roofs are the scene's, seen from straight above, without perspective, as
    a map has them (_plan). Returns ok, iou and the edge error's median, 95th
    percentile and largest value in metres, both ways, as score does for a picture.
    """
    from PIL import Image, ImageDraw
    mine = np.asarray(outline, float).reshape(-1, 2)
    if len(mine) < 3 or not truth.target:
        return {'ok': False, 'why': 'fewer than three corners, or no roof'}
    b, lo = _true_plan(truth, tris, mine, res)
    img = Image.new('1', b.shape[::-1], 0)
    ImageDraw.Draw(img).polygon([(float((e - lo[1]) / res), float((n - lo[0]) / res))
                                 for n, e in mine], fill=1)
    a = np.asarray(img, bool)
    ea, eb = _border(a), _border(b)
    if not len(ea) or not len(eb):
        return {'ok': False, 'why': 'no edge'}
    err = np.concatenate([_nearest(ea, eb)[0], _nearest(eb, ea)[0]]) * res
    return {'ok': True, 'iou': round(float((a & b).sum() / (a | b).sum()), 3),
            'edge_m': round(float(np.median(err)), 2),
            'edge_p95_m': round(float(np.percentile(err, 95)), 2),
            'edge_max_m': round(float(err.max()), 2)}


def _border(m: np.ndarray) -> np.ndarray:
    """Return the cells of a mask with one beside them that is not in it: (N, 2)."""
    p = np.pad(m, 1)
    return np.argwhere(m & ~(p[:-2, 1:-1] & p[2:, 1:-1] & p[1:-1, :-2] & p[1:-1, 2:]))


def height_errors(corners: Sequence[Sequence[float]], truth: Truth, tris: np.ndarray,
                  near: float = 1.0, inset: float = 0.3, res: float = 0.05) -> List[float]:
    """
    Return how far (m) each corner's height is from the target's true roof at its edge.

    corners: (north, east, height). The true height is the scene's surface inset
    inside the edge of the true roofs in plan (clear of the gutter), within near of the
    corner (else at the nearest such point); where two levels meet there, the one
    closer in height.
    """
    import raycast
    if not len(corners):
        return []
    inner, lo = _true_plan(truth, tris, res=res)
    for _ in range(int(round(inset / res))):
        p = np.pad(inner, 1)
        inner = inner & p[:-2, 1:-1] & p[2:, 1:-1] & p[1:-1, :-2] & p[1:-1, 2:]
    edge = lo + (_border(inner)[::3] + 0.5) * res
    # hit_triangles takes the rays of one origin, so each point is asked on its own.
    down, sky = np.array([[0.0, 0.0, -1.0]]), 100.0
    high = np.array([sky - raycast.hit_triangles(np.array([e, n, sky]), down, tris)[0]
                     for n, e in edge])
    out = []
    for n, e, h in corners:
        d = np.hypot(edge[:, 0] - n, edge[:, 1] - e)
        mine = d <= max(near, float(d.min()) + 1e-6)
        out.append(round(float(np.abs(high[mine] - h).min()), 2))
    return out


def score_flight(marks: Sequence[Dict[str, Any]], truth: Truth, tris: np.ndarray,
                 poses: Any = None, out_dir: Optional[str] = None) -> List[Dict[str, Any]]:
    """
    Score the outlines a flight's model marked from above (the mission's outline.json).

    Each is measured in its own picture twice. as_flown: against the truth drawn by
    the pose the drone took the photo at, as it believed it; that is the mark with
    the drone's pose error, each roof at its own height. true_pose: against the truth
    drawn by the vehicle's true pose at that time
    (poses: evaluate.TruePoses, a simulation's record); that is the model's mark
    alone. pose_error is the believed pose less the true one: north, east and height
    in metres, heading in degrees. placed: the outline the flight saved on its map,
    every corner on the one level it was placed at (score_plan against the true roofs
    in plan); a roof lower than that level lies too near the point below the camera.
    measured: the outline with each corner at the height the survey's depth gave it
    (outline.measure), scored the same way, with how many corners were measured
    and their heights' largest error (height_errors). The flight measures its last
    outline only: not ok if that has no corners; left out if the file is from before
    there were any (2026-12-19). With out_dir, the picture the
    model saw is written with the truth by the true pose (green) and the outline
    (magenta) on it.
    """
    rows = []
    for k, m in enumerate(marks, 1):
        px = [(p['x'], p['y']) for p in (m.get('answer') or {}).get('target', [])]
        pose = list(m['pose'])
        row: Dict[str, Any] = {'photo': m.get('photo'), 'why': m.get('why', ''),
                               'cut_by_picture': (m.get('answer') or {}).get('cut_by_picture')}
        if len(px) >= 3:
            row['as_flown'] = score(px, see(truth, tris, pose))
        if len(m.get('outline') or []) >= 3:
            row['placed'] = score_plan(m['outline'], truth, tris)
            row['placed_at_m'] = m.get('height')
        corners = m.get('corners') or []
        if corners:
            row['measured'] = score_plan([c[:2] for c in corners], truth, tris)
            off = height_errors([c[:3] for c in corners if c[3]], truth, tris)
            row['measured'].update(corners=len(corners), seen=len(off), height_errors_m=off)
        elif 'corners' in m and k == len(marks):
            row['measured'] = {'ok': False, 'why': 'no corner was given a height by depth'}
        true = poses.at(m.get('taken')) if poses is not None else None
        if true is not None:
            real = list(true[:4]) + pose[4:]
            turn = (pose[3] - true[3] + math.pi) % (2 * math.pi) - math.pi
            row['pose_error'] = [round(pose[0] - true[0], 2), round(pose[1] - true[1], 2),
                                 round(pose[2] - true[2], 2), round(math.degrees(turn), 1)]
            if len(px) >= 3:
                seen = see(truth, tris, real)
                row['true_pose'] = score(px, seen)
                marked = os.path.join(out_dir or '', f'target_from_above_{k}_marked.jpg')
                if out_dir and os.path.isfile(marked):
                    draw_scored(marked, os.path.join(out_dir, f'target_from_above_{k}_scored.jpg'),
                                px, seen)
        rows.append(row)
    return rows


def flight(mission_dir: str, scene: str, poses_path: Optional[str] = None,
           good_m: float = 0.5) -> int:
    """Print the scores of a flight's outlines; return 0 if there is one and the last is good."""
    import raycast
    path = os.path.join(mission_dir, 'outline.json')
    if not os.path.isfile(path):
        print(f'[outline] no outline.json in {mission_dir}: no photo from above was marked')
        return 1
    with open(path, encoding='utf-8') as f:
        marks = json.load(f)
    poses = None
    if poses_path is None:
        near = [os.path.join(d, 'truth_poses.jsonl')
                for d in (mission_dir, os.path.dirname(os.path.abspath(mission_dir)))]
        poses_path = next((c for c in near if os.path.isfile(c)), None)
    if poses_path:
        from evaluate import TruePoses
        poses = TruePoses(poses_path)
    prepare(scene)
    truth = load_truth(scene)
    tris = raycast.load_triangles(os.path.join(GENERATED, scene, f'wukong_{scene}.sdf'))
    rows = score_flight(marks, truth, tris, poses, mission_dir)

    def said(r: Optional[Dict[str, Any]]) -> str:
        if r is None:
            return 'not scored'
        if not r['ok']:
            return r['why']
        return (f'edge {r["edge_m"]:.2f} m, 95% {r["edge_p95_m"]:.2f} m, max '
                f'{r["edge_max_m"]:.2f} m, IoU {r["iou"]:.3f}, on others {r["on_others"]:.3f}, '
                f'in picture {r["in_picture"]:.3f}')
    for k, r in enumerate(rows, 1):
        print(f'photo {k} ({r["photo"]})' + (f': no outline: {r["why"]}' if r['why'] else '')
              + (' [cut by the picture, it said]' if r.get('cut_by_picture') else ''))
        if 'pose_error' in r:
            e = r['pose_error']
            print(f'  pose error (believed less true): north {e[0]:+.2f} m, east {e[1]:+.2f} m, '
                  f'height {e[2]:+.2f} m, heading {e[3]:+.1f} deg')
        if 'as_flown' in r:
            print(f'  as flown (by the pose the drone believed): {said(r["as_flown"])}')
            print(f'  the mark alone (by the true pose):         {said(r.get("true_pose"))}')
        p = r.get('placed')
        if p is not None and p['ok']:
            print(f'  the outline as saved on the map, all on the level {r["placed_at_m"]:.1f} m: '
                  f'edge {p["edge_m"]:.2f} m, 95% {p["edge_p95_m"]:.2f} m, max '
                  f'{p["edge_max_m"]:.2f} m, IoU {p["iou"]:.3f}')
        p = r.get('measured')
        if p is not None and not p['ok']:
            print(f'  the outline with its heights by depth: {p["why"]}')
        elif p is not None:
            print(f'  the outline with its heights by depth: edge {p["edge_m"]:.2f} m, 95% '
                  f'{p["edge_p95_m"]:.2f} m, max {p["edge_max_m"]:.2f} m, IoU {p["iou"]:.3f}; '
                  f'{p["seen"]} of {p["corners"]} corners measured, heights off by '
                  f'{max(p["height_errors_m"], default=0.0):.2f} m at most')
    with open(os.path.join(mission_dir, 'outline_score.json'), 'w', encoding='utf-8') as f:
        json.dump(rows, f, indent=1)
    last = rows[-1].get('true_pose') or rows[-1].get('as_flown') if rows else None
    good = bool(last and last.get('ok') and last['edge_p95_m'] <= good_m
                and last['in_picture'] >= WHOLE)
    said_last = (f'the last outline is {"within" if good else "NOT within"} {good_m:g} m of the '
                 f'truth at the 95th percentile with the target whole in the picture')
    p = rows[-1].get('measured') if rows else None
    if p is not None:
        right = bool(p['ok'] and p['edge_p95_m'] <= good_m
                     and max(p['height_errors_m'], default=math.inf) <= good_m)
        good = good and right
        said_last += (f'; on the map, with its heights by depth, it and they are '
                      f'{"within" if right else "NOT within"} {good_m:g} m')
    print(said_last)
    return 0 if good else 1


def summary(rows: Sequence[Dict[str, Any]], good_m: float) -> List[str]:
    """Return the summary's lines: by view, the medians and how many outlines are good."""
    lines = [f'{"view":<10} {"asked":>5} {"answered":>8} {"edge m":>7} {"p95 m":>6} '
             f'{"IoU":>5} {"on others":>9} {"whole, p95<=" + format(good_m, "g"):>15} '
             f'{"top err m":>9}']
    for v in VIEWS:
        mine = [r for r in rows if r['view'] == v.name]
        ok = [r for r in mine if r.get('ok')]
        if not mine:
            continue
        if not ok:
            lines.append(f'{v.name:<10} {len(mine):>5} {0:>8}')
            continue
        med = {k: float(np.median([r[k] for r in ok]))
               for k in ('edge_m', 'edge_p95_m', 'iou', 'on_others')}
        good = sum(r['edge_p95_m'] <= good_m and r['in_picture'] >= WHOLE for r in ok)
        top = float(np.median([abs(r['top_error_m']) for r in ok]))
        lines.append(f'{v.name:<10} {len(mine):>5} {len(ok):>8} {med["edge_m"]:>7.2f} '
                     f'{med["edge_p95_m"]:>6.2f} {med["iou"]:>5.2f} {med["on_others"]:>9.3f} '
                     f'{good:>15} {top:>9.1f}')
    return lines


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('scenes', nargs='*', help='scene names (default: all)')
    ap.add_argument('--engine', help='name or name:model (default: the engine in use)')
    ap.add_argument('--effort', default='medium')
    ap.add_argument('--photos', help='a directory of photos from an earlier run, to reuse')
    ap.add_argument('--render-only', action='store_true', help='make the photos and stop')
    ap.add_argument('--views', help='comma-separated view names (default: all)')
    ap.add_argument('--good', type=float, default=0.5,
                    help='an outline counts as good with its 95th percentile within this (m)')
    ap.add_argument('--out', help='where to write (default log/outline_check/<time>-<engine>)')
    ap.add_argument('--repeat', type=int, default=1,
                    help='ask each picture this many times: answers vary from one ask to the next')
    ap.add_argument('-j', type=int, default=4, help='questions asked at once')
    ap.add_argument('--flight', metavar='DIR',
                    help='score the outlines of a flight instead: its mission directory '
                         '(outline.json), for the one scene named')
    ap.add_argument('--poses', help='with --flight: the true poses recorded by '
                                    'sim/truth_pose.py (default: truth_poses.jsonl beside it)')
    args = ap.parse_args(argv)
    if args.flight:
        if len(args.scenes) != 1:
            ap.error('--flight needs the one scene that was flown')
        sys.path.insert(0, HERE)
        return flight(args.flight, args.scenes[0], args.poses, args.good)

    sys.path[:0] = [HERE, os.path.join(ROOT, 'src', 'wukong_mission')]
    from wukong_mission import llm
    scenes = args.scenes or scenes_all()
    views = [v for v in VIEWS if not args.views or v.name in args.views.split(',')]
    engine = None
    tag = 'photos'
    if not args.render_only:
        try:
            engine = llm.make_engine(args.engine)
        except llm.LlmError as e:
            print(f'[outline] {e}', file=sys.stderr)
            return 2
        tag = llm.describe(engine).replace(':', '-')
    out_dir = args.out or os.path.join(ROOT, 'log', 'outline_check',
                                       time.strftime('%Y%m%d-%H%M%S') + '-' + tag)
    os.makedirs(out_dir, exist_ok=True)

    try:
        for s in scenes:
            prepare(s)
    except (FileNotFoundError, subprocess.CalledProcessError) as e:
        print(f'[outline] {e}', file=sys.stderr)
        return 2
    truths = {s: load_truth(s) for s in scenes}
    photos: Dict[Tuple[str, str], str] = {}
    for s in scenes:
        if args.photos:
            for v in VIEWS:
                if v.camera is None:
                    photos[s, v.name] = os.path.join(args.photos, f'{s}_{v.name}.jpg')
            missing = [p for (sc, _), p in photos.items() if sc == s and not os.path.exists(p)]
            if missing:
                print(f'[outline] no photo {missing[0]}', file=sys.stderr)
                return 2
            continue
        if simulation_running():
            print('[outline] a simulation is running (px4 or gz sim): stop it first',
                  file=sys.stderr)
            return 2
        print(f'[outline] rendering {s}', flush=True)
        for name, path in render(s, truths[s], out_dir).items():
            photos[s, name] = path
    if args.render_only:
        print(f'[outline] photos in {out_dir}')
        return 0

    import raycast
    tris = {s: raycast.load_triangles(os.path.join(GENERATED, s, f'wukong_{s}.sdf'))
            for s in scenes}
    sites = {s: site_kind(s) for s in scenes}
    # Marked once, before any question: the rounds of a picture read the same file.
    marked = {(s, v.name): mark(photos[s, v.camera or v.name],
                                os.path.join(out_dir, f'{s}_{v.name}_marked.jpg'), v.grid)
              for s in scenes for v in views}
    jobs = [(s, v, k) for k in range(max(1, args.repeat)) for s in scenes for v in views]
    with ThreadPoolExecutor(max_workers=max(1, args.j)) as pool:
        rows = list(pool.map(
            lambda job: measure(job[0], job[1], marked[job[0], job[1].name],
                                truths[job[0]], tris[job[0]], engine, out_dir, args.effort,
                                job[2], sites[job[0]]), jobs))
    for r in rows:
        if r.get('ok'):
            print(f'{r["scene"]:<24} {r["view"]:<10} edge {r["edge_m"]:5.2f} m  '
                  f'p95 {r["edge_p95_m"]:5.2f} m  IoU {r["iou"]:.2f}  '
                  f'on others {r["on_others"]:.3f}  in picture {r["in_picture"]:.2f}  '
                  f'top {r["top_error_m"]:+.1f} m  {r["kind"]}  {r["seconds"]:.0f} s')
        else:
            print(f'{r["scene"]:<24} {r["view"]:<10} no outline: {r.get("why")}')
    lines = summary(rows, args.good)
    print('\n' + '\n'.join(lines))
    with open(os.path.join(out_dir, 'results.json'), 'w', encoding='utf-8') as f:
        json.dump({'engine': llm.describe(engine), 'effort': args.effort,
                   'views': [v.__dict__ for v in views], 'good_m': args.good,
                   'rows': rows, 'summary': lines}, f, indent=2)
    print(f'\n[outline] results in {out_dir}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
