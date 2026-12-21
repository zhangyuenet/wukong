# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
What kind of house is this? A few photos, a ruler drawn on them, and a vision model.

Geometry finds the nearest building but cannot tell a townhouse row from one
long detached house, nor where one unit ends. A photo can. The drone draws a
ruler along the building's front (a tick every metre, numbered) and a line where
it is looking, and asks which kind of house it is and, for a row, which metres
of the ruler belong to the unit in front of it. One photo seldom holds a house:
from a front yard 10 to 12 m off, a house and its garage 18 m wide take some 75
deg, the camera 69 deg. So the drone turns on the spot and takes one to three,
left to right, the ruler on each where it falls on the building.
几何能找到最近的建筑，但分不清联排和一栋很长的独立屋，也看不出户界。照片可以。
在照片上沿建筑正面画一把每米一格的刻度尺，再画出无人机正对的位置，让视觉模型判断。

The answer only chooses which part of the building to inspect. Safety (no-fly
zones, paths) never depends on it. 判断结果只决定检查哪一部分，不影响安全。

And what is that? The rules that tell a roof from a crown by its shape are frozen,
and a neighbour's wall seen from the side is taken for a bare crown, with a tree's
margin and more. The drone photographs it with the gimbal camera, draws what depth
measured there on the photo, and asks. The answer is one piece of evidence: a
margin is narrowed only where the site prior has that building too, and the piece
lies on it as a whole (prior.agreed_pieces, HouseTask._look).
"""

from dataclasses import dataclass
import math
from typing import List, Literal, Optional, Sequence, Tuple, TYPE_CHECKING

import numpy as np
from pydantic import BaseModel, Field
from wukong_perception.geometry import project, RGB_X500_DEPTH

from . import llm

if TYPE_CHECKING:
    from wukong_perception.heightmap import Rectangle

Point = Tuple[float, float]


class HouseKind(BaseModel):
    kind: Literal['detached', 'townhouse_row', 'not_a_house'] = Field(
        description='detached: one house on its own (a garage or porch attached to it still '
                    'counts as detached). townhouse_row: several homes joined side by side '
                    'sharing walls. not_a_house: anything else.')
    storeys: int = Field(description='Storeys above ground of the house in front of the '
                                     'camera (1, 2 or 3)')
    garage: Literal['attached', 'none', 'not_visible']
    units: Optional[int] = Field(None, description='townhouse_row only: how many homes in the '
                                                   'row are visible')
    unit_from_m: Optional[float] = Field(
        None, description='townhouse_row only: ruler reading (metres) where the home under '
                          'the red line begins')
    unit_to_m: Optional[float] = Field(
        None, description='townhouse_row only: ruler reading (metres) where that home ends')
    end_unit: Optional[bool] = Field(
        None, description='townhouse_row only: true if that home is at an end of the row')
    confidence: Literal['low', 'medium', 'high']
    notes: str = Field(description='What in the photo supports the answer, in one sentence')


@dataclass
class Classification:
    kind: str
    storeys: int
    garage: str
    unit: Optional[Tuple[Tuple[float, float], Tuple[float, float]]]   # (north, east) ends
    end_unit: Optional[bool]
    confidence: str
    notes: str
    source: str                       # 'site' (confirmed), 'model', or 'default'

    def describe(self) -> str:
        if self.kind == 'townhouse_row':
            where = 'an end unit' if self.end_unit else 'a middle unit'
            return (f'townhouse row, {where}, {self.storeys} storey(s), garage: {self.garage} '
                    f'({self.source}, {self.confidence} confidence)')
        return (f'{self.kind}, {self.storeys} storey(s), garage: {self.garage} '
                f'({self.source}, {self.confidence} confidence)')


class WhatIsIt(BaseModel):
    kind: Literal['building', 'tree', 'other', 'cannot_tell'] = Field(
        description='building: part of a house, garage or shed (a wall, a roof, an eave, a '
                    'gutter, a chimney). tree: a tree or a shrub, a hedge, branches or leaves. '
                    'other: anything else (a pole, a fence, a car). cannot_tell: nothing in '
                    'the outline can be made out.')
    confidence: Literal['low', 'medium', 'high']
    notes: str = Field(description='What in the photo supports the answer, in one sentence')


LOOK_PROMPT = """\
You look at one photo a small drone took while it surveys a house from the air. \
Its depth camera measured something there: it is drawn on the photo as magenta \
dots, the highest points measured, inside a magenta outline. The drone keeps \
2 m from buildings and more from trees, whose thin branches its depth camera \
does not see, so it must know which of the two this is. Say what the outlined \
thing is. Answer building only if all of what the dots mark is part of a \
building; if any of it is a tree or a shrub, answer tree. What lies outside the \
outline does not count.
"""


SYSTEM_PROMPT = """\
You look at photos a small drone took of the house it is about to inspect, \
from one spot in front of it: when there are several, it turned on the spot \
between them, left to right, so that together they show the whole building and \
what lies beyond its ends. A ruler has been drawn along the front of the \
building in each: yellow ticks every metre, numbered every two metres; the same \
reading is the same point of the building in every photo. The red vertical \
line, in the photo taken straight at the house, marks where the drone is \
looking: the home that line falls on is the one to inspect. Answer from what is \
visible only. From one spot a gap between two buildings can hide behind a \
corner: a neighbour's side wall, running back from the street, then seems to \
meet the house's corner. Homes in a row are joined along one front, in line \
with each other.

For a townhouse row, find where that home begins and ends along the ruler: \
the boundaries between homes are usually where walls change colour or \
material, at downspouts, at a step in the roof, or halfway between two \
front doors. Read the boundaries off the ruler as precisely as you can.
"""


def annotate(photo: str, front: Tuple[Tuple[float, float], Tuple[float, float]],
             height: float, pose: Sequence[float], out: str, aim: bool = True
             ) -> Optional[str]:
    """
    Draw the ruler along the building front and, if aim, the line of sight; return out.

    front: the front's two ends (north, east); the ruler reads 0 at front[0].
    height: where to draw it (m, the vehicle's altitude frame). None if fewer
    than two of the ruler's ticks fall in the photo.
    返回带刻度尺的照片路径；刻度尺在 front[0] 处读数为 0。
    """
    from PIL import Image, ImageDraw
    a, b = np.array(front[0], float), np.array(front[1], float)
    length = float(np.linalg.norm(b - a))
    if length < 1.0:
        return None
    with Image.open(photo) as img:
        img = img.convert('RGB')
    draw = ImageDraw.Draw(img)
    w, h = img.size
    ticks = []
    for m in range(int(length) + 1):
        p = a + (b - a) * (m / length)
        u, v, d = project(np.array([[p[0], p[1], height]]), RGB_X500_DEPTH, pose)[0]
        if d > 0.5 and -50 <= u <= w + 50:
            ticks.append((m, u, v))
    if len(ticks) < 2:
        return None
    draw.line([(u, v) for _, u, v in ticks], fill=(255, 220, 0), width=4)
    for m, u, v in ticks:
        big = m % 2 == 0
        draw.line([(u, v - (22 if big else 12)), (u, v + (22 if big else 12))],
                  fill=(255, 220, 0), width=4 if big else 2)
        if big:
            draw.rectangle([u - 16, v + 26, u + 16, v + 56], fill=(0, 0, 0))
            draw.text((u - 10, v + 30), str(m), fill=(255, 220, 0))
    if aim:
        draw.line([(w / 2, 0), (w / 2, h)], fill=(255, 0, 0), width=3)
    img.save(out, quality=92)
    return out


def in_photo(points: np.ndarray, pose: Sequence[float],
             size: Optional[Tuple[float, float]] = None) -> np.ndarray:
    """
    Return which points (north, east, height) fall in the picture of a photo taken at pose.

    pose: as photo_project takes it (with the gimbal's pitch and roll for a gimbal
    photo). size: the picture's width and height in pixels; the camera's own if not
    given. A point counts only more than 0.5 m in front of the camera.
    """
    from wukong_perception.geometry import photo_project, RGB_GIMBAL, RGB_X500_DEPTH
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    if not len(pts):
        return np.zeros(0, dtype=bool)
    if size is None:
        k = RGB_GIMBAL if len(pose) >= 8 else RGB_X500_DEPTH
        size = (2 * k.cx, 2 * k.cy)
    w, h = size
    uvd = photo_project(pts, pose)
    return ((uvd[:, 2] > 0.5) & (uvd[:, 0] >= 0) & (uvd[:, 0] < w)
            & (uvd[:, 1] >= 0) & (uvd[:, 1] < h))


def outline(photo: str, points: np.ndarray, pose: Sequence[float], out: str,
            pad: int = 14) -> Optional[str]:
    """
    Draw points (north, east, height) on the photo, and an outline round them; return out.

    pose: as photo_project takes it (with the gimbal's pitch and roll for a gimbal
    photo). The outline is the points' convex hull grown by pad pixels. None if
    fewer than half of the points fall in the picture (in_photo).
    """
    from PIL import Image, ImageDraw
    from wukong_perception.geometry import photo_project
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    if not len(pts):
        return None
    with Image.open(photo) as img:
        img = img.convert('RGB')
    w, h = img.size
    uvd = photo_project(pts, pose)
    inside = in_photo(pts, pose, (w, h))
    if 2 * int(inside.sum()) < len(pts):
        return None
    uv = uvd[inside, :2]
    around = np.array([(pad * math.cos(a), pad * math.sin(a))
                       for a in np.linspace(0.0, 2 * math.pi, 16, endpoint=False)])
    hull = _hull((uv[:, None, :] + around[None, :, :]).reshape(-1, 2))
    draw = ImageDraw.Draw(img)
    magenta = (255, 0, 255)
    draw.line([tuple(p) for p in hull] + [tuple(hull[0])], fill=magenta, width=3)
    for u, v in uv:
        draw.ellipse([u - 2, v - 2, u + 2, v + 2], fill=magenta)
    img.save(out, quality=92)
    return out


def _hull(p: np.ndarray) -> np.ndarray:
    """Return the convex hull of 2-D points, in order (Andrew's monotone chain)."""
    pts = sorted(set(map(tuple, np.round(p, 2))))
    if len(pts) < 3:
        return np.array(pts)

    def cross(o, a, b) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower: list = []
    for q in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], q) <= 0:
            lower.pop()
        lower.append(q)
    upper: list = []
    for q in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], q) <= 0:
            upper.pop()
        upper.append(q)
    return np.array(lower[:-1] + upper[:-1])


Photo = Tuple[str, Sequence[float]]       # (path, pose)


class _ClassifyHouse:
    """Shared by the real classifier: annotate, ask, convert."""

    def classify_house(self, photos: Sequence[Photo], aim: int, front: Tuple[Point, Point],
                       height: float, out_dir: str) -> 'Classification':
        """
        Judge the house from photos, left to right; photos[aim] looks at the home.

        The one looking at the home must show the ruler; one turned aside that
        shows too little of it goes as it was taken.
        """
        import os
        marked = []
        for k, (path, pose) in enumerate(photos):
            side = '' if k == aim else ('_left' if k < aim else '_right')
            out = os.path.join(out_dir, f'house_overview_ruler{side}.jpg')
            done = annotate(path, front, height, pose, out, aim=k == aim)
            if done is None and k == aim:
                raise ValueError('the building front is not in the photo')
            marked.append(done or path)
        return from_answer(self.classify(marked, aim), front)

    def what_is_it(self, photo: Photo, points: np.ndarray, out: str) -> WhatIsIt:
        """
        Say what was measured at points (north, east, height), from a photo of it.

        out: where the photo is saved with the points drawn on it, as the model is
        shown it. Raises ValueError if they are not in the photo.
        """
        path, pose = photo
        if outline(path, points, pose, out) is None:
            raise ValueError('what was measured is not in the photo')
        return self.look(out)

    def look(self, outlined: str) -> WhatIsIt:
        raise NotImplementedError


class ModelClassifier(_ClassifyHouse):
    """Judges the house with the AI engine (llm.make_engine() if none is given)."""

    def __init__(self, engine: Optional[llm.Engine] = None, effort: str = 'medium') -> None:
        self.engine = engine if engine is not None else llm.make_engine()
        self.effort = effort

    def classify(self, annotated: Sequence[str], aim: int = 0) -> HouseKind:
        parts: List[llm.Part] = []
        for k, path in enumerate(annotated):
            how = ('straight at the house' if k == aim
                   else 'turned left' if k < aim else 'turned right')
            parts += [llm.Text(f'Photo {k + 1} of {len(annotated)}: {how}.'), llm.image(path)]
        parts.append(llm.Text('What kind of house is the drone looking at?'))
        return self.engine.ask(SYSTEM_PROMPT, parts, HouseKind, effort=self.effort,
                               max_tokens=4000)

    def look(self, outlined: str) -> WhatIsIt:
        parts: List[llm.Part] = [llm.image(outlined),
                                 llm.Text('What is the outlined thing the dots mark?')]
        return self.engine.ask(LOOK_PROMPT, parts, WhatIsIt, effort=self.effort,
                               max_tokens=2000)

    def mark_target(self, photo: Photo, out: str, ground: float, hfov_deg: float,
                    site: Optional[str] = None) -> dict:
        """
        Mark the target home on a photo taken straight down from above it (outline.py).

        photo: its path and the gimbal photo's pose. out: where the picture is saved
        as the model is shown it. ground: the ground's level in the pose's frame.
        site: what the owner said the home is (a key of outline.KINDS). Returns the
        answer, outline.Overview's fields, in the picture's pixels.
        """
        from . import outline as ol
        path, pose = photo
        return ol.ask(self.engine, ol.mark(path, out), pose[2] - ground, hfov_deg,
                      ol.up_note(pose[3]), site=site, effort=self.effort)


class RecordedClassifier(_ClassifyHouse):
    """
    Sim only: gives an answer a model once gave (a HouseKind, as JSON) instead of asking.

    To fly again with the same judgement, such as a wrong one met in Gazebo. The
    ruler readings are placed on the ground with this flight's ruler.
    仅用于仿真：不问模型，直接给出模型曾经的回答（HouseKind 的 JSON），用来带着同样的判断
    再飞一次，比如 Gazebo 中遇到的一次误判。刻度读数按这次飞行画的刻度尺换算到地面。
    """

    def __init__(self, path: str) -> None:
        with open(path) as f:
            self.answer = HouseKind.model_validate_json(f.read())

    def classify(self, annotated: Sequence[str], aim: int = 0) -> HouseKind:
        return self.answer


def from_answer(ans: HouseKind, front: Tuple[Point, Point],
                source: str = 'model') -> Classification:
    """Turn ruler readings into the unit's ends on the ground (north, east)."""
    unit = None
    if (ans.kind == 'townhouse_row' and ans.unit_from_m is not None
            and ans.unit_to_m is not None):
        a, b = np.array(front[0], float), np.array(front[1], float)
        length = float(np.linalg.norm(b - a))
        lo, hi = sorted((ans.unit_from_m, ans.unit_to_m))
        if hi - lo >= 2.0 and length > 0:
            pa = a + (b - a) * (max(lo, -2.0) / length)
            pb = a + (b - a) * (min(hi, length + 2.0) / length)
            unit = ((round(float(pa[0]), 2), round(float(pa[1]), 2)),
                    (round(float(pb[0]), 2), round(float(pb[1]), 2)))
    return Classification(ans.kind, ans.storeys, ans.garage, unit, ans.end_unit,
                          ans.confidence, ans.notes, source)


def front_of(rect: 'Rectangle', viewer: Point) -> Tuple[Point, Point]:
    """Return the rectangle's side facing the viewer, ends ordered left to right as seen."""
    hu, hv = rect.length / 2, rect.width / 2
    sides = [((hu, -hv), (hu, hv)), ((-hu, hv), (-hu, -hv)),
             ((-hu, -hv), (hu, -hv)), ((hu, hv), (-hu, hv))]
    best = min(sides, key=lambda s: math.dist(rect.to_ne(*[(s[0][k] + s[1][k]) / 2
                                                           for k in range(2)]), viewer))
    p, q = rect.to_ne(*best[0]), rect.to_ne(*best[1])
    # Left to right as seen from the viewer: cross product sign. 从观察者看从左到右。
    d = (q[0] - p[0], q[1] - p[1])
    to_p = (p[0] - viewer[0], p[1] - viewer[1])
    if to_p[0] * d[1] - to_p[1] * d[0] < 0:
        p, q = q, p
    return p, q


class TruthClassifier:
    """
    Sim only: answers what a perfect look at the photo would, from the scenario's truth.

    Stands in for the model offline, as FakeJudge does for the photo judgements.
    仅用于仿真：离线时用场景真值代替模型判断房屋类型，与 FakeJudge 的作用相同。
    """

    def __init__(self, truth: dict) -> None:
        self.truth = truth

    @classmethod
    def beside(cls, map_path: str) -> Optional['TruthClassifier']:
        """Load the truth generated next to a sim map (truth.json); None if there is none."""
        import json
        import os
        path = os.path.join(os.path.dirname(os.path.abspath(map_path)), 'truth.json')
        if not os.path.isfile(path):
            return None
        with open(path) as f:
            truth = json.load(f)
        return cls(truth) if 'buildings' in truth or 'house' in truth else None

    def classify_house(self, photos: Sequence[Photo], aim: int, front: Tuple[Point, Point],
                       height: float, out_dir: str) -> 'Classification':
        for b in self.truth.get('buildings', []):
            if not b['target']:
                continue
            if b['kind'] == 'row':
                u = next(u for u in b['units'] if u['target'])
                end = u['unit'] in (1, len(b['units']))
                return Classification('townhouse_row', 2, 'none', (tuple(u['from']),
                                      tuple(u['to'])), end, 'high', 'from the truth', 'truth')
            return Classification('detached', 2, 'attached', None, None, 'high',
                                  'from the truth', 'truth')
        # An M2 scenario: one single-storey house. M2 场景：一栋单层房屋。
        return Classification('detached', 1, 'none', None, None, 'high', 'from the truth',
                              'truth')

    def what_is_it(self, photo: Photo, points: np.ndarray, out: str) -> WhatIsIt:
        """
        Answer building if every point is a building's (on_buildings), tree if not.

        Offline, a look never makes a margin smaller than it ought to be.
        """
        pts = np.asarray(points, dtype=float).reshape(-1, 3)
        if len(pts) and on_buildings(pts, self.truth).all():
            return WhatIsIt(kind='building', confidence='high', notes='from the truth')
        return WhatIsIt(kind='tree', confidence='high', notes='from the truth')

    def mark_target(self, photo: Photo, out: str, ground: float, hfov_deg: float,
                    site: Optional[str] = None) -> dict:
        """
        Mark the target on a photo from above as a faultless model would (truth_outline).

        So that an offline flight goes the way a flight with a model does: the
        outline first, the survey laid out by it, and what of it no eave was measured
        along reported. Without it an offline flight had no outline at all, and an
        edge the depth never saw was neither photographed nor reported (three of
        some 25 flights of tree_corner, 2026-12-20 and 21). Drawn by the pose the
        photo is believed taken at, the one the answer is then placed by: the
        outline lands where the truth has it, without the pose's error a real
        photo carries (sim/mission_check.py draws it by the true pose).
        """
        from .truth_outline import perfect_answer, read_truth
        return perfect_answer(read_truth(self.truth), photo[1])


def on_buildings(points: np.ndarray, truth: dict, grow: float = 0.5,
                 branch: float = 0.3) -> np.ndarray:
    """
    Return which points (north, east, height) are a building's, by a sim scene's truth.

    A building's: within grow of one of its footprints and no higher than grow above
    that footprint's top (what the depth camera measures under an eave and beside a
    wall), and farther than branch from every box of the scene's trees and poles
    (truth "obstacles"): a tree's branches by a wall, or over it, are not the wall.
    Heights above the scene's ground, as the takeoff point's. The evaluator scores the
    model's answers by the same (sim/evaluate.py).
    """
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    out = np.zeros(len(pts), dtype=bool)
    if not len(pts):
        return out
    for b in truth.get('buildings', []):
        for f in b.get('footprints', []):
            top = float(f.get('top', b.get('height', math.inf)))
            corners = np.asarray(f['corners'], dtype=float)
            low = pts[:, 2] <= top + grow
            out |= low & np.array([_on_footprint(p[:2], corners, grow) for p in pts])
    rows = [r for o in truth.get('obstacles', []) for r in o.get('boxes', [])]
    if rows and out.any():
        out &= _box_distance(pts, np.asarray(rows, dtype=float).reshape(-1, 9)) > branch
    return out


def _box_distance(points: np.ndarray, rows: np.ndarray) -> np.ndarray:
    """
    Return each point's (north, east, height) distance to the nearest box (0 inside one).

    rows: (x, y, z, roll, pitch, yaw, size x, y, z), SDF style, x east, y north, as the
    scene's truth keeps its trees (sim/raycast.py reads them the same).
    """
    def rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
        cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                         [-sp, cp * sr, cp * cr]])
    enu = points[:, [1, 0, 2]]
    r = np.array([rot(*q[3:6]) for q in rows])
    local = np.einsum('bkj,pbk->pbj', r, enu[:, None, :] - rows[None, :, :3])
    q = np.maximum(np.abs(local) - rows[None, :, 6:9] / 2.0, 0.0)
    return np.linalg.norm(q, axis=2).min(axis=1)


def _on_footprint(p: np.ndarray, corners: np.ndarray, grow: float) -> bool:
    """Return whether p lies within grow of the polygon corners (inside counts)."""
    inside = False
    n = len(corners)
    for k in range(n):
        a, b = corners[k], corners[(k + 1) % n]
        if (a[1] > p[1]) != (b[1] > p[1]) and \
                p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
            inside = not inside
    if inside:
        return True
    for k in range(n):
        a, b = corners[k], corners[(k + 1) % n]
        d = b - a
        t = 0.0 if not d.any() else float(np.clip(np.dot(p - a, d) / np.dot(d, d), 0.0, 1.0))
        if float(np.linalg.norm(p - (a + t * d))) <= grow:
            return True
    return False
