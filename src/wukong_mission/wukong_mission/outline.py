# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The target's outline, marked by the model on a photo taken straight down.

An operator of an inspection drone marks the structure before the close flight: on a
picture from above, a polygon round the roof. Here the model does that
(docs/OBSTACLE_AVOIDANCE.md, L0, "The target's outline first"). The drone photographs
straight down with the gimbal camera from above the target; mark() draws the point
below the drone and a pixel grid on the picture; ask() gets the model's outline in
the picture's pixels; to_ground() places those pixels on a level plane by the pose
the photo was taken at.

The outline is a decision, not geometry: it says what belongs to the target. It never
makes space free and never narrows a margin.

sim/outline_check.py measures the same question on photos rendered from a fixed
camera, against the scenes' truth.
"""

from dataclasses import dataclass, field
import math
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from pydantic import BaseModel, Field

from . import llm

PIC_W, PIC_H = 1568, 882           # the picture sent (llm.MAX_SIDE) and answered in
GRID = 100                         # px between the grid's lines

SYSTEM = """\
You are the eyes of an autonomous drone that inspects the roof gutters of one home. \
The drone has climbed over the home and photographed it looking straight down. Before \
it flies close, you mark the home on the picture, as an operator marks the structure \
to inspect: the drone will treat what lies inside your outline as the home it works \
on and everything else as something to keep away from. What the drone measures with \
its depth cameras is checked against your outline afterwards, so place the corners \
as precisely as you can and say what you cannot see.
"""

QUESTION = """\
The picture is {w} x {h} pixels. x runs right from 0 at the left edge, y runs down \
from 0 at the top edge. {up} It was taken {height:.0f} m above the ground \
with a lens that sees {hfov:.0f} degrees across.{grid} The red cross at the centre \
marks the point straight below the drone: the target home is the one under it.{site}

Answer in the picture's pixel coordinates:
- target: the outline of the target home's roofs as the picture shows them, a polygon \
with its corners in order. It follows the outer edge of all of the home's roofs \
(the eaves, where the gutters hang), with what is built onto it (a garage, a porch \
roof). If the home is one of a row of joined homes, outline that one home only. \
Where the roof runs out of the picture, follow the picture's edge and set \
cut_by_picture. Where a tree hides the edge, draw the edge where you judge it runs \
and list that stretch in hidden.
- others: the outline of every other building in the picture.
- trees: the outline of every tree's crown in the picture.
- top_height_m: your estimate of how high the target's highest point is above the \
ground, in metres.
- kind: detached, or row if the home is one of a row of joined homes.
"""

NORTH_UP = 'North is up.'
SITE_NOTE = ' The owner says the home is {kind}.'
# What the owner's word means for the mark. Told only "a detached house", the model
# left a one-storey wing out of two_storey's house on tree_corner in Gazebo
# (20261218-202204), "given the owner calls the home detached", and said the wing
# might belong: detached says the opposite, that no neighbour's roof touches this one.
KINDS = {'detached': ('a detached house: it shares no wall or roof with a neighbour, so '
                      "every roof that touches the home's roof is part of the home (a "
                      'wing, a garage, a porch)'),
         'row': 'one of a row of joined homes'}
# The map's words for the kind of house (world.WorldMap.house_kind), as KINDS has them.
MAP_KINDS = {'detached': 'detached', 'townhouse_row': 'row'}
GRID_NOTE = (' The yellow grid has a line every {g} pixels, with its x written along '
             'the top and its y along the left edge.')
COMPASS = ('north', 'north-east', 'east', 'south-east', 'south', 'south-west', 'west',
           'north-west')


class Pixel(BaseModel):
    x: float
    y: float


class Stretch(BaseModel):
    start: Pixel
    end: Pixel
    by: str = Field(description='what hides it')


class Overview(BaseModel):
    target: List[Pixel]
    cut_by_picture: bool
    hidden: List[Stretch]
    others: List[List[Pixel]]
    trees: List[List[Pixel]]
    top_height_m: float
    kind: str = Field(description='detached or row')
    note: str = Field(description='one or two sentences: what was hard to tell')


def up_note(heading: float) -> str:
    """Return the question's sentence on which way the picture's top faces (heading, rad)."""
    deg = math.degrees(heading) % 360.0
    if min(deg, 360.0 - deg) < 3.0:
        return NORTH_UP
    return (f'The top of the picture faces {COMPASS[int((deg + 22.5) // 45) % 8]} '
            f'({deg:.0f} degrees clockwise from north).')


def mark(photo: str, out: str, grid: bool = True) -> str:
    """Write the picture sent: the photo at PIC size, the centre marked, the grid if asked."""
    from PIL import Image, ImageDraw
    with Image.open(photo) as img:
        img = img.convert('RGB').resize((PIC_W, PIC_H))
    if grid:
        over = Image.new('RGBA', img.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(over)
        for x in range(GRID, PIC_W, GRID):
            d.line([(x, 0), (x, PIC_H)], fill=(255, 255, 0, 110), width=1)
        for y in range(GRID, PIC_H, GRID):
            d.line([(0, y), (PIC_W, y)], fill=(255, 255, 0, 110), width=1)
        img = Image.alpha_composite(img.convert('RGBA'), over).convert('RGB')
        d = ImageDraw.Draw(img)
        for x in range(GRID, PIC_W, GRID):
            d.rectangle([x + 2, 2, x + 34, 14], fill=(0, 0, 0))
            d.text((x + 4, 2), str(x), fill=(255, 255, 0))
        for y in range(GRID, PIC_H, GRID):
            d.rectangle([2, y + 2, 30, y + 14], fill=(0, 0, 0))
            d.text((4, y + 2), str(y), fill=(255, 255, 0))
    d = ImageDraw.Draw(img)
    cx, cy = PIC_W / 2, PIC_H / 2
    for a, b in (((cx - 14, cy), (cx + 14, cy)), ((cx, cy - 14), (cx, cy + 14))):
        d.line([a, b], fill=(255, 255, 255), width=5)
        d.line([a, b], fill=(255, 0, 0), width=3)
    img.save(out, quality=90)
    return out


def draw(marked: str, out: str, pixels: Sequence[Sequence[float]]) -> str:
    """Write the marked picture with an outline (magenta) drawn on it."""
    from PIL import Image, ImageDraw
    with Image.open(marked) as img:
        img = img.convert('RGB')
    p = [(float(x), float(y)) for x, y in pixels]
    if len(p) >= 2:
        ImageDraw.Draw(img).line(p + [p[0]], fill=(255, 0, 255), width=2)
    img.save(out, quality=90)
    return out


def ask(engine: Any, marked: str, height: float, hfov_deg: float, up: str = NORTH_UP,
        grid: bool = True, site: Optional[str] = None, effort: str = 'medium'
        ) -> Dict[str, Any]:
    """
    Ask the engine to outline the target in a marked picture; return its answer as a dict.

    height: the camera's, m above the ground. up: which way the picture's top faces
    (up_note). site: what the owner said the home is (a key of KINDS). The answer has
    Overview's fields and seconds, the time the engine took. Raises llm.LlmError.
    """
    text = QUESTION.format(w=PIC_W, h=PIC_H, up=up, height=height, hfov=hfov_deg,
                           grid=GRID_NOTE.format(g=GRID) if grid else '',
                           site=SITE_NOTE.format(kind=KINDS[site]) if site else '')
    t0 = time.time()
    answer = engine.ask(SYSTEM, [llm.image(marked), llm.Text(text)], Overview, effort=effort)
    out = answer.model_dump()
    out['seconds'] = round(time.time() - t0, 1)
    return out


def to_ground(pixels: Sequence[Sequence[float]], pose: Sequence[float], height: float
              ) -> np.ndarray:
    """
    Return where the picture's pixels (x, y) lie on the level plane at height: (N, 2).

    pose: a gimbal photo's, as MissionNode records it (north, east, height, heading,
    roll, pitch, the gimbal's pitch and roll). The inverse of geometry.photo_project
    for points at that height; the pixels are the picture sent's (PIC_W x PIC_H). A
    pixel whose ray does not go down to the plane comes out as nan.
    """
    from wukong_perception.geometry import body_to_ned, gimbal_view, RGB_GIMBAL
    px = np.asarray(pixels, float).reshape(-1, 2)
    k = RGB_GIMBAL
    scale = 2 * k.cx / PIC_W
    view, off, mount = gimbal_view(pose[:6], pose[6], pose[7])
    r = body_to_ned(0.0, 0.0, view[3])
    cam = np.array([view[0], view[1], -view[2]]) + r @ np.asarray(off)
    rays = np.column_stack([np.ones(len(px)), (px[:, 0] * scale - k.cx) / k.fx,
                            (px[:, 1] * scale - k.cy) / k.fy])
    ned = rays @ mount.T @ r.T                     # camera FRD -> level body -> NED
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (-height - cam[2]) / ned[:, 2]
    t = np.where((ned[:, 2] > 1e-6) & (t > 0), t, np.nan)
    return cam[:2] + ned[:, :2] * t[:, None]


@dataclass
class Marked:
    """One answer of the model about one photo from above, as the flight keeps it."""

    photo: str                         # the photo's path
    pose: Tuple[float, ...]            # where it was taken (a gimbal photo's pose)
    taken: float                       # wall time, s
    answer: Dict[str, Any] = field(default_factory=dict)
    why: str = ''                      # why there is no outline, if there is none
    height: float = 0.0                # the level the outline is placed at (m)
    outline: List[Tuple[float, float]] = field(default_factory=list)   # (north, east)

    @property
    def pixels(self) -> List[Tuple[float, float]]:
        """Return the outline in the picture's pixels."""
        return [(float(p['x']), float(p['y'])) for p in self.answer.get('target', [])]

    @property
    def ok(self) -> bool:
        return len(self.outline) >= 3

    def off_centre(self) -> float:
        """Return how far (m) the middle of the outline lies from below the camera."""
        if not self.ok:
            return math.inf
        p = np.array(self.outline)
        mid = (p.min(axis=0) + p.max(axis=0)) / 2
        below = to_ground([(PIC_W / 2, PIC_H / 2)], self.pose, self.height)[0]
        return float(np.linalg.norm(mid - below))

    def middle(self) -> Tuple[float, float]:
        """Return the middle of the outline's bounding box (north, east)."""
        p = np.array(self.outline)
        mid = (p.min(axis=0) + p.max(axis=0)) / 2
        return float(mid[0]), float(mid[1])

    def as_dict(self) -> Dict[str, Any]:
        return {'photo': self.photo, 'pose': [round(float(v), 4) for v in self.pose],
                'taken': round(self.taken, 2), 'picture': [PIC_W, PIC_H],
                'height': round(self.height, 2), 'why': self.why,
                'outline': [[round(n, 2), round(e, 2)] for n, e in self.outline],
                'answer': self.answer}


def place(photo: str, pose: Sequence[float], taken: float, answer: Dict[str, Any],
          height: float) -> Marked:
    """Return an answer with its outline placed on the level plane at height."""
    m = Marked(photo, tuple(float(v) for v in pose), taken, answer, height=height)
    px = m.pixels
    if len(px) < 3:
        m.why = 'the answer has fewer than three corners'
        return m
    ground = to_ground(px, pose, height)
    if not np.isfinite(ground).all():
        m.why = 'the photo does not look down at the ground'
        return m
    m.outline = [(float(n), float(e)) for n, e in ground]
    return m
