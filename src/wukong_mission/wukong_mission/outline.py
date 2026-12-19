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
the photo was taken at; measure() gives each corner the height of the roof the depth
cameras measured there, and with it its place.

The outline is a decision, not geometry: it says what belongs to the target. It never
makes space free and never narrows a margin.

sim/outline_check.py measures the same question on photos rendered from a fixed
camera, against the scenes' truth.
"""

from dataclasses import dataclass, field
import math
import time
from typing import Any, Dict, List, NamedTuple, Optional, Sequence, Tuple

import numpy as np
from pydantic import BaseModel, Field

from . import llm

PIC_W, PIC_H = 1568, 882           # the picture sent (llm.MAX_SIDE) and answered in
GRID = 100                         # px between the grid's lines

# How a side of the outline is looked up in the measured roof (measure). Every SPACING
# metres along it, from REACH inside the mark to REACH outside, the roof's edge is
# where what the camera sees falls by DROP (the marks lay within 0.5 m of the truth at
# the 95th percentile, and the pose they are placed by is up to 2.3 deg off).
SPACING = 0.4                      # m
REACH = 0.8                        # m
DROP = 1.0                         # m; as heightmap.edge_cells has it
CORNER_REACH = 2.5                 # m of a side from which its height at a corner is taken
CLOSE = 1.0                        # m; a side measured this near a corner has its level there
STEP_UP = 0.5                      # m; two sides' heights this far apart are two levels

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


def _sight(pixels: Sequence[Sequence[float]], pose: Sequence[float]
           ) -> Tuple[np.ndarray, np.ndarray]:
    """
    Return the camera (north, east, altitude) and, per pixel, its ray: (N, 2).

    A ray is how far north and east it goes for each metre down; nan where it does not
    go down. pose and pixels as to_ground has them.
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
    down = np.where(ned[:, 2] > 1e-6, ned[:, 2], np.nan)
    return np.array([cam[0], cam[1], -cam[2]]), ned[:, :2] / down[:, None]


def to_ground(pixels: Sequence[Sequence[float]], pose: Sequence[float], height: float
              ) -> np.ndarray:
    """
    Return where the picture's pixels (x, y) lie on the level plane at height: (N, 2).

    pose: a gimbal photo's, as MissionNode records it (north, east, height, heading,
    roll, pitch, the gimbal's pitch and roll). The inverse of geometry.photo_project
    for points at that height; the pixels are the picture sent's (PIC_W x PIC_H). A
    pixel whose ray does not go down to the plane comes out as nan.
    """
    cam, rays = _sight(pixels, pose)
    below = cam[2] - height
    return cam[:2] + rays * (below if below > 0 else np.nan)


@dataclass
class Corner:
    """A corner of the outline at the height of the roof there (measure)."""

    north: float
    east: float
    height: float                      # m, as a pose's: above the takeoff point
    seen: bool                         # measured there; else the nearest side's that is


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
    corners: List[Corner] = field(default_factory=list)    # with their heights (measure)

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
                'corners': [[round(c.north, 2), round(c.east, 2), round(c.height, 2), c.seen]
                            for c in self.corners],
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


def _first_below(cam: np.ndarray, rays: np.ndarray, hm: Any, roof: np.ndarray,
                 step: float = 0.05) -> Tuple[np.ndarray, np.ndarray]:
    """
    Return, per ray, the height of what it meets first in the height map, and whether a roof.

    cam and the heights are above the map's ground. nan where it meets nothing measured.
    """
    hs = np.arange(float(np.nanmax(hm.top)) + step, -0.5, -step)
    down = (cam[2] - hs)[None]
    i = np.floor((cam[0] + rays[:, :1] * down - hm.origin[0]) / hm.res)
    j = np.floor((cam[1] + rays[:, 1:] * down - hm.origin[1]) / hm.res)
    on = (i >= 0) & (j >= 0) & (i < hm.top.shape[0]) & (j < hm.top.shape[1])
    i, j = np.where(on, i, 0).astype(int), np.where(on, j, 0).astype(int)
    top = np.where(on, hm.top[i, j], np.nan)
    with np.errstate(invalid='ignore'):
        hit = top >= hs[None] - step
    r, k = np.arange(len(rays)), hit.argmax(axis=1)
    met = hit.any(axis=1)
    return np.where(met, top[r, k], np.nan), met & roof[i[r, k], j[r, k]]


def _edge_height(h: np.ndarray, roof: np.ndarray, off: np.ndarray) -> Optional[float]:
    """
    Return the roof's height at its edge, from a line of rays across the mark; None if unseen.

    h, roof: what each ray met (_first_below), from inside the mark to outside; off:
    how far inside it passes (m). The edge is the fall of DROP nearest the mark. Where
    there is none, the roof may end with nothing measured past it (the ground beside a
    wall is often out of range): then the last of the roof counts, if no further than
    half of REACH from the mark or past it.
    """
    n = 3                              # rays within which the fall must come
    best = None
    for i in range(len(off) - n):
        past = h[i + 1:i + 1 + n]
        if not roof[i] or not np.isfinite(past).any() or np.nanmin(past) > h[i] - DROP:
            continue
        if i + 1 < len(off) and roof[i + 1] and h[i + 1] > h[i] - STEP_UP:
            continue                   # the roof goes on: the fall comes later
        if best is None or abs(off[i]) < abs(off[best]):
            best = i
    if best is not None:
        return float(h[best])
    on = np.nonzero(roof)[0]
    if len(on) and off[on[-1]] <= REACH / 2 and not np.isfinite(h[on[-1] + 1:]).any():
        return float(h[on[-1]])
    return None


class _End(NamedTuple):
    """What a side of the outline says of the height at one of its ends (_at_end)."""

    height: float
    near: float                        # m from the end to the nearest measure
    count: int                         # the measures it rests on


def _at_end(along: np.ndarray, heights: np.ndarray) -> Optional[_End]:
    """
    Return a side's height at its end, along 0, from those measured along it; None if none.

    From the measures within CORNER_REACH of the end, up to the first jump to another
    level (the side of tree_corner's porch runs on under the main roof's eave), carried
    on to the end at their middle slope: an eave is level, a gable's edge is not. A
    side measured only further off gives its height if it is level.
    """
    order = np.argsort(along)
    along, heights = along[order], heights[order]
    k = int((along <= CORNER_REACH).sum())
    if not k:
        if not len(along) or float(np.ptp(heights)) > STEP_UP:
            return None
        return _End(float(np.median(heights)), float(along[0]), len(along))
    a, h = along[:k], heights[:k]
    # A roof's edge climbs no steeper than 45 degrees; more between neighbours is a jump.
    jump = np.nonzero(np.abs(np.diff(h)) > np.maximum(np.diff(a), STEP_UP))[0]
    if len(jump):
        a, h = a[:jump[0] + 1], h[:jump[0] + 1]
    slope = 0.0
    if len(a) >= 4:
        i, j = np.triu_indices(len(a), 1)
        slope = float(np.median((h[j] - h[i]) / (a[j] - a[i])))
    return _End(float(np.median(h - slope * a)), float(a[0]), len(a))


def _levels(sides: Sequence[_End]) -> List[_End]:
    """
    Return the heights at a corner from its sides', in the outline's order.

    Each with what it rests on, so that a height measured far off does not pass for
    one measured here because the other side, set aside, was.

    Two only where both sides were measured CLOSE to it, more than once, and differ by
    STEP_UP: a roof there meets a higher one. Else the side with more than one measure
    says, or the one measured nearer.
    """
    if len(sides) < 2:
        return list(sides)
    p, q = sides
    if abs(p.height - q.height) <= STEP_UP:
        return [_End((p.height + q.height) / 2, min(p.near, q.near), p.count + q.count)]
    if min(p.count, q.count) > 1 and max(p.near, q.near) <= CLOSE:
        return [p, q]
    return [min(sides, key=lambda s: (s.count < 2, s.near))]


def measure(m: Marked, hm: Any) -> List[Corner]:
    """
    Return the outline's corners at the heights of the roof as the depth cameras measured it.

    hm: the height map of the scans that measure the house (HeightMap). The mark says
    along which ray from the camera a corner lies; its height says how far down the
    ray. Along each side of the outline the height is the measured roof's at its edge
    nearest the mark (_edge_height), and at a corner that of each of the two sides
    there (_at_end, _levels): where a low roof meets a higher one, the corner is two,
    one on each level, in the outline's order. Only what the frozen rules call roof
    counts (heightmap.roof_cells), not a crown over the edge. A corner whose height was
    not measured within CORNER_REACH of it takes the one its sides have further off, or
    the nearest corner's along the outline, and is marked not seen.
    Empty if nothing was measured, or there is no outline.
    """
    from wukong_perception.heightmap import roof_cells
    if not m.ok or not np.isfinite(hm.top).any():
        return []
    px = np.array(m.pixels)
    x, y = px[:, 0], px[:, 1]
    if float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)) < 0:
        px = px[::-1]                  # so that the inside is on the same hand
    count = len(px)
    cam, rays = _sight(px, m.pose)
    cam = cam - np.array([0.0, 0.0, hm.ground_level])
    roof = roof_cells(hm)[0]
    off = np.arange(REACH, -REACH - 0.05, -0.1)
    level = m.height - hm.ground_level
    ends: Dict[Tuple[int, int], _End] = {}          # (side, which of its ends)
    for k in range(count):
        a, b = px[k], px[(k + 1) % count]
        size = float(np.linalg.norm(b - a))
        if size < 1.0:
            continue
        # Metres a pixel at the outline's level; close enough for the steps.
        mpp = float(np.linalg.norm(rays[(k + 1) % count] - rays[k])) * (cam[2] - level) / size
        length = size * mpp
        u = (b - a) / size
        inward = np.array([-u[1], u[0]])
        at = np.arange(SPACING / 2, length, SPACING) if length > SPACING else [length / 2]
        found = []
        for s in at:
            line = a + u * (s / mpp) + inward * (off / mpp)[:, None]
            h = _edge_height(*_first_below(cam, _sight(line, m.pose)[1], hm, roof), off)
            if h is not None:
                found.append((s, h))
        if not found:
            continue
        along, heights = np.array(found).T
        for end, d in ((0, along), (1, length - along)):
            side = _at_end(d, heights)
            if side is not None:
                ends[k, end] = side
    if not ends:
        return []
    # At each corner, the side that ends there and the side that starts there.
    sides = [[v for v in (ends.get(((k - 1) % count, 1)), ends.get((k, 0))) if v is not None]
             for k in range(count)]
    own = [_levels(v) for v in sides]
    out = []
    for k in range(count):
        hs = own[k]
        for d in range(1, count):
            if hs:
                break
            # The nearest corner that has one, before or after; its level next to this.
            hs = own[(k - d) % count][-1:] or own[(k + d) % count][:1]
        for v in hs:
            n, e = cam[:2] + rays[k] * (cam[2] - v.height)
            out.append(Corner(float(n), float(e), float(v.height + hm.ground_level),
                              bool(own[k]) and v.near <= CORNER_REACH))
    return out
