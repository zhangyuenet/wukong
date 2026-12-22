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
cameras measured there, and with it its place. The survey goes round the whole of it
from its first station (around), and unmeasured() says where its edge was not measured.

The outline is a decision, not geometry: it says what belongs to the target. It never
makes space free and never narrows a margin.

sim/outline_check.py measures the same question on photos rendered from a fixed
camera, against the scenes' truth.
"""

from dataclasses import dataclass, field
import math
import time
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Sequence, Tuple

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

# An outline saved on one level lies this near the roofs at most: a low roof's corners
# lay up to 1.7 m off on tree_corner, the wing's and the porch's (measure).
OFF = 1.7                          # m
MINE = 0.5                         # the share of a building's cells in an outline of it
TOLD = 0.6                         # m; a piece of edge reported this near says it (unmeasured)
PHOTO = 3.0                        # m; the longest stretch of an eave one photo claims,
#                                    inspection.InspectionConfig.segment_length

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

    @property
    def whole(self) -> bool:
        """Return whether it outlines one whole home: not a cut one, nor one of a row."""
        return (self.ok and not self.answer.get('cut_by_picture')
                and self.answer.get('kind') != 'row')

    def beside(self, what: str = 'others') -> List[np.ndarray]:
        """Return the outlines it marked besides the target's: others or trees, (N, 2) each."""
        out = []
        for shape in self.answer.get(what) or []:
            px = [(float(p['x']), float(p['y'])) for p in shape]
            if len(px) < 3:
                continue
            at = to_ground(px, self.pose, self.height)
            if np.isfinite(at).all():
                out.append(at)
        return out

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


class _Sides(NamedTuple):
    """The outline's sides looked up in the measured roof (_look_up)."""

    cam: np.ndarray                    # north, east, height above the map's ground
    px: np.ndarray                     # the corners in the picture, (N, 2)
    rays: np.ndarray                   # and their rays (_sight)
    lengths: List[float]               # m; 0 for a side too short to look at
    along: List[np.ndarray]            # m along each side where it was looked at
    heights: List[np.ndarray]          # the roof's height at its edge there; nan if unseen


def _look_up(m: Marked, hm: Any) -> Optional[_Sides]:
    """Look each side of the outline up in the height map; None if there is nothing to."""
    from wukong_perception.heightmap import roof_cells
    if not m.ok or not np.isfinite(hm.top).any():
        return None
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
    out = _Sides(cam, px, rays, [], [], [])
    for k in range(count):
        a, b = px[k], px[(k + 1) % count]
        size = float(np.linalg.norm(b - a))
        if size < 1.0:
            out.lengths.append(0.0)
            out.along.append(np.zeros(0))
            out.heights.append(np.zeros(0))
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
            found.append(math.nan if h is None else h)
        out.lengths.append(length)
        out.along.append(np.asarray(at, float))
        out.heights.append(np.array(found))
    return out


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
    looked = _look_up(m, hm)
    if looked is None:
        return []
    cam, rays, count = looked.cam, looked.rays, len(looked.px)
    ends: Dict[Tuple[int, int], _End] = {}          # (side, which of its ends)
    for k, length in enumerate(looked.lengths):
        seen = np.isfinite(looked.heights[k])
        if not seen.any():
            continue
        along, heights = looked.along[k][seen], looked.heights[k][seen]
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


def unmeasured(m: Marked, hm: Any, eaves: Sequence[Any] = (),
               told: Sequence[Sequence[float]] = (), min_length: float = 1.0
               ) -> List[Tuple[Tuple[float, float], Tuple[float, float], float]]:
    """
    Return the stretches of the outline where a gutter may hang that no eave says so of.

    eaves: those measured (geometry.Eave), carried on as far as they are photographed or
    set aside: a place along one of them is dealt with (_along). So is one where the
    roof's edge was measured climbing, a gable's, and one within TOLD of the points told
    (north, east): cells of the roof's lower edge reported already. What is left was not
    measured, or is level and was not told as an eave. hm: as measure has it.

    Each stretch as (start, end, height): (north, east) twice, in the order that has the
    house on the same hand all round (outward), and how high the edge is taken to be
    there, the pose's height of the nearest corner (measure). It ends where the edge
    measured jumps to another level. One shorter than min_length is left: a gap between
    two scans, a corner.
    """
    looked = _look_up(m, hm)
    corners = measure(m, hm)
    if looked is None or not corners:
        return []
    at = np.array([(c.north, c.east) for c in corners])
    up = np.array([c.height for c in corners]) - hm.ground_level
    out = []
    count = len(looked.px)
    for k, length in enumerate(looked.lengths):
        along = looked.along[k]
        if not len(along):
            continue
        ray0, ray1 = looked.rays[k], looked.rays[(k + 1) % count]

        def ground(s: float) -> Tuple[np.ndarray, float]:
            ray = ray0 + (ray1 - ray0) * (s / length)
            h = float(np.median(up))
            for _ in range(2):         # its place needs its height, and that the place
                p = looked.cam[:2] + ray * (looked.cam[2] - h)
                h = float(up[np.argmin(np.hypot(*(at - p).T))])
            return looked.cam[:2] + ray * (looked.cam[2] - h), h
        left = ~(_climbs(along, looked.heights[k])
                 | _by(np.array([ground(s)[0] for s in along]), told))
        rays = ray0 + (ray1 - ray0) * (along / length)[:, None]
        for e in eaves:                # each at its own height: the nearest may be another's
            left &= ~_along(looked.cam[:2] + rays * (looked.cam[2] + hm.ground_level - e.height),
                            ray1 - ray0, e)
        half = (SPACING if len(along) > 1 else length) / 2
        jumps = np.abs(np.diff(looked.heights[k])) > DROP          # not where one is unseen
        runs: List[List[int]] = []
        for i in np.nonzero(left)[0]:
            if runs and runs[-1][1] == i - 1 and not jumps[i - 1]:
                runs[-1][1] = i
            else:
                runs.append([i, i])
        for first, last in runs:
            a, b = max(0.0, along[first] - half), min(length, along[last] + half)
            if b - a < min_length - 1e-6:
                continue
            (p, h), (q, _) = ground(a), ground(b)
            out.append(((float(p[0]), float(p[1])), (float(q[0]), float(q[1])),
                        h + hm.ground_level))
    return out


def run_on(eaves: Sequence[Any], stretches: Sequence[Tuple[Sequence[float], Sequence[float],
                                                           float]],
           free: Optional[Callable[[np.ndarray], np.ndarray]] = None, off: float = 0.8,
           gap: float = 1.0, level: float = 0.6, turn_deg: float = 15.0) -> List[Any]:
    """
    Return the eaves carried on along the outline where it runs on past their ends.

    stretches: where the outline has an edge and no eave was measured (unmeasured). One
    that lies on an eave's line (within off), faces as it does, starts within gap of its
    end and is at its height (within level) is the same edge, not seen: the eave reaches
    to the stretch's far end, so that its photos are planned as the rest's, or what
    cannot be photographed is set aside as part of it. On tree_corner (20261219-212417)
    the west eave was measured from 15.7 m north, the roof's edge marked from 11.9 m, the
    rest under a spruce. free(points), (north, east, up): whether the air there was seen
    free. Where it was, on the eave's line at its height, no roof is there, whatever the
    outline says, and the eave stops.
    """
    out = []
    for e in eaves:
        if e.length < 1e-6:
            out.append(e)
            continue
        a, b = np.array(e.start[:2], float), np.array(e.end[:2], float)
        u = (b - a) / e.length
        lo, hi = 0.0, e.length
        mine = []
        for p, q, height in stretches:
            p, q = np.array(p[:2], float), np.array(q[:2], float)
            o, way = outward(p, q), (q - p) / max(float(np.linalg.norm(q - p)), 1e-9)
            if (abs(height - e.height) > level
                    or o[0] * e.outward[0] + o[1] * e.outward[1] <= 0
                    or abs(float(way @ u)) < math.cos(math.radians(turn_deg))
                    or max(abs(float((c - a) @ np.array([-u[1], u[0]]))) for c in (p, q)) > off):
                continue
            mine.append(sorted((float((p - a) @ u), float((q - a) @ u))))
        found = True
        while found:                    # one stretch may go on from another
            found = False
            for s0, s1 in mine:
                if s0 <= hi + gap and s1 > hi + 1e-6:
                    hi, found = s1, True
                if s1 >= lo - gap and s0 < lo - 1e-6:
                    lo, found = s0, True

        def reached(end: float, to: float) -> float:
            n = int(abs(to - end) / 0.25)
            if free is None or n < 1:
                return to
            s = end + np.arange(1, n + 1) * 0.25 * (1.0 if to > end else -1.0)
            xy = a + s[:, None] * u
            open_at = np.asarray(free(np.column_stack([xy, np.full(n, e.height)])), bool)
            return to if not open_at.any() else float(s[np.argmax(open_at)]
                                                      - 0.25 * np.sign(to - end))
        lo, hi = reached(0.0, lo), reached(e.length, hi)
        if lo > -1e-6 and hi < e.length + 1e-6:
            out.append(e)
            continue
        ends = [tuple(round(float(v), 3) for v in a + s * u) for s in (lo, hi)]
        out.append(type(e)(e.name, ends[0], ends[1], e.height, e.side_bearing_deg))
    return out


def _by(places: np.ndarray, points: Sequence[Sequence[float]]) -> np.ndarray:
    """Return which places (north, east) lie within TOLD of one of the points."""
    pts = np.asarray(points, float).reshape(-1, 2)
    if not len(pts):
        return np.zeros(len(places), bool)
    return np.linalg.norm(places[:, None] - pts[None], axis=2).min(axis=1) <= TOLD


def _climbs(along: np.ndarray, heights: np.ndarray, near: float = 2.0, slope: float = 0.2
            ) -> np.ndarray:
    """
    Return where a side's edge climbs or falls, as a gable's does.

    By its slope within near to either side, up to the first jump to another level: at
    the ridge the one side's takes the other's away, and where a porch's edge runs into
    the main roof's eave both are level. What lies between two such places counts too,
    measured or not, where they are no further apart than near, or where the edge rises
    to it and falls from it: a gable's top.
    """
    way = np.zeros(len(along))         # the slope in the side's order where it climbs
    seen = np.nonzero(np.isfinite(heights))[0]
    for i in seen:
        for side in (seen[seen <= i][::-1], seen[seen >= i]):
            side = side[np.abs(along[side] - along[i]) <= near]
            a, h = along[side], heights[side]
            # Steep roofs step by half a metre from one place to the next: a level apart is
            # more than that.
            jump = np.nonzero(np.abs(np.diff(h)) > np.maximum(1.5 * np.abs(np.diff(a)), DROP))[0]
            if len(jump):
                a, h = a[:jump[0] + 1], h[:jump[0] + 1]
            if len(a) < 3:
                continue
            j, k = np.triu_indices(len(a), 1)
            steep = float(np.median((h[k] - h[j]) / (a[k] - a[j])))
            if abs(steep) >= slope:
                way[i] = steep
    out = way != 0.0
    found = np.nonzero(out)[0]
    for i, j in zip(found[:-1], found[1:]):
        if along[j] - along[i] <= near + 1e-6 or way[i] > 0.0 > way[j] \
                and not np.isfinite(heights[i + 1:j]).any():
            out[i:j] = True
    return out


def _along(places: np.ndarray, way: np.ndarray, eave: Any, off: float = 1.0,
           turn_deg: float = 20.0, past: float = 0.3, photo: float = PHOTO) -> np.ndarray:
    """
    Return which places (north, east) of a side running along way an eave accounts for.

    An eave is photographed, or set aside, in stretches no longer than photo, and a
    stretch tells of the roof's edge only where it lies along it: both its ends within
    off of the side's line, and it running the side's way (sim/evaluate.py's on_line, and
    what a reader of the report takes a stretch for). So a place is accounted for where
    the eave, abreast of it and as far as photo to either side or to its ends, stays
    within off of the side's line, whichever way the stretches come to be cut. An eave
    measured askew crosses the side: a place near the crossing is within off of the
    eave's line, yet the stretch photographed there ends further off, and what counted
    as the place's was no one's (tree_corner, 20261221-040019: 2.5 m of the west gutter
    neither photographed nor reported, by an eave 12.7 deg askew). turn_deg is under
    the 26 deg that on_line allows by what the outline's own side may be off. places
    all lie on one line, way's.
    """
    a, b = np.array(eave.start[:2], float), np.array(eave.end[:2], float)
    size = float(np.linalg.norm(b - a))
    span = float(np.linalg.norm(way))
    if size < 1e-6 or span < 1e-9 or not len(places):
        return np.zeros(len(places), bool)
    u, w = (b - a) / size, way / span
    if abs(float(u @ w)) < math.cos(math.radians(turn_deg)):
        return np.zeros(len(places), bool)
    s = ((places - a) @ w) / float(u @ w)          # of the eave, abreast of each place
    across = np.array([-w[1], w[0]])
    out = (s >= -past) & (s <= size + past)
    for reach in (-photo, photo):
        end = a + np.clip(s + reach, 0.0, size)[:, None] * u
        out &= np.abs((end - places[0]) @ across) <= off
    return out


def outward(start: Sequence[float], end: Sequence[float]) -> Tuple[float, float]:
    """Return the unit vector (north, east) out of the house from a stretch of unmeasured."""
    dn, de = end[0] - start[0], end[1] - start[1]
    size = math.hypot(dn, de) or 1.0
    return (de / size, -dn / size)


def beyond(points: np.ndarray, polygon: Sequence[Sequence[float]]) -> np.ndarray:
    """Return how far (m) outside a polygon each point (north, east) lies; 0 inside it."""
    pts, poly = np.asarray(points, float).reshape(-1, 2), np.asarray(polygon, float)
    out = np.full(len(pts), np.inf)
    inside = np.zeros(len(pts), bool)
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        d = b - a
        t = np.clip((pts - a) @ d / max(float(d @ d), 1e-12), 0.0, 1.0)
        out = np.minimum(out, np.hypot(*(pts - a - t[:, None] * d).T))
        crosses = (a[1] > pts[:, 1]) != (b[1] > pts[:, 1])
        if crosses.any():
            n = a[0] + (pts[:, 1] - a[1]) / ((b[1] - a[1]) or 1.0) * (b[0] - a[0])
            inside ^= crosses & (pts[:, 0] < n)
    return np.where(inside, 0.0, out)


def around(m: Marked, cells: np.ndarray) -> Optional[Any]:
    """
    Return the rectangle (heightmap.Rectangle) round the whole target, outline and cells.

    cells: the centres (north, east) of what was measured of it so far, (N, 2). Those
    far from the outline count too (a wing the model left out), but not those nearer
    another building or a tree it marked: pieces seen from one side join the neighbour's
    roof or a crown to the house. None where the outline is not a whole home's, or not this
    one's: fewer than MINE of the cells lie in it.
    """
    from wukong_perception.geometry import _best_angle
    from wukong_perception.heightmap import Rectangle
    pts = np.asarray(cells, float).reshape(-1, 2)
    if not m.whole or not len(pts):
        return None
    if (beyond(pts, m.outline) <= OFF).mean() < MINE:
        return None
    for shape in m.beside('others') + m.beside('trees'):
        pts = pts[(beyond(pts, m.outline) <= beyond(pts, shape)) | (beyond(pts, shape) > OFF)]
    poly = np.array(m.outline)
    edge = np.concatenate([a + (b - a) * np.linspace(0.0, 1.0, 50)[:, None]
                           for a, b in zip(poly, np.roll(poly, -1, axis=0))])
    c = edge.mean(axis=0)
    turn = _best_angle(edge - c)
    both = np.vstack([edge, pts]) - c
    u = both @ np.array([math.cos(turn), math.sin(turn)])
    v = both @ np.array([-math.sin(turn), math.cos(turn)])
    cu, cv = (u.min() + u.max()) / 2, (v.min() + v.max()) / 2
    at = (float(c[0] + cu * math.cos(turn) - cv * math.sin(turn)),
          float(c[1] + cu * math.sin(turn) + cv * math.cos(turn)))
    return Rectangle(at, float(np.ptp(u)), float(np.ptp(v)), math.degrees(turn))
