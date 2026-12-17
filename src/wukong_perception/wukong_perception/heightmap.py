# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Buildings of any shape from a height map: the nearest building and all its eaves.

The merged survey points go into a 2.5D grid (highest point per cell). Raised
cells that touch form a building; the one nearest the takeoff point is the
target. An eave is where the roof ends in a drop and the roof slopes down
towards that drop; where the slope runs along the drop it is a rake (gable
edge), which has no gutter. Eaves at different heights (upper roof, garage,
porch) come out the same way, so multi-storey houses need no special case.
二维半高度图：相连的高出地面的格子组成一栋建筑，离起飞点最近的是目标。
屋面在边缘处陡降、且屋面朝这个边缘向下倾斜的地方是屋檐；坡度沿边缘方向的是山墙边。
多层屋檐用同样的方法得到。
"""

from collections import deque
from dataclasses import dataclass, field, replace
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .geometry import compass, Eave

Cell = Tuple[int, int]


def ground_height(z: np.ndarray, span: float = 1.5, bin_size: float = 0.05,
                  spike: float = 4.0, min_points: int = 300, default: float = 0.0) -> float:
    """
    Height of the ground: the peak of the height histogram near zero.

    The ground is one large flat surface, so it is by far the tallest peak;
    a median would be pulled up by the many wall points near the ground.
    A peak counts only if it is a spike, spike times the mean bin: walls
    spread their points evenly over the heights. Without one the ground is
    not in view (a level camera 6 m up sees none within its 10 m range), and
    default is returned: the ground where the drone took off, height 0.
    Nor if it has fewer than min_points (scans take every 4th pixel): with
    10 m and the ground out of view, the only points below span were the
    lowest parts of walls at the bottom of the image, more of them the
    higher up, so the window's top bin (1.45-1.5 m) was the tallest; with
    few bins filled it passed the spike test (92 points, the bar was 89),
    the low ring flew 1.5 m too high and no eave was found. Of 93 Gazebo
    runs every peak taken as the ground had 426 points or more. See the
    skill knowledge/skills/ground-height-from-histogram.
    """
    z = z[np.abs(z) < span]
    if len(z) < 20:
        return default
    hist, edges = np.histogram(z, bins=np.arange(-span, span + bin_size, bin_size))
    k = int(np.argmax(hist))
    if hist[k] < max(spike * hist[hist > 0].mean(), min_points):
        return default
    sel = z[(z >= edges[k]) & (z < edges[k + 1])]
    return float(np.median(sel))


@dataclass
class HeightMap:
    """Highest point per cell. Heights relative to the ground (ground_level removed)."""

    origin: Tuple[float, float]          # (north, east) of cell (0, 0)'s corner
    res: float
    top: np.ndarray                      # (rows=north, cols=east); nan = no points
    ground_level: float = 0.0

    @classmethod
    def from_points(cls, points: np.ndarray, res: float = 0.2,
                    ground_level: Optional[float] = None) -> 'HeightMap':
        p = np.asarray(points, dtype=np.float64)
        if ground_level is None:
            ground_level = ground_height(p[:, 2])
        h = p[:, 2] - ground_level
        n0, e0 = p[:, 0].min() - res, p[:, 1].min() - res
        i = ((p[:, 0] - n0) / res).astype(int)
        j = ((p[:, 1] - e0) / res).astype(int)
        top = np.full((i.max() + 2, j.max() + 2), -np.inf)
        np.maximum.at(top, (i, j), h)
        # Far-away roofs are sampled sparsely, so some roof cells hold only ground
        # points seen under the eaves. A grey closing (max then min over 3x3)
        # fills such one-cell holes without moving the roof's outer edge.
        # 远处屋顶的点稀疏，有的格子只有屋檐下的地面点；灰度闭运算补上这种单格空洞。
        top = _grey_erode(_grey_dilate(top))
        top[np.isneginf(top)] = np.nan
        return cls((n0, e0), res, top, ground_level)

    def cell(self, n: float, e: float) -> Cell:
        return int((n - self.origin[0]) / self.res), int((e - self.origin[1]) / self.res)

    def center(self, c: Cell) -> Tuple[float, float]:
        return (self.origin[0] + (c[0] + 0.5) * self.res, self.origin[1] + (c[1] + 0.5) * self.res)

    def raised(self, min_height: float = 1.0) -> np.ndarray:
        return np.nan_to_num(self.top, nan=-1.0) >= min_height


@dataclass
class Building:
    cells: np.ndarray                    # boolean mask over the height map
    distance: float                      # m, nearest cell to the takeoff point
    top: float                           # m above ground
    footprint_ne: List[Tuple[float, float]] = field(default_factory=list)


def buildings(hm: HeightMap, takeoff: Tuple[float, float], min_height: float = 1.5,
              min_area: float = 8.0, gap: float = 0.5, unseen_gap: float = 0.0,
              open_from: Optional[Callable[[float, float, float], float]] = None,
              drop: float = 1.0) -> List[Building]:
    """
    Find the buildings: connected roofs and what stands against them, nearest first.

    A building has a roof (roof_cells), and what is raised right beside it and
    no higher belongs to it: its edges, gutters and walls. A tree against the
    wall does not, nor does what lies beyond the tree: in a scene with a spruce
    in front of the gap between two houses, all three were taken for one
    building, 29 m by 15 m and as tall as the spruce. Left out here, a tree is
    no less an obstacle: the planner's zones come from every cell seen
    (surfaces_from_heightmap). Gaps up to `gap` m are bridged.
    一栋建筑有屋面（roof_cells），紧挨着屋面、不高出屋面的凸起部分属于它：边缘、水槽和墙。
    贴墙的树不属于它，树另一侧的东西也不属于：两栋房子之间的缝前有一棵云杉时，三者曾被当成
    一栋 29×15 米、和云杉一样高的建筑。树不算建筑，但仍是障碍：禁飞区取自看到的每个格子。

    Pieces with only unseen cells between them, up to unseen_gap m apart, are
    one building: a roof deeper than the depth camera reaches from either side
    shows as a front and a back piece, the ridge between them never in range.
    Each roof is grown half that way, only up its slope (_through_unseen).
    open_from(north, east, height), if given, says how far down from height
    (altitude frame) a column is seen free, unbroken (VoxelMap.open_down_from).
    An unseen cell seen free from the height of the roof beside it down to more
    than `drop` below that is not crossed: the roof ends before it. Rays through
    a window, under a roof never seen, do not reach up to the roof's height.
    只隔着没看到的格子、相距不超过 unseen_gap 米的几块算同一栋：进深超过深度相机从两侧
    所及的屋顶，会分成前后两块，中间的屋脊始终不在量程内。每片屋面只沿上坡方向长出一半距离。
    open_from 给出一列从某个高度往下
    连续确认为空到多低：从旁边屋面的高度往下确认为空、一直到比它低 drop 米以上的格子不能
    越过，屋面在那之前已经结束。透过窗户、在没看到的屋顶下方穿过的射线够不到屋面的高度。
    """
    raised = hm.raised(min_height)
    roof, rough, uphill = roof_cells(hm)
    roof &= raised
    # A crown is rough all over; a house's own rough cells (a step between blocks,
    # scans that do not line up) are a line a cell or two wide. The crown takes
    # its thin outskirts with it. 树冠是成片粗糙；房屋自身的粗糙格子（高低交界、扫描
    # 没对齐）只有一两格宽。树冠连同稀疏的外缘一起排除。
    rough &= raised
    crown = _dilate(_eroded(rough, 1), 1 + max(1, int(round(0.6 / hm.res))))
    # Only roofs, and what is too sparsely seen to tell, connect: a crown may
    # touch two houses at once. What stands against a roof joins it below.
    # 只有屋面（和点太少看不准的格子）才能连通，树冠可能同时碰到两栋房子；
    # 紧挨屋面的格子在下面归入。
    against = _beside(hm, roof, raised) & ~crown
    solid = (raised & ~crown & (~rough | against)) | roof
    # Close small holes (unseen cells under eaves, between scans). 补上小空洞。
    k = max(1, int(round(gap / hm.res)))
    grown = _dilate(solid, k)
    if unseen_gap > 0:
        # From roofs only: the twigs of a bare tree are no bridge. 只从屋面出发。
        # Nor a crown's flat top: offline, tree_corner's spruce, a whorl's top
        # at the house's corner, flat, grew any way across the gap hidden to
        # the neighbour, and both houses were inspected as one.
        grown |= _through_unseen(hm, roof & ~crown, uphill, unseen_gap / 2, open_from, drop)
    labels, n = _label(grown)
    out = []
    for lab in range(1, n + 1):
        mask = (labels == lab) & solid
        if not (mask & roof).any():
            continue
        mask |= _beside(hm, mask & roof, raised) & ~crown
        if mask.sum() * hm.res ** 2 < min_area:
            continue
        idx = np.argwhere(mask)
        centers = np.column_stack([hm.origin[0] + (idx[:, 0] + 0.5) * hm.res,
                                   hm.origin[1] + (idx[:, 1] + 0.5) * hm.res])
        dist = float(np.min(np.hypot(centers[:, 0] - takeoff[0], centers[:, 1] - takeoff[1])))
        out.append(Building(mask, dist, float(np.nanmax(hm.top[mask]))))
    out.sort(key=lambda b: b.distance)
    return out


def crowns(hm: HeightMap, mask: np.ndarray, min_top: float = 2.5,
           join: float = 1.0) -> np.ndarray:
    """
    Return the heights of mask's cells with every crown filled in; nan elsewhere.

    A crown is a group of mask's cells (pieces up to twice `join` m apart)
    reaching min_top or higher, something one could fly under. It is filled out
    to its convex outline, up to its top, as an upright cylinder would be: under
    a crown is crown (docs/OBSTACLE_AVOIDANCE.md, L1). A bare crown is seen as a
    few branches with gaps, and a side of it may go unseen: in Gazebo, one 60
    degree side of tree_front's deciduous crown, 5 m round, was seen only near
    the trunk. Lower groups, a fence or a bush, are kept as seen: a fence round
    a garden would fill the garden.
    """
    top = np.where(mask, hm.top, np.nan)
    for _, inside, t in _crown_outlines(hm, mask, min_top, join):
        # Never lower: another group's taller cells may lie in this outline.
        top[inside] = np.fmax(top[inside], t)
    return top


def bare_crowns(hm: HeightMap, mask: np.ndarray, min_top: float = 2.5, join: float = 1.0,
                max_seen: float = 0.4) -> np.ndarray:
    """
    Return the outlines of the bare crowns among mask's (as crowns fills them).

    A crown is bare when under max_seen of its outline's cells hold a point:
    branches with gaps, seen from above as lines across the outline. In
    Gazebo, tree_front's deciduous crown held points in 22 to 27% of its
    outline's cells, all through the flight; tree_corner's spruce in 87 to
    94%, the conifer against its wall 78 to 100%. A bare crown's twigs, 2 or
    3 cm thick, are too thin for the depth camera: more of it may stand past
    what was seen.
    """
    out = np.zeros(mask.shape, dtype=bool)
    for cells, inside, _ in _crown_outlines(hm, mask, min_top, join):
        if cells.sum() < max_seen * inside.sum():
            out |= inside
    return out


def _crown_outlines(hm: HeightMap, mask: np.ndarray, min_top: float, join: float):
    """Yield each crown among mask's cells (crowns): its cells, its convex outline, its top."""
    labels, n = _label(_dilate(mask, max(1, int(round(join / hm.res)))))
    for lab in range(1, n + 1):
        cells = (labels == lab) & mask
        if not cells.any():
            continue
        t = float(np.nanmax(hm.top[cells]))
        if t < min_top:
            continue
        yield cells, _inside_hull(np.argwhere(cells), mask.shape), t


def _inside_hull(points: np.ndarray, shape: Tuple[int, int]) -> np.ndarray:
    """Return the cells whose index lies in the convex hull of points (cell indices)."""
    pts = sorted(set(map(tuple, points.tolist())))
    out = np.zeros(shape, dtype=bool)
    if len(pts) < 3:
        out[tuple(np.array(pts).T)] = True
        return out

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:                        # Andrew's monotone chain
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = lower[:-1] + upper[:-1]       # counter-clockwise
    (i0, j0), (i1, j1) = points.min(axis=0), points.max(axis=0)
    ii, jj = np.mgrid[i0:i1 + 1, j0:j1 + 1]
    inside = np.ones(ii.shape, dtype=bool)
    for a, b in zip(hull, hull[1:] + hull[:1]):
        inside &= (b[0] - a[0]) * (jj - a[1]) - (b[1] - a[1]) * (ii - a[0]) >= -1e-9
    out[i0:i1 + 1, j0:j1 + 1] = inside
    return out


def roof_cells(hm: HeightMap, window: float = 1.0, share: float = 0.5, max_slope: float = 1.5,
               max_rms: float = 0.2, tol: float = 0.3, inset: float = 0.4,
               min_inset_area: float = 0.4, low: float = 1.5
               ) -> Tuple[np.ndarray, np.ndarray, Tuple[np.ndarray, np.ndarray]]:
    """
    Return (roof, rough, uphill): roof cells, cells well seen but on no flat surface, slopes.

    uphill: each roof cell's slope (m per m along the rows and the columns), nan
    where no roof's core is near enough to tell.

    A roof is a flat enough surface about a metre across or more.

    A cell is on a surface if it lies within tol of the plane fitted to some
    window that holds it, at least share of it seen, sloping at most max_slope
    (m per m) with the cells within max_rms of the plane. At a roof's edge, or
    where a low roof meets a higher wall, some window further in fits. A
    surface is a roof if min_inset_area of it is left inset m in from its
    edge, its core. Outside the core a cell is roof only within tol of the
    core's plane carried out to it, and takes the core's slope. Measured in
    Gazebo (10 m range, 1 m windows): roofs slope 0.2..0.65 and are within 0.1
    of the plane, 99% of their cells found; conifers slope 2 to 7, 0.4..1.3
    off, 4% found, and what a bare tree's branches make is in patches of 3 m^2
    at most, under 0.1 m^2 inset, the smallest roof 1.4 m^2. Cells lower than
    low are not looked at (the ground beside a wall).
    返回屋面上的格子：足够平整、至少约一米见方的面。格子落在某个包含它的窗口拟合出的平面
    附近（tol 以内），该窗口至少 share 有数据，坡度不超过 max_slope，残差不超过 max_rms。
    屋面边缘、低屋面与高墙交界处，总有更靠里的窗口拟合得好。从边缘向里缩 inset 米后还剩
    min_inset_area 的面（核心）才是屋面。核心以外的格子要落在核心平面的延长面上（tol 以内）
    才算屋面，坡度取核心的。Gazebo 实测：屋面坡度 0.2–0.65、残差 0.1 以内；针叶树冠坡度
    2–7、残差 0.4–1.3；落叶树枝条凑出的片最大 3 平方米，内缩后不到 0.1，最小的屋面 1.4。
    """
    r = max(1, int(round(window / hm.res)) // 2)
    top = np.nan_to_num(hm.top, nan=-np.inf)
    ok = top >= low
    z = np.where(ok, top, 0.0)
    a, b, c, rms, n = _plane_fits(z, ok, r, hm.res)
    flat = (n >= share * (2 * r + 1) ** 2) & (rms <= max_rms) & (np.hypot(a, b) <= max_slope)
    on = np.zeros(top.shape, bool)
    best = np.full(top.shape, -np.inf)
    # The slope at a cell is that of the window holding it with the most cells
    # seen, the flattest of those: a window mostly off the roof fits its few
    # cells closely whatever the slope, and at an eave the gutter and the last
    # of the roof looked level. 格子的坡度取包含它、看到格子最多的窗口（其中最平的）：
    # 大半在屋面外的窗口，不论坡度都能把它那几个格子拟合得很好，屋檐处的檐槽和屋面
    # 最后一排看起来是平的。
    score = n - rms / max(max_rms, 1e-9) / 2
    fit = [np.zeros(top.shape), np.zeros(top.shape), np.zeros(top.shape)]  # a, b, height
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            # The window centred (di, dj) from the cell, and its plane at the cell.
            # 以偏移 (di, dj) 为中心的窗口，以及它的平面在该格的高度。
            ai, bi = _moved(a, di, dj), _moved(b, di, dj)
            plane = _moved(c, di, dj) - di * hm.res * ai - dj * hm.res * bi
            here = _moved(flat, di, dj) & ok & (np.abs(z - plane) <= tol)
            on |= here
            better = here & (_moved(score, di, dj) > best)
            best = np.where(better, _moved(score, di, dj), best)
            fit = [np.where(better, v, u) for u, v in zip(fit, (ai, bi, plane))]
    rough = ok & ~on & (n >= share * (2 * r + 1) ** 2)
    core = _eroded(on, max(1, int(round(inset / hm.res))))
    labels, _ = _label(on)
    area = np.bincount(labels[core], minlength=labels.max() + 1) * hm.res ** 2
    keep = area >= min_inset_area
    keep[0] = False
    roof = keep[labels]
    # A roof's edge, outside its core, is what lies on the core's plane carried
    # out to it; its slope, and the way up from it, are the core's. Branches by
    # an eave fit a plane with the gutter as well as any roof does, at the
    # roof's height but not on its slope. 核心以外的屋面边缘，是落在核心平面延长面上
    # 的格子；它的坡度和上坡方向取核心的。屋檐旁的树枝和檐槽也能拟合出很好的平面，高度
    # 与屋面相当，但坡度不是屋面的。
    rows, cols = np.indices(top.shape).astype(float)
    a, b, h, i0, j0 = _spread([*fit, rows, cols], core & roof,
                              max(1, int(round(inset / hm.res))) + 1)
    carried = h + (rows - i0) * hm.res * a + (cols - j0) * hm.res * b
    roof &= core | (np.abs(z - carried) <= tol)
    return roof, rough, (a, b)


def _spread(values: Sequence[np.ndarray], known: np.ndarray, steps: int) -> List[np.ndarray]:
    """Return values with each cell within steps of a known one given the nearest's; else nan."""
    out = [np.where(known, v, np.nan) for v in values]
    have = known.copy()
    for _ in range(steps):
        nxt, new = [o.copy() for o in out], have.copy()
        for di, dj in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
            src = _moved(have, di, dj) & ~new
            for o, v in zip(nxt, out):
                o[src] = _moved(np.nan_to_num(v), di, dj)[src]
            new |= src
        out, have = nxt, new
    return out


def _plane_fits(z: np.ndarray, ok: np.ndarray, r: int, res: float):
    """
    Fit a plane to the ok cells of every (2r+1)^2 window.

    Returns (a, b, c, rms, n) per cell: height c at the centre, a and b per
    metre along the rows and columns, the fit's rms (inf if undetermined) and
    the cells used. 对每个窗口拟合平面。
    """
    w = ok.astype(float)
    n, sx, sy, sxx, sxy, syy, sz, sxz, syz, szz = np.zeros((10, *z.shape))
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            x, y = di * res, dj * res
            wk, zk = _moved(w, di, dj), _moved(z, di, dj)
            n += wk
            sx += wk * x
            sy += wk * y
            sxx += wk * x * x
            sxy += wk * x * y
            syy += wk * y * y
            sz += zk
            sxz += zk * x
            syz += zk * y
            szz += zk * zk
    m = np.maximum(n, 1.0)
    cxx, cxy, cyy = sxx - sx * sx / m, sxy - sx * sy / m, syy - sy * sy / m
    cxz, cyz, czz = sxz - sx * sz / m, syz - sy * sz / m, szz - sz * sz / m
    det = cxx * cyy - cxy * cxy
    good = det > 1e-3 * (m * res * res) ** 2        # not all in one line
    d = np.where(good, det, 1.0)
    a, b = (cxz * cyy - cyz * cxy) / d, (cyz * cxx - cxz * cxy) / d
    rms = np.sqrt(np.maximum(czz - a * cxz - b * cyz, 0.0) / m)
    return a, b, (sz - a * sx - b * sy) / m, np.where(good, rms, np.inf), n


def _moved(a: np.ndarray, di: int, dj: int) -> np.ndarray:
    """Return a with the value from (i + di, j + dj) at (i, j); zero beyond the edge."""
    out = np.zeros_like(a)
    rows, cols = a.shape
    i0, i1, j0, j1 = max(0, -di), min(rows, rows - di), max(0, -dj), min(cols, cols - dj)
    if i0 < i1 and j0 < j1:
        out[i0:i1, j0:j1] = a[i0 + di:i1 + di, j0 + dj:j1 + dj]
    return out


def _eroded(mask: np.ndarray, k: int) -> np.ndarray:
    """Return the cells of mask whose whole (2k+1)^2 window is in it."""
    out = mask.copy()
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            out &= _moved(mask, di, dj)
    return out


def _beside(hm: HeightMap, roof: np.ndarray, raised: np.ndarray, reach: float = 0.6,
            above: float = 0.5) -> np.ndarray:
    """
    Return roof and the raised cells within reach of it, no more than above over it.

    The roof's edges, its gutters (and what lies in them), the wall under it.
    屋面边缘、水槽（及其中的杂物）、屋面下的墙。
    """
    height = np.where(roof, np.nan_to_num(hm.top), -np.inf)
    near = height
    for _ in range(max(1, int(round(reach / hm.res)))):
        near = _grey_dilate(near)
    return raised & (np.nan_to_num(hm.top) <= near + above)


def _through_unseen(hm: HeightMap, roof: np.ndarray, uphill: Tuple[np.ndarray, np.ndarray],
                    reach: float,
                    open_from: Optional[Callable[[float, float, float], float]],
                    drop: float, cos_up: float = 0.87, flat: float = 0.1) -> np.ndarray:
    """
    Return the roof cells grown by up to reach m, up the roof's slope, through unseen cells.

    What is out of view on a deep roof is its ridge, up from what was seen of
    either side. Down from it is the eave, and across the gap beyond it a
    neighbour's: two houses 3.5 m apart, the gap between them hidden by a tree,
    were one building. So a cell is entered only within 30 deg (cos_up) of
    uphill from the roof cell it was reached from (uphill: the slopes, m per m
    along rows and columns), any way from a roof flatter than flat. Each unseen
    cell takes the height of the highest roof next to it, and is not entered if
    open_from shows it seen free from that height down to more than drop below
    it. 只沿屋面的上坡方向穿过没看到的格子，最多长 reach 米：深屋顶没看到的是屋脊，在看到
    部分的上坡方向；下坡方向是屋檐，再过去是邻居家（相隔 3.5 米、缝被树挡住的两栋房子曾被
    连成一栋）。每个格子取旁边最高的屋面高度；从那个高度往下确认为空、一直到比它低 drop 米
    以上的就不进入。
    """
    unseen = ~np.isfinite(hm.top)
    height = np.where(roof, hm.top, -np.inf)
    out = roof.copy()
    blocked = np.zeros_like(roof)
    rows, cols = roof.shape
    source = np.full((rows, cols, 2), -1)            # the roof cell each was reached from
    source[roof] = np.argwhere(roof)
    edge = [tuple(c) for c in np.argwhere(roof & _dilate(unseen, 1))]
    for _ in range(int(round(reach / hm.res))):
        tops = _grey_dilate(height)
        nxt = []
        for i, j in edge:
            si, sj = source[i, j]
            gi, gj = uphill[0][si, sj], uphill[1][si, sj]
            slope = math.hypot(gi, gj)
            if not math.isfinite(slope):
                continue                                # no core of a roof near: no way up
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    a, b = i + di, j + dj
                    if not (0 <= a < rows and 0 <= b < cols) or not unseen[a, b] \
                            or out[a, b] or blocked[a, b]:
                        continue
                    run = math.hypot(a - si, b - sj)
                    if slope > flat and gi * (a - si) + gj * (b - sj) < cos_up * slope * run:
                        continue                       # not up the roof from there
                    if open_from is not None:
                        n, e = hm.center((a, b))
                        h = float(tops[a, b])
                        if open_from(n, e, h + hm.ground_level) - hm.ground_level < h - drop:
                            # The roof next to it only gets higher: it stays blocked.
                            # 旁边的屋面只会变高，这个格子一直不能进入。
                            blocked[a, b] = True
                            continue
                    out[a, b] = True
                    source[a, b] = si, sj
                    nxt.append((a, b))
        if not nxt:
            break
        for a, b in nxt:
            height[a, b] = tops[a, b]
        edge = nxt
    return out


def _shifts(a: np.ndarray, fill: float):
    p = np.pad(a, 1, constant_values=fill)
    r, c = a.shape
    return [p[1 + di:1 + di + r, 1 + dj:1 + dj + c] for di in (-1, 0, 1) for dj in (-1, 0, 1)]


def _grey_dilate(a: np.ndarray) -> np.ndarray:
    return np.max(_shifts(a, -np.inf), axis=0)


def _grey_erode(a: np.ndarray) -> np.ndarray:
    return np.min(_shifts(a, -np.inf), axis=0)


def _dilate(mask: np.ndarray, k: int) -> np.ndarray:
    out = mask.copy()
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if di * di + dj * dj <= k * k:
                out |= np.roll(np.roll(mask, di, 0), dj, 1)
    return out


def _label(mask: np.ndarray) -> Tuple[np.ndarray, int]:
    """Label 8-connected components (BFS; the maps here are a few hundred cells a side)."""
    labels = np.zeros(mask.shape, int)
    n = 0
    rows, cols = mask.shape
    for start in map(tuple, np.argwhere(mask)):
        if labels[start]:
            continue
        n += 1
        labels[start] = n
        q = deque([start])
        while q:
            i, j = q.popleft()
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    a, b = i + di, j + dj
                    if 0 <= a < rows and 0 <= b < cols and mask[a, b] and not labels[a, b]:
                        labels[a, b] = n
                        q.append((a, b))
    return labels, n


# -- eaves --------------------------------------------------------------------------------

@dataclass
class EdgeCell:
    cell: Cell
    height: float
    out_dir: Tuple[float, float]         # unit (dn, de) towards the drop (coarse: 8 directions)
    kind: str                            # 'eave', 'rake' or 'other'
    # Outward direction for grouping: the roof's downhill direction at eaves
    # (continuous, works for any heading), else out_dir.
    # 分组用的朝外方向：屋檐处用屋面下坡方向（连续值，任意朝向都准确）。
    direction: Tuple[float, float] = (0.0, 0.0)


def _gradient(top: np.ndarray, i: int, j: int, r: int) -> Optional[Tuple[float, float]]:
    """Downhill direction of the roof around (i, j): plane fit over a (2r+1)^2 window."""
    sub = top[max(0, i - r):i + r + 1, max(0, j - r):j + r + 1]
    ii, jj = np.mgrid[max(0, i - r):i + r + 1, max(0, j - r):j + r + 1]
    ii, jj = ii[:sub.shape[0], :sub.shape[1]], jj[:sub.shape[0], :sub.shape[1]]
    hz = top[i, j]
    # Stay on this roof: not the wall below, not a taller part of the building next to it.
    ok = np.isfinite(sub) & (np.abs(sub - hz) < 0.8)
    if ok.sum() < 6:
        return None
    a = np.column_stack([ii[ok] - i, jj[ok] - j, np.ones(ok.sum())])
    coef, *_ = np.linalg.lstsq(a, sub[ok], rcond=None)
    gi, gj = coef[0], coef[1]                    # uphill per cell
    m = math.hypot(gi, gj)
    if m < 0.03:                                 # flat (< ~8 deg at 0.2 m cells)
        return None
    return -gi / m, -gj / m


def _beyond(hm: HeightMap, i: int, j: int, di: float, dj: float,
            clear_below: Optional[Callable[[float, float, float], float]], drop: float,
            reach: float = 1.2) -> Optional[str]:
    """
    Return what lies outwards of the roof cell (i, j) along (di, dj), within `reach`.

    (di, dj) is a step in cells: to a neighbour, or a unit direction (north, east)
    taken a cell's width at a time. 'lower': a drop of more than `drop`, seen or
    seen free from the roof's height down (clear_below, as edge_cells says); 'out':
    past the height map; 'on': the roof goes on, or only something less than `drop`
    lower is seen; None: nothing there seen at all. 屋面格子 (i, j) 沿 (di, dj) 往外 reach 以内是什么：'lower'
    下降超过 drop（看到的，或从屋面高度往下确认为空）；'out' 出了高度图；'on' 屋面继续，
    或只看到低不到 drop 的东西；None 什么都没看到。
    """
    top = hm.top
    rows, cols = top.shape
    h = top[i, j]
    ground = hm.ground_level
    seen = False
    for s in range(1, max(3, int(round(reach / hm.res))) + 1):
        a, b = int(math.floor(i + 0.5 + di * s)), int(math.floor(j + 0.5 + dj * s))
        if not (0 <= a < rows and 0 <= b < cols):
            return 'out'
        t = top[a, b]
        if not np.isfinite(t):
            if clear_below is not None:
                n = hm.origin[0] + (a + 0.5) * hm.res
                e = hm.origin[1] + (b + 0.5) * hm.res
                if clear_below(n, e, h + ground) - ground < h - drop:
                    return 'lower'                 # seen free from the roof down
            continue                               # no data here: look further out
        seen = True
        if t >= h - 0.3:
            return 'on'                            # roof continues
        if t < h - drop:
            return 'lower'
    return 'on' if seen else None


def unseen_edges(hm: HeightMap, mask: np.ndarray, drop: float = 1.0, min_height: float = 1.8,
                 clear_below: Optional[Callable[[float, float, float], float]] = None,
                 closed: Optional[Callable[[float, float, float], bool]] = None,
                 reach: float = 1.2) -> List[Tuple[Cell, Tuple[float, float]]]:
    """
    Return the roof cells on a building's outline past which nothing at all was seen.

    Each with its outward direction (dn, de). The outline is the edge of `mask`
    with its holes filled; outwards of such a cell, within 1.2 m, edge_cells
    found no drop, no roof going on, nothing lower: no point and no ray. Where a
    roof was seen but never what is past its edge, whether it ends there, and
    where its gutter runs, is not known. On driveway in Gazebo (2026-12-09) the
    porch's east half was never seen, nor anything past the half that was, and its
    gutter was missed.

    closed(north, east, altitude of the roof's cell): whether what was not seen
    at that point may stand higher than the roof there (the caller's no-fly zone
    of cells not seen). Such a point outwards of a cell, within `reach`, makes it
    one of these too, whatever else was seen there: a point or a ray past an
    edge tells where the roof ends, not that the air beside it is free for a
    photo from above. On tree_corner in Gazebo (2026-12-17) points were seen all
    along the west eave, facing a neighbour 3.5 m off; over the gap some columns
    were never crossed by a ray, no station stood over that edge, and 4.3 m of
    the gutter had no viewpoint.
    返回建筑轮廓上外侧什么都没看到的屋面格子，及其朝外方向。轮廓
    是 mask 填满孔洞后的边缘；这些格子外侧 1.2 米内，edge_cells 既没找到下降、也没看到
    屋面继续或更低的东西：没有点，也没有射线经过。只看到屋面、没看到边缘外侧时，屋面是否
    在那里结束、水槽在哪里，都不知道。
    """
    rows, cols = mask.shape
    outside = np.zeros_like(mask, dtype=bool)        # reached from the map's border
    todo = deque((i, j) for i in range(rows) for j in (0, cols - 1) if not mask[i, j])
    todo.extend((i, j) for j in range(cols) for i in (0, rows - 1) if not mask[i, j])
    for c in todo:
        outside[c] = True
    while todo:
        i, j = todo.popleft()
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < rows and 0 <= b < cols and not mask[a, b] and not outside[a, b]:
                outside[a, b] = True
                todo.append((a, b))
    out = []
    for i, j in np.argwhere(mask):
        h = hm.top[i, j]
        if not np.isfinite(h) or h < min_height:
            continue
        dn = de = 0
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if not (0 <= a < rows and 0 <= b < cols) or outside[a, b]:
                if (_beyond(hm, i, j, di, dj, clear_below, drop) in (None, 'out')
                        or (closed is not None and any(
                            closed(hm.origin[0] + (i + 0.5 + di * k) * hm.res,
                                   hm.origin[1] + (j + 0.5 + dj * k) * hm.res,
                                   float(h) + hm.ground_level)
                            for k in range(1, max(3, int(round(reach / hm.res))) + 1)))):
                    dn += di
                    de += dj
        if dn or de:
            m = math.hypot(dn, de)
            out.append(((int(i), int(j)), (dn / m, de / m)))
    return out


def unseen_stretches(hm: HeightMap, cells: List[Tuple[Cell, Tuple[float, float]]],
                     min_length: float = 1.0, spacing: float = 6.0, near: float = 1.0
                     ) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """
    Return the stretches of unseen_edges to look at: (middle (north, east), outward unit).

    Cells touching (corners too) and facing the same way make one stretch: each
    cell's outward direction is first averaged over the cells it touches within
    `near` (a diagonal edge is a staircase of cells facing two ways), and a
    stretch grows from the cell whose neighbourhood faces most one way, over the
    cells facing within 45 deg of it. Round a corner the sides are apart: a
    roof with nothing seen past any side is a stretch per side, not one whose
    opposite sides cancel. One shorter than `min_length` along its length is left
    (a corner, a gap between two scans), one longer than `spacing` is cut into
    equal pieces no longer. 相邻（含对角）且朝向相同的格子连成一段：每个格子的朝外
    方向先在它 near 以内相连的格子上取平均（斜边是朝两个方向的格子组成的台阶），再从
    周围朝向最一致的格子开始，把朝向与它相差 45 度以内的格子连进来。转角两边分开：四周
    都没看到的屋面每边一段，而不是对边相互抵消的一整段。沿长度方向短于 min_length 的
    不看（转角、两次扫描之间的缝），长于 spacing 的等分成不超过 spacing 的几段。
    """
    out_of = dict(cells)
    left = set(out_of)
    found = []
    while left:
        group, todo = [], [left.pop()]
        while todo:
            i, j = todo.pop()
            group.append((i, j))
            for a in (i - 1, i, i + 1):
                for b in (j - 1, j, j + 1):
                    if (a, b) in left:
                        left.remove((a, b))
                        todo.append((a, b))
        pts = np.array([(hm.origin[0] + (i + 0.5) * hm.res, hm.origin[1] + (j + 0.5) * hm.res)
                        for i, j in group])
        outs = np.array([out_of[c] for c in group], float)
        close = np.hypot(*(pts[:, None, :] - pts[None, :, :]).transpose(2, 0, 1)) <= near + 1e-6
        smooth = close.astype(float) @ outs
        strength = np.hypot(smooth[:, 0], smooth[:, 1])
        smooth /= np.maximum(strength, 1e-9)[:, None]
        strength /= close.sum(axis=1)
        index = {c: k for k, c in enumerate(group)}
        taken = np.zeros(len(group), bool)
        within = math.sqrt(0.5) + 1e-6                     # cos 45 deg
        for seed in np.argsort(-strength, kind='stable'):
            if taken[seed]:
                continue
            ref, part, todo = smooth[seed], [seed], [seed]
            taken[seed] = True
            while todo:
                i, j = group[todo.pop()]
                for a in (i - 1, i, i + 1):
                    for b in (j - 1, j, j + 1):
                        k = index.get((a, b))
                        if k is not None and not taken[k] and smooth[k] @ ref > within:
                            taken[k] = True
                            part.append(k)
                            todo.append(k)
            found += _pieces(pts[part], outs[part], hm.res, min_length, spacing)
    return sorted(found)


def _pieces(pts: np.ndarray, outs: np.ndarray, res: float, min_length: float, spacing: float
            ) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Cut one stretch facing one way into pieces no longer than spacing: (middle, outward)."""
    mid = pts.mean(axis=0)
    axis = np.linalg.svd(pts - mid)[2][0] if len(pts) > 1 else np.array([1.0, 0.0])
    along = (pts - mid) @ axis
    length = float(along.max() - along.min()) + res
    if length < min_length:
        return []
    k = int(math.ceil(length / spacing - 1e-9))
    edges = np.linspace(along.min(), along.max() + 1e-6, k + 1)
    out = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        part = (along >= lo) & (along < hi)
        o = outs[part].sum(axis=0)
        m = float(np.hypot(*o))
        if not part.any() or m < 1e-6:
            continue
        c = pts[part].mean(axis=0)
        out.append(((round(float(c[0]), 2), round(float(c[1]), 2)),
                    (float(o[0] / m), float(o[1] / m))))
    return out


def edge_cells(hm: HeightMap, mask: np.ndarray, drop: float = 1.0, min_height: float = 1.8,
               clear_below: Optional[Callable[[float, float, float], float]] = None
               ) -> List[EdgeCell]:
    """
    Find cells of the building where the roof ends in a drop of more than `drop` m.

    The drop shows as lower cells just outside. clear_below(north, east,
    height), if given, says how far down from height (altitude frame) the
    column there is seen free, unbroken (VoxelMap.open_down_from): a cell
    with no points counts as lower when it is seen free from the roof's
    height down to more than `drop` below it. With a 10 m depth range the
    ground next to the walls is seldom in view, but the rays that hit the
    walls pass there. From the roof's height: rays through a window cross the
    rooms under a roof never seen, low down, and the roof goes on above them.
    This only finds where the roof ends; it never clears a route
    (docs/OBSTACLE_AVOIDANCE.md, L2). 屋面在外侧下降超过 drop 米处即为边缘。
    clear_below 给出一列从某个高度往下连续确认为空到多低：没有点的格子，若从屋面的高度
    往下确认为空、一直到比屋面低 drop 米以上，也算作“更低”。10 米量程下墙根附近的地面
    很少能看到，但打到墙上的射线会从那里穿过。从屋面的高度算起：透过窗户的射线在没看到的
    屋顶下方低处穿过房间，屋面在它们上方继续。这只用来判断屋面在哪里结束，不能用来放行航线。
    """
    top = hm.top
    out = []
    for i, j in np.argwhere(mask):
        h = top[i, j]
        if not np.isfinite(h) or h < min_height:
            continue
        dn = de = 0.0
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            if _beyond(hm, i, j, di, dj, clear_below, drop) in ('lower', 'out'):
                dn += di
                de += dj
        if dn == 0 and de == 0:
            continue
        m = math.hypot(dn, de)
        out_dir = (dn / m, de / m)
        g = _gradient(top, i, j, 3)
        if g is None:
            # Flat at the edge: kept as an eave candidate (a low-pitched porch can
            # read as flat); eave_lines drops apexes by checking the roof rises.
            # 边缘处看起来平：仍作为屋檐候选（坡度小的门廊可能显得平），
            # 山墙顶尖由 eave_lines 检查屋面是否上升来排除。
            kind, d = 'eave', out_dir
        else:
            cos = g[0] * out_dir[0] + g[1] * out_dir[1]
            kind = 'eave' if cos > 0.7 else ('rake' if abs(cos) < 0.5 else 'other')
            d = g if kind == 'eave' else out_dir
        out.append(EdgeCell((int(i), int(j)), float(h), out_dir, kind, d))
    return out


def eave_lines(hm: HeightMap, cells: List[EdgeCell], min_length: float = 2.0,
               height_tol: float = 0.35, angle_tol_deg: float = 20.0,
               building: Optional[np.ndarray] = None, rise_below: float = 3.0) -> List[Eave]:
    """
    Group eave cells into straight eaves: same outward direction, height, and adjacency.

    building, the mask the cells were found in: given, an eave that stops where
    something else stands in front of it runs on to its corner (_snap_corners).
    A line shorter than `rise_below` is kept only where the roof rises behind it
    (_roof_rises).
    """
    eaves = [c for c in cells if c.kind == 'eave']
    used = [False] * len(eaves)
    index: Dict[Cell, int] = {c.cell: k for k, c in enumerate(eaves)}
    cos_tol = math.cos(math.radians(angle_tol_deg))
    reach = max(2, int(round(0.5 / hm.res)))
    groups = []
    for k0 in range(len(eaves)):
        if used[k0]:
            continue
        used[k0] = True
        group = [k0]
        # Compare with the group's mean direction, not the neighbour's: at a hip
        # corner the direction turns gradually and a neighbour chain would walk
        # round the corner, merging two eaves. 与组的平均方向比较，避免在四坡顶的
        # 转角处一格一格地拐过去，把两条屋檐连成一条。
        mean = np.array(eaves[k0].direction, dtype=float)
        q = deque([k0])
        while q:
            c = eaves[q.popleft()]
            i, j = c.cell
            for di in range(-reach, reach + 1):
                for dj in range(-reach, reach + 1):
                    k = index.get((i + di, j + dj))
                    if k is None or used[k]:
                        continue
                    o = eaves[k]
                    m = mean / (np.linalg.norm(mean) or 1.0)
                    if (abs(o.height - c.height) <= height_tol
                            and o.direction[0] * m[0] + o.direction[1] * m[1] >= cos_tol):
                        used[k] = True
                        group.append(k)
                        mean += o.direction
                        q.append(k)
        groups.append(group)

    lines = []
    for g in groups:
        pts = np.array([hm.center(eaves[k].cell) for k in g])
        hs = np.array([eaves[k].height for k in g])
        if len(g) < 3:
            continue
        # Line direction from the cells themselves (PCA); outward = the side the
        # roof slopes down to. 直线方向用主成分分析，朝外方向取屋面下坡的一侧。
        centred = pts - pts.mean(0)
        mean_dir = np.mean([eaves[k].direction for k in g], axis=0)
        mean_dir /= np.linalg.norm(mean_dir) or 1.0
        _, _, vt = np.linalg.svd(centred, full_matrices=False)
        along = vt[0]
        if np.ptp(centred @ along) < 1.0:
            # Too few cells for a reliable direction: across the roof's slope.
            # 格子太少时方向不可靠：取与屋面坡向垂直的方向。
            along = np.array([-mean_dir[1], mean_dir[0]])
        od = np.array([-along[1], along[0]])
        if od @ mean_dir < 0:
            od = -od
        s = centred @ along
        # Short pieces are kept: a sparsely seen eave (a low porch far away)
        # comes in pieces that only reach min_length once merged below.
        # 短的片段保留：点稀疏的屋檐（远处低矮的门廊）分成几段，合并后才够长。
        if s.max() - s.min() < 0.4:
            continue
        # Gutters hang on level eaves. A line whose height climbs along it is a
        # rake or a hip seen through misaligned scans, not an eave.
        # 水槽只装在水平的屋檐上；沿线高度在变化的是山墙斜边或斜脊，不是屋檐。
        if not _level(s, hs):
            continue
        # The eave line: the median across the edge cells. Scans that do not
        # line up exactly (position-estimate drift) widen the edge outwards, so
        # an outer percentile would follow the worst scan. 屋檐线取边缘格子的中位数：
        # 扫描没对齐时边缘会向外变宽，取外侧百分位会跟着最差的那次扫描走。
        off = (pts - pts.mean(0)) @ od
        base = pts.mean(0) + od * np.percentile(off, 50)
        start = base + along * s.min()
        end = base + along * s.max()
        bearing = math.degrees(math.atan2(od[1], od[0])) % 360
        lines.append(Eave(compass(bearing) + ' gutter',
                          (round(float(start[0]), 3), round(float(start[1]), 3)),
                          (round(float(end[0]), 3), round(float(end[1]), 3)),
                          round(float(np.median(hs)) + hm.ground_level, 3), round(bearing, 1)))
    lines = _square_up(lines)
    lines = _merge_collinear(lines)
    lines = [_extend(hm, e) for e in lines]
    lines = _merge_collinear(lines)       # extended pieces may now overlap
    lines = _join_hidden(hm, lines)
    lines = _snap_corners(lines, hm=hm, building=building)
    # The rise test is only reliable enough for short lines, which is where the
    # false ones are (a gable apex is about 2 m); long eaves are kept as they are.
    # 屋面上升的检查只用于短线（假屋檐都短，山墙顶尖约 2 米），长屋檐不检查。
    lines = [e for e in lines if e.length >= min_length
             and (e.length >= rise_below or _roof_rises(hm, e, min_rise=0.08))]
    if cells:
        lines = _back_to_back(lines, np.mean([hm.center(c.cell) for c in cells], axis=0))
    lines.sort(key=lambda e: (-e.height, e.side_bearing_deg))
    _name_levels(lines, hm.ground_level)
    return lines


def _square_up(lines: List[Eave], long: float = 5.0, turn_deg: float = 25.0) -> List[Eave]:
    """
    Turn a piece shorter than `long` square to the house, about its middle.

    The house's square comes from its eaves at least `long`, if they are square to
    each other (within a few degrees); a shorter piece within `turn_deg` of it is
    turned to it. A short piece's direction rests on a few cells, and where the
    roof by the eave is not seen, the cells step inwards along it. In Gazebo
    (driveway, 2026-12-09) 0.8 m of the main block's east eave by its corner,
    the roof beside it seen through scans 5 deg apart in heading, ran 18 deg off;
    extended along that and joined to the eave's other piece, it turned the whole
    10 m eave 7 deg, 0.6 m off at its ends. With the rays of the photo flight
    added, 4.4 m of it, the garage's roof seen under its overhang, ran 15 deg off
    and stayed apart, an eave inside the eave. 短于 long 的一段，绕中点转到与房屋
    方正。房屋的方正由至少 long 长、彼此成直角（差几度以内）的屋檐给出；与之相差
    turn_deg 以内就转过去。短段的方向只靠几个格子；屋檐旁的屋面没看到时，格子还会沿着
    屋檐一步步向内错。Gazebo 中主屋东檐靠墙角的 0.8 米偏了 18 度，沿它延长、再与另一段
    合并后，整条 10 米的屋檐转了 7 度，两端偏 0.6 米；加上拍照时的射线后，其中 4.4 米
    （屋檐外伸部分下方看到的是车库屋面）偏了 15 度，没有合并，成了屋檐里面的又一条屋檐。
    """
    square = _square(lines, long)
    if square is None:
        return lines
    out = []
    for e in lines:
        turn = (square - e.side_bearing_deg + 45) % 90 - 45
        if e.length >= long or abs(turn) > turn_deg or abs(turn) < 1e-6:
            out.append(e)
            continue
        bearing = (e.side_bearing_deg + turn) % 360
        rad = math.radians(bearing)
        along = np.array([-math.sin(rad), math.cos(rad)])
        if along @ (np.array(e.end) - np.array(e.start)) < 0:
            along = -along
        mid = (np.array(e.start) + np.array(e.end)) / 2
        start, end = mid - along * e.length / 2, mid + along * e.length / 2
        out.append(Eave(e.name, (round(float(start[0]), 3), round(float(start[1]), 3)),
                        (round(float(end[0]), 3), round(float(end[1]), 3)), e.height,
                        round(bearing, 1)))
    return out


def _square(lines: Sequence[Eave], long: float = 5.0) -> Optional[float]:
    """
    Return the house's square as its eaves at least `long` give it, a bearing in degrees.

    None if there are none, or they are not square to each other within a few degrees.
    """
    longs = [e for e in lines if e.length >= long]
    total = sum(e.length for e in longs)
    z = sum(e.length * np.exp(4j * math.radians(e.side_bearing_deg)) for e in longs)
    if not longs or abs(z) < total * math.cos(math.radians(4 * 3.0)):
        return None
    return math.degrees(np.angle(z)) / 4


def _roof_rises(hm: HeightMap, e: Eave, inward: float = 1.0, min_rise: float = 0.15) -> bool:
    """
    Whether the roof rises going inwards from the eave, as it does above every eave.

    A gable's apex or a ridge end also ends in a drop and can look level, but
    inwards from it the roof stays level or falls. 每条屋檐往屋内方向屋面都会上升；
    山墙顶尖或屋脊端往里是平的或下降的。
    """
    o = np.array(e.outward)
    rows, cols = hm.top.shape
    rises = []
    for t in np.linspace(0.15, 0.85, 7):
        p = np.array(e.point(t)) - o * inward
        i, j = hm.cell(p[0], p[1])
        if 0 <= i < rows and 0 <= j < cols and np.isfinite(hm.top[i, j]):
            rises.append(hm.top[i, j] + hm.ground_level - e.height)
    if len(rises) < 3:
        return True                 # not enough seen to judge: keep it
    return float(np.median(rises)) >= min_rise


def _back_to_back(lines: List[Eave], centre: Sequence[float], gap: float = 1.0,
                  height_tol: float = 0.5, angle_deg: float = 20.0) -> List[Eave]:
    """
    Drop an eave that lies back to back with another and faces into the building.

    A roof is deeper than a metre. Two eaves at one height, parallel, facing
    apart and less than `gap` apart are the two sides of one eave seen with
    nothing behind it: with a 10 m depth range, the roof above a two-storey
    house's eave was out of view from both rings, and only the eave and the
    wall under it were seen. The real eave faces away from the building;
    centre is a point inside it (the mean of its edge cells). When both or
    neither face away, both are kept.
    """
    cos_tol = math.cos(math.radians(angle_deg))
    drop = set()
    for a in range(len(lines)):
        for b in range(a + 1, len(lines)):
            e, f = lines[a], lines[b]
            oe, of = np.array(e.outward), np.array(f.outward)
            if oe @ of > -cos_tol or abs(e.height - f.height) > height_tol:
                continue
            p0 = np.array(e.start)
            if abs((np.array(f.point(0.5)) - p0) @ oe) > gap:
                continue
            along = np.array([-oe[1], oe[0]])
            se = sorted(((np.array(e.start) - p0) @ along, (np.array(e.end) - p0) @ along))
            sf = sorted(((np.array(f.start) - p0) @ along, (np.array(f.end) - p0) @ along))
            if min(se[1], sf[1]) - max(se[0], sf[0]) < 0.5 * min(e.length, f.length):
                continue
            inward = [o @ (np.asarray(centre) - np.array(x.point(0.5))) > 0
                      for x, o in ((e, oe), (f, of))]
            if inward[0] != inward[1]:
                drop.add(a if inward[0] else b)
    return [e for k, e in enumerate(lines) if k not in drop]


@dataclass
class EdgePiece:
    """A stretch of a roof's lower edge that no eave covers: a gutter may hang there."""

    points: List[Tuple[float, float]]    # (north, east) of its cells' centres
    height: float                        # m, altitude, as Eave.height
    start: Tuple[float, float]           # its ends along the way it runs most
    end: Tuple[float, float]

    @property
    def length(self) -> float:
        return math.dist(self.start, self.end)


def eave_pieces(hm: HeightMap, cells: List[EdgeCell], eaves: Sequence[Eave],
                building: np.ndarray, near: float = 0.6, min_length: float = 0.5,
                height_tol: float = 0.35, behind: float = 1.0, fall: float = 0.25,
                max_fall: float = 1.0,
                clear_below: Optional[Callable[[float, float, float], float]] = None,
                over: float = 2.0, open_to: float = 0.6) -> List[EdgePiece]:
    """
    Return the stretches of the roof's lower edge that none of `eaves` covers.

    eave_lines keeps straight eaves 2 m long or more (3 m where the roof is not
    seen to rise behind them). What it leaves are not eaves to plan a photo of,
    but a gutter may hang there: in the corner where two wings meet, 1.8 m wide;
    on a small roof sloping too gently to tell its eaves from its gable ends. On
    the owner's scene in Gazebo (2026-12-11), past the three eaves measured, 6 of
    the 7 such stretches at least 0.5 m long lay along gutters, which the report
    left out; the 7th was a cross gable's apex standing over a lower roof.

    The cells are edge_cells' eaves, more than `near` from every eave in plan (or
    more than 0.6 m off its height), touching within 0.5 m at heights within
    `height_tol`, and not by the way they face: the three sides of a corner are
    one piece. A piece is kept if at least `min_length` long along the way it runs
    most, and at the roof's lower edge, as a gutter is: water runs down to it. At
    a top (a gable's apex, a ridge's end) the roof falls away behind the edge
    within `behind` m, lower by `fall` to `max_fall` m (a roof's slope, not a drop
    to another part of the house); kept where less than half its cells have that.
    This tells where the roof's edge is low, not what the thing is (the rules for
    that are frozen: docs/PLAN.md M4, 2026-12-04).

    A roof's edge has open air over it. clear_below(north, east, height), if
    given, says how far down from height the column is seen free
    (VoxelMap.open_down_from); a piece is kept where at least half its cells
    are seen free from `over` m above their top down to within `open_to` m of
    it. Under an overhang they are not: in another flight of the owner's scene
    the down camera at a roof ring station saw under the eave between the wings
    to the wall below, 4.3 m up, while the roof over it, 6.3 m up, was never
    seen; that wall's top made 1.3 m of edge where no gutter hangs, and the roof
    over it was 2 m up. On both flights every other piece's cells were open.
    """
    g = hm.ground_level
    near_eave = []
    for e in eaves:
        a, b = np.array(e.start, float), np.array(e.end, float)
        near_eave.append((a, b, e.height - g))
    left = []
    for c in cells:
        if c.kind != 'eave':
            continue
        p = np.array(hm.center(c.cell))
        if any(abs(h - c.height) < 0.6 and _from_segment(p, a, b) < near
               for a, b, h in near_eave):
            continue
        left.append(c)
    index = {c.cell: k for k, c in enumerate(left)}
    reach = max(2, int(round(0.5 / hm.res)))
    used = [False] * len(left)
    out = []
    for k0 in range(len(left)):
        if used[k0]:
            continue
        used[k0] = True
        group, todo = [k0], deque([k0])
        while todo:
            c = left[todo.popleft()]
            i, j = c.cell
            for di in range(-reach, reach + 1):
                for dj in range(-reach, reach + 1):
                    k = index.get((i + di, j + dj))
                    if k is not None and not used[k] and \
                            abs(left[k].height - c.height) <= height_tol:
                        used[k] = True
                        group.append(k)
                        todo.append(k)
        pts = np.array([hm.center(left[k].cell) for k in group])
        if len(group) < 2:
            continue
        mid = pts.mean(0)
        _, _, vt = np.linalg.svd(pts - mid, full_matrices=False)
        s = (pts - mid) @ vt[0]
        if s.max() - s.min() < min_length:
            continue
        tops = sum(_falls_behind(hm, building, left[k], behind, fall, max_fall) for k in group)
        if tops >= 0.5 * len(group):
            continue
        if clear_below is not None and sum(
                _open_above(hm, left[k], clear_below, over, open_to) for k in group
        ) < 0.5 * len(group):
            continue
        out.append(EdgePiece([(round(float(n), 3), round(float(e), 3)) for n, e in pts],
                             round(float(np.median([left[k].height for k in group])) + g, 3),
                             tuple(round(float(v), 3) for v in mid + vt[0] * s.min()),
                             tuple(round(float(v), 3) for v in mid + vt[0] * s.max())))
    return out


def short_eaves(hm: HeightMap, cells: List[EdgeCell], pieces: Sequence[EdgePiece],
                eaves: Sequence[Eave], building: np.ndarray, min_length: float = 0.5,
                clear_below: Optional[Callable[[float, float, float], float]] = None,
                drop: float = 1.0, turn_deg: float = 25.0) -> List[Eave]:
    """
    Return the straight eaves in `pieces` of the roof's lower edge, named apart from `eaves`.

    eave_lines on the pieces' own cells, kept from `min_length` and without its
    test that the roof rises behind (a piece is at the roof's low edge already:
    eave_pieces), then turned square to the house as `eaves` give it (_square_up).
    In the owner's scene in Gazebo (2026-12-11) the pieces held six, 1.1 to 2.8 m,
    each along a gutter: the two sides of the corner between the wings at both of
    its ends, and the pavilion's two eaves (its roof too gentle for the rise test).
    The three sides of a corner come out as lines where their cells face one way;
    what is left of a piece stays a piece. Each is named "short <name>", with a
    number where that is taken.

    A cell faces the one side of the house's square its roof drops on (_drop_side,
    clear_below and drop as edge_cells takes them), where there is one: the way
    its roof slopes, which edge_cells gives it, is fitted over 1.4 m, and in a
    corner 2 m wide that takes in the roofs on either side. In three Gazebo flights
    of the owner's scene (2026-12-12) the cross gable's eave between the wings, 2 m
    long and 0.2 m below theirs, came apart so: its cells within 0.6 m of either
    wing faced the wing's way and went to its eave, and the 0.7 m to 0.8 m left
    between, turning through 100 degrees, made no line; it was reported not
    inspected, and the leaves in its gutter missed, each time. Faced by their drop,
    they made an eave 1.9 m to 2.0 m long in each flight, within 0.07 m of its
    gutter's line and 0.06 m to 0.13 m above it. Which cells are eaves is
    edge_cells' (frozen: docs/PLAN.md M4, 2026-12-04); this only sorts them.

    A line still more than `turn_deg` off the house's square once squared up does
    not run across the way its cells face, and is left a piece. In a fourth flight
    the roof by the corner of the gap was not seen from above, and rays under its
    overhang had the air there seen free: the roof's edge stepped back from the eave
    along the grid's cells, 45 degrees to the house, each step facing the gap. With
    the eave's own cells, faced the same way, they made a line 41 degrees off,
    photographed where no gutter hangs (`log/eval_m2/20261212-155229`).
    """
    own = {p for piece in pieces for p in piece.points}
    mine = [c for c in cells if c.kind == 'eave'
            and tuple(round(float(v), 3) for v in hm.center(c.cell)) in own]
    if not mine:
        return []
    square = _square(eaves)
    if square is not None:
        mine = [_drop_side(hm, c, square, clear_below, drop) for c in mine]
    lines = eave_lines(hm, mine, min_length=min_length, building=building, rise_below=0.0)
    lines = _square_up(list(eaves) + lines, turn_deg=turn_deg)[len(eaves):]
    if square is not None:
        lines = [e for e in lines
                 if abs((square - e.side_bearing_deg + 45) % 90 - 45) <= turn_deg]
    taken = {e.name for e in eaves}
    out = []
    for e in lines:
        name = f'short {e.name}'
        k = 2
        while name in taken:
            name, k = f'short {e.name} {k}', k + 1
        taken.add(name)
        out.append(Eave(name, e.start, e.end, e.height, e.side_bearing_deg))
    return out


def _drop_side(hm: HeightMap, c: EdgeCell, square: float,
               clear_below: Optional[Callable[[float, float, float], float]],
               drop: float, behind: Sequence[float] = (0.6, 0.8, 1.0),
               min_rise: float = 0.15) -> EdgeCell:
    """
    Return c facing the side of the house's square its roof drops on; else c as it is.

    square is a bearing in degrees (_square); the four sides are it and its turns by
    90 degrees, and on each the roof drops as _beyond says. Only where it drops on
    one side and rises behind, `behind` metres the other way, by `min_rise` or more
    (the median of those seen, two at least), as a roof does above its eave: water
    runs to that side. At the end of a porch's roof, level along it, the cells drop
    on one side too; faced that way, four of them made a gutter 0.7 m long across
    the end of the owner's porch canopy, where none hangs (offline, 2026-12-12).
    """
    sides = []
    for k in range(4):
        b = math.radians(square + 90.0 * k)
        d = (math.cos(b), math.sin(b))
        if _beyond(hm, c.cell[0], c.cell[1], d[0], d[1], clear_below, drop) in ('lower', 'out'):
            sides.append(d)
    if len(sides) != 1:
        return c
    d = np.array(sides[0])
    p = np.array(hm.center(c.cell))
    rows, cols = hm.top.shape
    tops = []
    for t in behind:
        i, j = hm.cell(*(p - d * t))
        if 0 <= i < rows and 0 <= j < cols and np.isfinite(hm.top[i, j]):
            tops.append(float(hm.top[i, j]))
    if len(tops) < 2 or float(np.median(tops)) - c.height < min_rise:
        return c
    return replace(c, direction=(round(float(d[0]), 6), round(float(d[1]), 6)))


def _from_segment(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    """Distance from p to the segment a -> b."""
    d = b - a
    dd = float(d @ d)
    t = 0.0 if dd < 1e-12 else min(1.0, max(0.0, float((p - a) @ d) / dd))
    return float(np.linalg.norm(p - (a + t * d)))


def _falls_behind(hm: HeightMap, building: np.ndarray, c: EdgeCell, behind: float,
                  fall: float, max_fall: float) -> bool:
    """Whether the building's roof is fall..max_fall lower than c within `behind` m inside it."""
    i, j = c.cell
    r = int(round(behind / hm.res))
    rows, cols = hm.top.shape
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            out = (di * c.out_dir[0] + dj * c.out_dir[1]) * hm.res     # < 0: behind the edge
            if di * di + dj * dj > r * r or out > -0.15:
                continue
            a, b = i + di, j + dj
            if 0 <= a < rows and 0 <= b < cols and building[a, b]:
                v = hm.top[a, b]
                if np.isfinite(v) and c.height - max_fall < v < c.height - fall:
                    return True
    return False


def _open_above(hm: HeightMap, c: EdgeCell, clear_below: Callable[[float, float, float], float],
                over: float, open_to: float) -> bool:
    """Whether the column over c is seen free from `over` m above its top to within `open_to`."""
    n, e = hm.center(c.cell)
    g = hm.ground_level
    return clear_below(n, e, c.height + g + over) - g <= c.height + open_to


def _level(s: np.ndarray, h: np.ndarray, max_slope: float = 0.2, max_rise: float = 0.9) -> bool:
    """
    Whether heights h along positions s stay level (as along an eave).

    Loose enough for a gutter full of debris (a pile up to ~0.4 m high is just
    what must not be missed); rakes and hips climb at 0.4 to 0.6 m per metre.
    阈值要容得下堆满杂物的水槽（杂物堆约 0.4 米高，正是不能漏的）；
    山墙斜边和斜脊每米升高 0.4 到 0.6 米。
    """
    if len(s) < 3 or np.ptp(s) < 1e-6:
        return True
    slope = np.polyfit(s, h, 1)[0]
    rise = np.percentile(h, 90) - np.percentile(h, 10)
    return abs(slope) <= max_slope and rise <= max_rise


def _merge_collinear(lines: List[Eave], angle_deg: float = 10.0, offset: float = 0.7,
                     gap: float = 3.0, height_tol: float = 0.35) -> List[Eave]:
    """Join pieces of one eave split by gaps in the data (合并被数据空隙断开的同一条屋檐)."""
    lines = list(lines)
    merged = True
    while merged:
        merged = False
        for a in range(len(lines)):
            for b in range(a + 1, len(lines)):
                e, f = lines[a], lines[b]
                d = abs((e.side_bearing_deg - f.side_bearing_deg + 180) % 360 - 180)
                # A short piece's direction is uncertain: allow more angle.
                # 短片段的方向不准，允许更大的角度差。
                tol = angle_deg if min(e.length, f.length) >= 3.0 else 25.0
                if d > tol or abs(e.height - f.height) > height_tol:
                    continue
                # The shorter piece measured from the longer one's line: offline,
                # tree_front's east eave and a 2 m piece of it at the corner, turned 12
                # degrees, lay 0.2 m apart measured along the eave, 1.0 m along the
                # piece. 从较长一段的直线量较短一段的偏移。
                if f.length > e.length:
                    e, f = f, e
                o = np.array(e.outward)
                if abs((np.array(f.point(0.5)) - np.array(e.start)) @ o) > offset:
                    continue
                # Joined: a line through both, its direction weighted by length
                # squared (a piece's direction is the better known the longer it is),
                # its place by length. It faces the way it runs: a bearing mixed by
                # length with the line along one piece skewed the next join by up to
                # 4 degrees (two_storey in Gazebo). 合并：方向按长度平方加权（越长的段方向
                # 越准），位置按长度加权；朝向与直线一致。
                le, lf = e.length, f.length
                w, wd = le / (le + lf), le * le / (le * le + lf * lf)
                bearing = (e.side_bearing_deg + ((f.side_bearing_deg - e.side_bearing_deg + 180)
                                                 % 360 - 180) * (1 - wd)) % 360
                rad = math.radians(bearing)
                o = np.array([math.cos(rad), math.sin(rad)])
                along = np.array([-o[1], o[0]])
                p0 = (w * np.array(e.point(0.5)) + (1 - w) * np.array(f.point(0.5)))
                se = sorted(((np.array(e.start) - p0) @ along, (np.array(e.end) - p0) @ along))
                sf = sorted(((np.array(f.start) - p0) @ along, (np.array(f.end) - p0) @ along))
                if max(se[0], sf[0]) - min(se[1], sf[1]) > gap:
                    continue
                lo, hi = min(se[0], sf[0]), max(se[1], sf[1])
                start, end = p0 + along * lo, p0 + along * hi
                lines[a] = Eave(e.name, (round(float(start[0]), 3), round(float(start[1]), 3)),
                                (round(float(end[0]), 3), round(float(end[1]), 3)),
                                round(w * e.height + (1 - w) * f.height, 3), round(bearing, 1))
                del lines[b]
                merged = True
                break
            if merged:
                break
    return lines


def _snap_corners(lines: List[Eave], reach: float = 1.5, height_tol: float = 0.4,
                  hm: Optional[HeightMap] = None, building: Optional[np.ndarray] = None,
                  hidden_reach: float = 4.0) -> List[Eave]:
    """
    Where two eaves at the same height meet at a corner, end both exactly there.

    At hip corners the last metre is often unseen (grazing view), so eaves stop
    short; the true corner is where their lines intersect.
    四坡顶转角处最后一米常常看不清；两条屋檐直线的交点就是真正的转角。

    An end further from the corner, up to hidden_reach, is carried there too
    when something not of the building stands in front of the eave all the way
    and the roof goes on behind it at the eave's height (_hidden). A crown
    against the wall hides the roof's edge: on tree_corner the south eave
    stopped at a narrow conifer, 1.8 to 3.8 m short of its corner.
    """
    def reaches(e: Eave, end: np.ndarray, x: np.ndarray) -> bool:
        d = float(np.linalg.norm(end - x))
        return d <= reach or (d <= hidden_reach and hm is not None and building is not None
                              and _hidden(hm, building, e, end, x))

    ends = [[np.array(e.start, float), np.array(e.end, float)] for e in lines]
    for a in range(len(lines)):
        for b in range(a + 1, len(lines)):
            e, f = lines[a], lines[b]
            if abs(e.height - f.height) > height_tol:
                continue
            d = abs((e.side_bearing_deg - f.side_bearing_deg + 180) % 360 - 180)
            if not 60 <= d <= 120:
                continue
            p, r = ends[a][0], ends[a][1] - ends[a][0]
            q, s = ends[b][0], ends[b][1] - ends[b][0]
            den = r[0] * s[1] - r[1] * s[0]
            if abs(den) < 1e-9:
                continue
            t = ((q[0] - p[0]) * s[1] - (q[1] - p[1]) * s[0]) / den
            x = p + t * r
            ka = min((0, 1), key=lambda k: np.linalg.norm(ends[a][k] - x))
            kb = min((0, 1), key=lambda k: np.linalg.norm(ends[b][k] - x))
            if reaches(e, ends[a][ka], x) and reaches(f, ends[b][kb], x):
                ends[a][ka] = x.copy()
                ends[b][kb] = x.copy()
    return [Eave(e.name, (round(float(s0[0]), 3), round(float(s0[1]), 3)),
                 (round(float(s1[0]), 3), round(float(s1[1]), 3)), e.height, e.side_bearing_deg)
            for e, (s0, s1) in zip(lines, ends)]


def _join_hidden(hm: HeightMap, lines: List[Eave], reach: float = 10.0, apart: float = 3.0
                 ) -> List[Eave]:
    """
    Join two pieces of one eave further apart than _merge_collinear joins, seen at both ends.

    Two pieces on one line at one height (as _merge_collinear tells), more than
    `apart` and at most `reach` metres apart, are one eave where nothing seen
    between them says otherwise: walked from one towards the other as runs_on
    walks past an eave's end, the roof at the eave's height, nothing seen, or for
    a short way what is under the overhang, and nothing as high a metre out,
    however long the stretch not seen. Offline, on the driveway scene
    (2026-12-09), the main block's east eave over the garage was 13 m from the
    high ring, out of the depth camera's range, and no roof station stood over
    it: 4.6 m of the roof by it was never seen, and the eave came out as two
    pieces, 3.6 m and 2.0 m, the gutter between them missed.
    两段在同一直线、同一高度上的屋檐，相距超过 apart、不超过 reach 米，中间看到的东西没有
    与之矛盾（像 runs_on 越过屋檐端点那样走过去：屋面在屋檐高度，或者完全没看到，或者
    短短一段是屋檐下面的东西；外侧 1 米没有一样高的东西），不论没看到的一段多长，就是
    同一条屋檐。
    """
    lines = list(lines)
    joined = True
    while joined:
        joined = False
        for a in range(len(lines)):
            for b in range(len(lines)):
                if a == b:
                    continue
                e, f = lines[a], lines[b]
                d = np.array(e.end) - np.array(e.start)
                d /= np.linalg.norm(d) or 1.0
                for at_end, ref, way in ((True, e.end, d), (False, e.start, -d)):
                    # f past this end of e, measured along e. f 在 e 这一端之外（沿 e 量）。
                    gap = min((np.array(p) - np.array(ref)) @ way for p in (f.start, f.end))
                    if not apart < gap <= reach:
                        continue
                    one = _merge_collinear([e, f], gap=gap + 0.5)
                    if len(one) == 1 and runs_on(hm, e, at_end, gap=reach,
                                                 reach=gap + 0.5) >= gap - hm.res:
                        joined = True
                        break
                if joined:
                    lines[a] = one[0]
                    del lines[b]
                    break
            if joined:
                break
    return lines


def _hidden(hm: HeightMap, building: np.ndarray, e: Eave, a: np.ndarray, b: np.ndarray,
            gap: float = 1.0) -> bool:
    """
    Whether the eave e runs on from a to b hidden: roof at its height inside, not the building out.

    Looked at every cell's length along the line: just inside (one of two cells
    in, as _extend), the roof within 0.5 m of the eave's height, but for gaps
    in the data up to `gap` long; 0.6 m out, a cell that is not of the
    building, or not seen. Where the roof ends, or a wing of the house goes on
    in front, it is not hidden. (In Gazebo, 0.6 m of the roof beside the
    conifer held only ground points, from scans not quite lined up.)
    """
    o = np.array(e.outward)
    h = e.height - hm.ground_level
    rows, cols = hm.top.shape
    n = max(1, int(math.ceil(float(np.linalg.norm(b - a)) / hm.res)))
    step = float(np.linalg.norm(b - a)) / n
    missing = 0.0
    for k in range(n + 1):
        p = a + (b - a) * k / n
        inside = []
        for q in (p - o * 0.15, p - o * (0.15 + hm.res)):
            i, j = hm.cell(*q)
            if 0 <= i < rows and 0 <= j < cols and np.isfinite(hm.top[i, j]):
                inside.append(hm.top[i, j])
        missing = 0.0 if any(abs(t - h) < 0.5 for t in inside) else missing + step
        if missing > gap:
            return False
        i, j = hm.cell(*(p + o * 0.6))
        if 0 <= i < rows and 0 <= j < cols and building[i, j]:
            return False
    return True


def _extend(hm: HeightMap, e: Eave, max_extend: float = 3.0) -> Eave:
    """
    Grow an eave along its line while the roof edge continues at its height.

    Cells right at a hip corner slope diagonally and are not classified as
    eave, so lines stop short of the corners; this walks them out to the end
    of the roof edge. 四坡顶转角处的格子坡向是斜的，屋檐线会在转角前停下；这里沿线延伸到屋面边缘的尽头。

    The edge may step in by a cell where two scans do not line up: in Gazebo
    a gable end's last 0.9 m was 0.2 m further in, and an eave stopped 1 m
    short of its corner. So the roof is also looked for a cell further in.
    两次扫描没对齐时，边缘可能向里错一格：Gazebo 中一个山墙端最后 0.9 米向里错了
    0.2 米，屋檐在离转角 1 米处就停了。所以再往里一格也找屋面。
    """
    o = np.array(e.outward)
    h = e.height - hm.ground_level
    rows, cols = hm.top.shape

    def top_at(p):
        i, j = hm.cell(*p)
        if 0 <= i < rows and 0 <= j < cols and np.isfinite(hm.top[i, j]):
            return hm.top[i, j]
        return -np.inf

    def roof_edge_at(p):
        inside = (top_at(p - o * 0.15), top_at(p - o * (0.15 + hm.res)))
        outside = top_at(p + o * 0.6)
        return any(abs(t - h) < 0.5 for t in inside) and outside < h - 1.0

    ends = [np.array(e.start, float), np.array(e.end, float)]
    d = ends[1] - ends[0]
    d /= np.linalg.norm(d) or 1.0
    for k, sign in ((0, -1.0), (1, 1.0)):
        p = ends[k]
        moved = 0.0
        misses = 0
        while moved < max_extend:
            q = p + sign * d * hm.res
            if roof_edge_at(q):
                p, misses = q, 0
            else:
                misses += 1
                if misses > 2:      # allow one or two missing cells
                    break
                p = q
            moved += hm.res
        ends[k] = p - sign * d * hm.res * misses
    return Eave(e.name, (round(float(ends[0][0]), 3), round(float(ends[0][1]), 3)),
                (round(float(ends[1][0]), 3), round(float(ends[1][1]), 3)),
                e.height, e.side_bearing_deg)


def runs_on(hm: HeightMap, e: Eave, at_end: bool, gap: float = 2.0, reach: float = 10.0,
            apart: Optional[np.ndarray] = None, under: float = 0.6,
            over: Optional[np.ndarray] = None,
            within: Optional[Callable[[np.ndarray], bool]] = None,
            house: Optional[np.ndarray] = None, house_in: float = 0.0,
            house_tol: float = 0.75,
            free: Optional[Callable[[np.ndarray], np.ndarray]] = None) -> float:
    """
    How far past one end the roof runs on at the eave's height, where its edge was not measured.

    An eave is measured where its edge is seen; its ends where the roof stops,
    turns or meets a taller part. Past an end found otherwise, where the data
    just stops, the gutter may go on. Walked along the line, cell by cell: on
    the line or just inside it (as _extend looks), the roof at the eave's height
    (within 0.5 m) goes on; not seen at all, for up to `gap`, it may. It stops
    where what is seen there is not that roof (the ground past a corner or a
    gable, a taller part). Something lower for at most `under`, with the roof
    seen again past it, is what is under the overhang, the eave above it not
    seen there: it walks on. It stops too where the roof goes on outwards, 1 m
    out, the line seen there or not (a wing in front: scans not quite lined up
    spread a roof's edge half a metre out, as on tree_front's garage), or on a
    cell of `apart` (another building). Returns the distance to the last cell of
    that roof, 0 if none.

    In Gazebo (2026-12-08) the garage's south gutter behind tree_front's tree
    was measured 2.6 m long, its west 1.4 m not seen; past that the garage roof
    went on at its height for 0.8 m to the house's taller wall: 2.4 m, of which
    the report said nothing. And the house's south eave was measured 2.8 m short
    of its corner, where just inside its edge only the ground under the
    overhang was seen, the roof above it not: the edge itself was, on the line.

    In Gazebo (2026-12-09) on driveway, the house's east eave over the garage
    came out in two pieces 4.6 m apart. From the north one the roof ran on for
    3.4 m, then on one 0.2 m row only the garage's ridge was seen on the line,
    under the overhang; the eave's height was seen again just past it.

    over, on hm's grid: the heights of what is not of the building (a crown,
    filled to its outline; nan elsewhere). Where it stands higher than the eave
    over the line (on it or just inside, where the roof is looked for), what is
    under it cannot be seen, from above or from anywhere a drone may be: the
    gutter may run on under it, and the run reaches as far as it stands there,
    while `within` holds half a metre in from the line (inside the house's
    outline as measured: a crown past the house's end does not lengthen it).
    Nor is it a wing in front, 1 m out. On
    the owner's scene in Gazebo (2026-12-10) a spruce stands at the front corner
    of a wing, 0.9 m off its side: the side's eave was measured to 3.5 m short of
    the corner, 1.8 m not seen past it, then the crown over the line to past the
    corner, and the report said nothing of the rest of that gutter.

    house, on hm's grid: how high the site prior, as it lies, has the house (nan
    where it has none). Where nothing is seen on the line or just inside it, and the
    prior's edge there, the first of its house's cells inward within house_in (its
    error: wherever it really lies, its edge is that near the line), stands at the
    eave's height (within house_tol: the prior's edge is the gutter's, not the ridge's
    or a lower roof's), the roof goes on as the prior has it: the walk goes on, however
    far, and the run reaches as far as that. There, too, what is seen higher than the
    eave is the roof rising inward of a line measured a little askew, not a higher
    roof ahead. On the owner's scene in Gazebo (2026-12-13) the north-west wing's long
    side, between a neighbour 2.3 m off and a spruce at its front corner, was seen
    from above in some flights only: its eave was measured 5 m to 14 m long, and
    where the roof past it was not seen for more than `gap`, the rest of the gutter
    was in no report. Carried on so (2026-12-14), an eave measured to 5.6 m and
    1.3 deg askew met the roof seen 7.6 m on, its line 0.24 m inside the edge there,
    0.6 to 0.7 m above the eave on the steep roof, and had stopped.

    free: for points (N, 3: north, east, height as the eave's), whether the air at
    each was seen free, a ray having passed through it (voxels.VoxelMap.states).
    The height map keeps the highest point of each cell only: a cell with none
    was not seen, or was seen through, and it cannot tell which. Where no roof
    is seen at the eave's height, and the air on the line and just inside it is
    seen free there, at the eave's height and 0.2 m above and below, no roof is
    there, under a crown or where the prior has the house: the walk stops. In
    Gazebo (2026-12-16) on tree_corner, four flights of four, the porch's south
    eave, 3.6 to 4.0 m long, was carried on 4.6 to 5.2 m west along the house's
    front under the outline of the spruce at the corner, filled out to 0.7 m
    from the porch (crowns): its last 2 m were where the camera had looked
    through under the crown's edge to the wall, and each flight reported two
    segments of a gutter that is not there.
    """
    o = np.array(e.outward)
    h = e.height - hm.ground_level
    rows, cols = hm.top.shape
    a, b = np.array(e.start, float), np.array(e.end, float)
    d = (b - a) / (np.linalg.norm(b - a) or 1.0)
    p0, d = (b, d) if at_end else (a, -d)

    def top(q) -> Tuple[float, Optional[Cell]]:
        i, j = hm.cell(*q)
        if 0 <= i < rows and 0 <= j < cols:
            return float(hm.top[i, j]), (i, j)
        return math.nan, None

    def hides(c: Optional[Cell]) -> bool:
        return over is not None and c is not None and bool(over[c] > h)

    def prior_edge(q) -> float:
        # The prior's house height at its first cell inward of q, within house_in.
        for k in range(int(round(house_in / hm.res)) + 1):
            i, j = hm.cell(*(q - o * k * hm.res))
            if 0 <= i < rows and 0 <= j < cols and math.isfinite(house[i, j]):
                return float(house[i, j])
        return math.nan

    def seen_through(q) -> bool:
        # The air where the roof's edge would be, on the line and just inside it.
        if free is None:
            return False
        at = [(*(q - o * k), e.height + dz)
              for k in (0.0, 0.15, 0.15 + hm.res) for dz in (0.2, 0.0, -0.2)]
        return bool(np.all(free(np.array(at))))

    last = unseen = lower = s = 0.0
    while s < reach:
        s += hm.res
        p = p0 + d * s
        if within is not None and not within(p - o * 0.5):
            break
        here = [top(p - o * k) for k in (0.0, 0.15, 0.15 + hm.res)]
        seen = [(t, c) for t, c in here if math.isfinite(t)]
        if not any(abs(t - h) < 0.5 for t, _ in seen) and seen_through(p):
            break
        # A wing in front stops it, seen there or not. 前面有一翼就停下，不论这里看没看到。
        out, c_out = top(p + o * 1.0)
        if math.isfinite(out) and out > h - 0.5 and not hides(c_out):
            break
        if any(hides(c) for _, c in here):
            # Under something not of the building, higher than the eave, the eave
            # is hidden: the gutter may run on there.
            unseen, lower, last = 0.0, 0.0, s
            continue
        if not seen:
            if house is not None and abs(prior_edge(p) - h) <= house_tol:
                # Not seen where the prior has the house's edge at the eave's height:
                # the roof may go on.
                unseen, lower, last = 0.0, 0.0, s
                continue
            unseen += hm.res
            if unseen > gap:
                break
            continue
        roof = [c for t, c in seen if abs(t - h) < 0.5]
        if (not roof and house is not None and all(t > h for t, _ in seen)
                and abs(prior_edge(p) - h) <= house_tol):
            # Higher, where the prior has the house's edge at the eave's height: the
            # roof rising inward of a line measured a little askew, not a higher roof.
            unseen, lower, last = 0.0, 0.0, s
            continue
        if not roof:
            # Lower, for a short way: what is under the overhang. 较低且不长：屋檐下面的东西。
            lower += hm.res
            if any(t > h for t, _ in seen) or lower > under + 1e-6:
                break
            continue
        if apart is not None and any(apart[c] for c in roof):
            break
        unseen, lower, last = 0.0, 0.0, s
    return round(last, 3)


def _name_levels(lines: List[Eave], ground: float) -> None:
    """Give unique, readable names such as 'upper south gutter', 'lower south gutter (2)'."""
    if not lines:
        return
    hs = sorted(e.height - ground for e in lines)
    two_levels = hs[-1] - hs[0] > 1.5
    seen: Dict[str, int] = {}
    for e in lines:
        level = ''
        if two_levels:
            level = 'upper ' if e.height - ground > (hs[0] + hs[-1]) / 2 else 'lower '
        base = level + e.name
        seen[base] = seen.get(base, 0) + 1
        e.name = base if seen[base] == 1 else f'{base} ({seen[base]})'


@dataclass
class Rectangle:
    """An oriented rectangle: centre (north, east), length along bearing_deg, width across."""

    center: Tuple[float, float]
    length: float
    width: float
    bearing_deg: float

    def to_uv(self, p: Sequence[float]) -> Tuple[float, float]:
        b = math.radians(self.bearing_deg)
        dn, de = p[0] - self.center[0], p[1] - self.center[1]
        return dn * math.cos(b) + de * math.sin(b), -dn * math.sin(b) + de * math.cos(b)

    def to_ne(self, u: float, v: float) -> Tuple[float, float]:
        b = math.radians(self.bearing_deg)
        return (self.center[0] + u * math.cos(b) - v * math.sin(b),
                self.center[1] + u * math.sin(b) + v * math.cos(b))


def building_rectangle(hm: HeightMap, b: Building, min_wall: float = 2.0) -> Rectangle:
    """
    Minimum-area rectangle around a building's cells (outline incl. overhangs).

    Where its angle is left open by the area, the rectangle follows the walls: the
    outline cells beside ground seen (_beside_ground). The rest of the outline may only
    be where the view ended. Fewer than min_wall metres of them say nothing.
    """
    from .geometry import _best_angle
    idx = np.argwhere(b.cells)
    pts = np.column_stack([hm.origin[0] + (idx[:, 0] + 0.5) * hm.res,
                           hm.origin[1] + (idx[:, 1] + 0.5) * hm.res])
    c = pts.mean(0)
    walls = _beside_ground(hm, b.cells)
    a = _best_angle(pts - c, walls - c if len(walls) * hm.res >= min_wall else None)
    u = (pts - c) @ np.array([math.cos(a), math.sin(a)])
    v = (pts - c) @ np.array([-math.sin(a), math.cos(a)])
    half = hm.res / 2
    u0, u1, v0, v1 = u.min() - half, u.max() + half, v.min() - half, v.max() + half
    rect = Rectangle((0.0, 0.0), u1 - u0, v1 - v0, math.degrees(a))
    cu, cv = (u0 + u1) / 2, (v0 + v1) / 2
    center = (float(c[0] + cu * math.cos(a) - cv * math.sin(a)),
              float(c[1] + cu * math.sin(a) + cv * math.cos(a)))
    return Rectangle(center, float(rect.length), float(rect.width), float(rect.bearing_deg))


def _beside_ground(hm: HeightMap, cells: np.ndarray, low: float = 1.0) -> np.ndarray:
    """
    Return the centres (north, east) of the cells of a mask beside ground seen.

    Beside ground seen means a side neighbour, not in the mask, seen lower than low m
    above the ground: there the outline is a wall, or the eave over it.
    """
    ground = np.isfinite(hm.top) & (np.nan_to_num(hm.top, nan=np.inf) < low) & ~cells
    beside = np.zeros_like(cells)
    beside[1:, :] |= ground[:-1, :]
    beside[:-1, :] |= ground[1:, :]
    beside[:, 1:] |= ground[:, :-1]
    beside[:, :-1] |= ground[:, 1:]
    idx = np.argwhere(cells & beside)
    return np.column_stack([hm.origin[0] + (idx[:, 0] + 0.5) * hm.res,
                            hm.origin[1] + (idx[:, 1] + 0.5) * hm.res])


class FreeSpace:
    """
    The lowest height at which a ray crossed each cell without hitting anything.

    Whatever stands in a cell is lower than that (minus a little). A fixed grid
    around the takeoff point, updated scan by scan. 每个格子上方最低的“空射线”高度：
    格子里的东西一定比它矮。以起飞点为中心的固定栅格，逐次扫描更新。
    """

    def __init__(self, center: Tuple[float, float], size: float = 120.0, res: float = 0.5,
                 step: float = 0.4) -> None:
        self.res, self.step = res, step
        self.origin = (center[0] - size / 2, center[1] - size / 2)
        n = int(size / res)
        self.ceiling = np.full((n, n), np.inf)

    def add(self, cam: Tuple[float, float, float], ends: np.ndarray, hit: np.ndarray,
            chunk: int = 3000) -> None:
        """Add one scan's rays (in chunks, to keep memory small)."""
        for k in range(0, len(ends), chunk):
            self._add(cam, ends[k:k + chunk], hit[k:k + chunk])

    def _add(self, cam, ends: np.ndarray, hit: np.ndarray) -> None:
        cam = np.asarray(cam, dtype=np.float64)
        vec = ends - cam
        length = np.linalg.norm(vec, axis=1)
        steps = int(np.ceil(length.max() / self.step)) if len(length) else 0
        if steps == 0:
            return
        t = np.arange(1, steps + 1) * self.step                       # metres along the ray
        frac = t[None, :] / np.maximum(length[:, None], 1e-6)
        # Stop short of a hit (the surface itself is not free space). 击中点前留一点余量。
        limit = np.where(hit, (length - self.step) / np.maximum(length, 1e-6), 1.0)
        ok = frac <= limit[:, None]
        pts = cam[None, None, :] + frac[..., None] * vec[:, None, :]
        pts = pts[ok]
        i = ((pts[:, 0] - self.origin[0]) / self.res).astype(int)
        j = ((pts[:, 1] - self.origin[1]) / self.res).astype(int)
        n = self.ceiling.shape[0]
        inside = (i >= 0) & (i < n) & (j >= 0) & (j < n)
        np.minimum.at(self.ceiling, (i[inside], j[inside]), pts[inside, 2])

    def ceiling_at(self, north: float, east: float) -> float:
        i = int((north - self.origin[0]) / self.res)
        j = int((east - self.origin[1]) / self.res)
        n = self.ceiling.shape[0]
        if 0 <= i < n and 0 <= j < n:
            return float(self.ceiling[i, j])
        return float('inf')
