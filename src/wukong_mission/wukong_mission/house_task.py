# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
M3 gutter inspection: find the nearest building, survey it in layers, inspect every eave.

The map gives no house, or only roughly where it is (a circle sure to contain
it, M2's maps). In flight (callbacks from MissionNode, decisions in a worker
thread):
  1. discovery: climb above the takeoff point, scan all around, take the
     building nearest the takeoff point (or, given a rough position, the one
     in that circle nearest its centre); if there is none within depth
     range, move on the way the drone faced on the ground (towards the
     rough position) and scan again                                   -> Decide
  2. survey, one station at a time: after every scan, refit the building
     and choose only the next station along the ring (high ring first: the
     far side is first visited high and far off, and seen from above before
     the low ring comes near it)
                                                                      -> Decide
  3. height map of everything seen, eaves on every level, viewpoints  -> photos
Choosing one station at a time matters: from the takeoff point only the near
side is visible, so a ring planned from it could put far-side stations inside
the unseen part of the house. Facing the building at every station, the drone
sees how far it extends before going there.
逐站规划：起飞点只能看到房屋的近侧，一次排好整圈站点可能让远侧站点落进没看到的部分。
M3 水槽检查：地图不给房屋，或只给大概位置（一定包住房屋的圆，M2 的地图）。起飞后环视，
取离起飞点最近的建筑（给了大概位置时，取圆内离圆心最近的建筑；有效深度距离内没有时，
沿起飞前机头的朝向、或朝大概位置前进再看），分两层环绕扫描，再识别所有楼层的屋檐并逐段拍照。
"""

import dataclasses
from dataclasses import asdict, dataclass
import heapq
import json
import math
import os
import threading
from typing import Callable, Dict, List, Optional, Sequence, Tuple
import weakref

import numpy as np
from wukong_flight.skills import (check_plan, Decide, GoTo, HeightField, in_column, Land,
                                  Limits, margin_of, on_lot, ReturnHome, Scan, Skill, Takeoff,
                                  TakePhoto)
from wukong_perception.geometry import compass, DEPTH_RANGE, Eave, merge
from wukong_perception.heightmap import (_dilate, _inside_hull, _label, bare_crowns,
                                         building_rectangle, buildings, crowns, eave_lines,
                                         eave_pieces, edge_cells, EdgePiece,
                                         FreeSpace, ground_height, HeightMap, Rectangle,
                                         short_eaves, unseen_edges, unseen_stretches)
from wukong_perception.register import align_scans, Alignment
from wukong_perception.voxels import Column, FREE, VoxelConfig, VoxelMap

from .explore import (back_along, ExploreConfig, FRAME_SIDE_DEG, FRAME_VIEW_DEG,
                      legs_facing_ahead, reach, sloped, Stop, stops_of, too_steep)
from .gutter_task import DOWN_LABEL, GutterRequest, GutterTask, matching_gutters
from .inspection import (EAVE_PIECES, InspectionConfig, lengthened, OUTLINE_STRETCHES,
                         plan_inspection, ROOF_NOT_SEEN, Skipped, surfaces_from_heightmap)
from .judge import Judge
from .pathplan import CAMERA_ABOVE_BODY, Planner, PointSight, route_home
from .prior import (agreed_pieces, building_labels, heights_at, measured_as_given,
                    over_column, place, place_each, PLAIN_SIGHT, target_mask, unplaced,
                    zones as prior_zones)
from .world import RoughHouse, WorldMap

DISCOVERY = 'discovery'
LOOK_AROUND = 'look around'        # scan labels of the discovery phase
LOOK_AHEAD = 'look ahead'
CLASSIFY = 'what kind of house'
OVERVIEW = 'house overview'
# The overview photos turned aside (overview_shots).
OVERVIEW_LEFT = OVERVIEW + ', turned left'
OVERVIEW_RIGHT = OVERVIEW + ', turned right'
# The target photographed straight down from above it, and the decision in which the
# model marks its outline on that photo (_top_view, _outline_step).
TOP_VIEW = 'target from above'
OUTLINE = 'target outline'
SURVEY_STEP = 'survey step'
CONTINUE = 'continue'              # go on with the queued stops (seen_free_only)
WAY_CHECK = 'way check'            # scan along the way before going on
# Scan across the roof from above it before going over (_roof_look): it shows
# the roof, not its eaves. 越过屋顶之前从上方看过去的扫描：看到的是屋面，不是屋檐。
ROOF_LOOK = 'roof look'
# What the frozen rules took for a crown, and the site prior would take for one of its
# buildings if anything supported it, photographed with the gimbal camera (_look); and
# the decision that asks the model what it is.
LOOK_AT = 'what was measured'
WHAT_IT_IS = 'what it is'
UNSEEN_HOUSE = 'house (not seen yet)'   # no-fly zone of the building's unseen cells
MARKED_OTHERS = 'other buildings (marked from above)'   # for choosing stations only
SEEN_BUILDINGS = 'buildings (seen)'      # no-fly zones of what was seen
SEEN_OTHER = 'trees and the rest (seen)'
SEEN_BARE = 'bare crowns (seen)'
# What a way check costs, as metres of flight, when choosing between ways: in
# Gazebo it takes about 8 s (turn, settle, scan, decide), some 20 m at the speeds
# flown. 选路时一次 way check 折合的航程：Gazebo 中约 8 秒（转向、停稳、扫描、决定），
# 按实际飞行速度约 20 米。
LOOK_COST = 20.0
# A leg moving no more than this across counts as straight up or down (class A+D).
# 水平移动不超过这么多的一段算竖直升降（A+D 级）。
STRAIGHT = 0.1             # m
# The bearing a look straight down is noted with (_looks): not a compass bearing.
# 朝正下方看时记下的"方位"（_looks），不是罗盘方位。
DOWN = 100.0


@dataclass(frozen=True)
class SurveyConfig:
    discovery_altitude: float = 6.0     # m above the takeoff point, climbing straight up
    discovery_headings: int = 8
    # The look-around sees only DEPTH_RANGE metres. When it finds no building,
    # move on in steps the way the drone faced on the ground (the operator sets
    # it down facing the house) and scan again. A step is taken only if what it
    # sweeps was seen free (voxels.VoxelMap), and not if any depth point lies
    # within the step plus advance_clearance ahead. The last step may be
    # shorter, down to min_advance. 环视只能看到有效深度距离以内。找不到建筑时，沿起飞
    # 前机头的朝向（操作员把飞机朝着房屋放下）逐步前进再扫描。只有这一步扫过的空间确认
    # 为空才前进；前方在这一步加 advance_clearance 以内看到任何深度点也不前进。最后一步
    # 可以短一些，但不短于 min_advance。
    advance_step: float = 3.0
    advance_clearance: float = 4.0
    min_advance: float = 0.5
    # The column above the takeoff point that the operator confirms open, from
    # the ground to the highest altitude allowed: the only place class A climbs
    # or descends straight, and, since a level camera does not see beside the
    # drone, the first step needs this much known round it
    # (docs/OBSTACLE_AVOIDANCE.md, L0 and section 9). 操作员确认开阔的起飞点上方竖直
    # 通道，从地面到允许的最高高度：A 级只在这里竖直升降；水平的相机看不到机身旁边，
    # 第一步需要周围这么大的已知空间。
    open_column_radius: float = 3.5
    # M4 class A (docs/OBSTACLE_AVOIDANCE.md, L2): fly only where the voxel map
    # has seen the way free; where it has not, fly the part seen free, look
    # along the rest and decide again, or skip that stop. It needs depth frames
    # mapped in flight too: from a hover a level camera cannot see a climb.
    # False plans as M3 did, space not seen counting as free outside the house:
    # for comparison only (run_task --fly-unseen).
    # M4 A 级：只飞体素地图确认为空的路线；没确认的部分先飞已确认的一段，看一眼再决定，
    # 或者跳过这一站。飞行中的深度帧也要加入地图：悬停时水平相机看不到爬升段。
    # False 时按 M3 的方式规划，房屋以外没看到的空间算作空，只用于对比。
    seen_free_only: bool = True
    min_building_height: float = 2.5    # m; lower things (cars, fences) are not houses
    min_building_area: float = 20.0     # m^2
    # Given a rough position, once discovery can move no closer: the part of the
    # house that must be seen from outside the circle. 给了大概位置、不能再靠近时，
    # 从圆外至少要看到房屋多大的一部分。
    min_part_area: float = 8.0          # m^2
    # Raised pieces with only unseen cells between them, up to this far apart,
    # are one building (heightmap.buildings): with a 10 m depth range a row's
    # front and back roofs were seen, its ridge never, and it came out as two.
    # 只隔着没看到的格子、相距不超过这么远的几块算同一栋：10 米量程下联排的前后坡都看到了，
    # 屋脊始终没看到，被分成了两栋。
    unseen_gap: float = 4.0             # m
    low_offset: float = 7.0             # m out from the outline, low ring
    low_altitude: float = 4.5
    high_offset: float = 10.0           # high ring: far enough to see the near roof edge
    high_above_top: float = 2.5         # m above the building's highest point
    # The high ring must see the near roof edge, down to this far below the top,
    # in the depth camera's view (29 deg up and down) and range (_high_ring).
    # 高圈要在深度相机的视场（上下各 29 度）和有效距离内看到比最高点低这么多的近处屋檐。
    eave_below_top: float = 3.0         # m
    depth_half_vfov_deg: float = 29.0
    spacing: float = 9.0                # m between stations along a ring
    min_step_deg: float = 15.0          # each new station at least this far round
    # A station in a no-fly zone moves to the nearest free spot up to station_shift
    # along the ring and station_inward nearer the outline (_station_near): on
    # tree_front a bare tree and a street light refused every station in front of
    # the house, though there was room between them.
    station_shift: float = 4.5          # m
    station_inward: float = 3.0         # m
    # A moved station stands at the edge of a margin. Past the edge of a tree's may
    # be twigs never seen: offline, one moved round tree_front's bare tree came
    # 1.8 m from twigs on its far side. So it keeps this much more from what is not
    # a building; buildings are seen whole.
    station_clear: float = 1.5          # m
    # A bare crown (heightmap.bare_crowns) is seen in part all through the survey:
    # its twigs, 2 or 3 cm thick, are too thin for the depth camera. In Gazebo, a
    # ring station 3.3 m from what had been seen of tree_front's bare tree hovered
    # 2.7 m from its twigs; offline, a way check on the way to a station came
    # 2.8 m from them. So while surveying it keeps this much more than tree_margin.
    # The photos are planned against every scan, the crown seen from all round:
    # in the four recorded flights of tree_front with the tree margin, their
    # viewpoints and legs kept 4.9 m or more from that tree.
    bare_clear: float = 1.5             # m
    # Such a crown may be a building seen from the side: in the owner's scene in Gazebo
    # a neighbour's wall and eave, none of its roof in view, were taken for a bare crown,
    # and its 4.5 m closed the way to a survey station and, twice, the way home. Where
    # the site prior would take a piece of what was seen for its building as a whole,
    # but for positive support (prior.agreed_pieces), or with no prior a neighbour the
    # scans measured would (measured_pieces), the drone photographs it with the
    # gimbal camera and asks the model what it is (_look): once, if enough of it is in
    # sight (_look_need), its nearest cell lies within look_range of the drone, and the
    # line to it is clear. There it was first seen 3.6 m to 9.6 m off. At most look_max
    # a flight.
    # Pieces within look_join of each other are one look: seen along it, the wall came
    # in pieces of 0.2 to 0.8 m^2, 1.4 m to 1.6 m apart (20261213-100843).
    look_range: float = 10.0            # m
    look_area: float = 0.5              # m^2, as much as prior.agreed_pieces' evidence
    # Nearer, less: what is as large in the picture as look_area at look_range, but no
    # less than look_least (5 cells). On tree_corner (20261214-201128) a strip of a
    # neighbour's eave, 0.36 m^2 when the drone was 1.6 m from it, was taken for a
    # crown; it measured 0.76 m^2 only once the drone was 20 m off, and then closed
    # the way home: the drone came home without a photo.
    look_least: float = 0.2             # m^2
    look_max: int = 6
    look_join: float = 2.0              # m
    # A cell keeps a look's answer while its measured top stays within look_same of the
    # top photographed: past it, something else was measured there since (branches over
    # the wall), not what the model was shown, and it may be looked at again.
    look_same: float = 0.3              # m
    # Townhouse rows: survey only this far either side of the takeoff point's
    # position along the row (the target unit and its neighbours' boundaries).
    # 联排：只扫描起飞点沿房屋长轴的投影前后各这么远。
    row_window: float = 12.0
    seen_fill: float = 0.6              # m; holes this small in seen ground count as seen
    row_extension: float = 15.0         # m; a row may go on this far past what is seen
    # Where a row ends, as depth sees it: rays crossed the strip just past the
    # seen outline (end_strip, m past it), across the row, lower than any home
    # stands (end_clear, m above the ground) over end_seen_share of it. A row
    # that went on would have stopped them. A home read from the photo whose end
    # is within end_unit_gap of such an end is the end unit (no home is that
    # narrow), whatever the photo was judged: in Gazebo, an end unit's side
    # wall, in shadow, was once taken for another home. 深度看到的整排尽头：
    # 射线从看到的轮廓外侧那一条地带横穿而过，高度低于任何住宅（离地 end_clear 米），
    # 覆盖其中 end_seen_share 的部分；整排若继续，射线会被挡住。照片读出的那一户离这样的
    # 尽头不到 end_unit_gap 米时就是端户（没有这么窄的住宅），不论照片怎么判断：Gazebo
    # 中曾把端户背光的侧墙当成另一户。
    end_strip: Tuple[float, float] = (0.5, 2.0)
    end_clear: float = 2.5
    end_seen_share: float = 0.6
    end_unit_gap: float = 3.0
    visit_radius: float = 3.0           # m around where the drone has been: known free
    max_stations: int = 40
    # Class A+D, a detached house: where the high ring could not stand (a neighbour's
    # lot, a wood), the roof ring goes above the roof's edge instead, roof_inset inside
    # it, every roof_spacing metres, at the height of a roof look; its down camera sees
    # the eave below. A stretch of edge within roof_cover of where a high ring station
    # faced was seen from there. A+D 级、独立屋：高圈站不了的地方（邻居的地块、树林），
    # 改在屋面边缘内侧 roof_inset 处的上方布站，每隔 roof_spacing 米，高度与越过屋顶前
    # 看一眼时相同；下视相机看得到下方的屋檐。离高圈某站正对的点 roof_cover 以内的边缘，
    # 已经从那里看过。
    roof_inset: float = 0.5             # m
    roof_spacing: float = 6.0           # m
    roof_cover: float = 4.5             # m
    # A roof station in a margin moves this far at most towards the ridge, facing out
    # still: the down camera's wider side then lies across the eave, 73 deg, some
    # 4.6 m either way 6 m below. In close_neighbours a neighbour's roof, seen only in
    # pieces from a corner, was taken for a bare crown, and its margin reached over
    # the eave. 在余量内的屋顶站点最多向屋脊方向挪这么远，仍朝外：下视相机较宽的一边
    # 横跨屋檐，73 度，6 米以下左右各约 4.6 米。close_neighbours 中，从一个角上只看到
    # 零碎几块的邻居屋面被当成了光秃树冠，它的余量伸到了屋檐上方。
    roof_inward: float = 3.0            # m
    # ...and, where nothing that way is free, this far at most to either side along
    # the edge: the narrower side of the down camera, 58 deg, reaches some 2.9 m
    # either way 5.3 m below, so the middle of the edge stays in view.
    roof_shift: float = 2.0             # m
    # Class A+D, after the low ring: above the roof again where nothing past its
    # outline was seen for at least unseen_edge along it (a porch's edge, low and in
    # front, behind a crown from the low ring), as a roof station. A+D 级，低圈之后：
    # 屋面轮廓外侧什么都没看到、且沿轮廓至少 unseen_edge 长的地方（门廊的边缘，低而
    # 靠前，低圈看过去被树冠挡住），像屋顶站点那样再到屋面上方看一次。
    unseen_edge: float = 1.0            # m
    # ...and then over what of the roof, inside the outline marked from above, no survey
    # scan saw (the top ring, _top_stations): for each piece of it of roof_told or more,
    # top_reach round at a time (roof_to_see), where the drone may stand nearest it,
    # top_near off at most (the down camera's wider side sees 4.6 m ahead, 6 m below) and
    # top_apart from where one stood before.
    top_reach: float = 3.0              # m
    top_near: float = 4.5               # m
    top_apart: float = 2.0              # m
    # What of that roof is still not seen when the survey ends is reported
    # (_roof_not_seen): the same pieces, of roof_told or more.
    roof_told: float = 0.5              # m^2
    roof_rim: float = 1.0               # m; and what lies this near it (roof_not_seen)
    # Photograph this far past a party wall read from the overview photo, so
    # that the boundary between the homes shows in the picture (in Gazebo the
    # reading was up to 1.1 m off; 1.0 m missed one). The part past it is judged
    # only if the photo shows the boundary further out. 在读出的共用墙外多拍这么远，
    # 好让两户的分界出现在照片里（Gazebo 中读数最多差 1.1 米，1.0 米时漏过一次）；
    # 这部分只有照片显示分界更靠外时才判断。
    party_wall_margin: float = 1.5
    # The overview photos, left, straight and right, overlap this much (overview_shots).
    overview_overlap_deg: float = 10.0
    # The target's outline first (docs/OBSTACLE_AVOIDANCE.md, L0): once the target is
    # found, climb in the open column to top_view_altitude above the ground, fly to
    # above the target, photograph straight down with the gimbal camera, and have the
    # model mark the target's roofs (outline.py). Measured on photos from a fixed
    # camera (sim/outline_check.py, 2026-12-18): from 30 m a detached house fits the
    # picture and 26 outlines of 26 lay within 0.5 m of the truth; from 18 m the house
    # fitted in 3 scenes of 13. So it is flown only where the map allows that height.
    # Discovery has seen the near side only, so the first photo may not be over the
    # middle: where the outline is cut by the picture, or its middle lies more than
    # top_view_off from below the drone, the drone moves above that middle and
    # photographs again, top_view_retakes times at most (3.6 m off the middle, 4
    # pictures of 26 cut the roof). Two: on tree_corner in Gazebo the first photo was
    # taken over the porch, 6 m from the middle, and cut the roof; the middle of what
    # a cut picture shows is not yet the roof's.
    top_view: bool = True
    top_view_altitude: float = 30.0     # m above the ground
    top_view_off: float = 2.0           # m
    top_view_retakes: int = 2


def overview_shots(here: Sequence[float], look: Sequence[float], hfov_deg: float,
                   overlap_deg: float) -> List[Tuple[str, float]]:
    """
    Return the overview photos to take from here, left to right: (label, bearing rad).

    The middle one looks at look, the home to inspect; the others are turned
    left and right as far as keeps overlap_deg in common with it: 187 deg in
    front with the 69 deg camera. A house seldom fits one photo: from 9.6 m,
    two_storey's house was cut off at one end and its garage at the other (73
    deg in all), and the model once took it for part of a row (2026-12-06).
    Whether it stands alone or in a row shows beside its ends, where a
    neighbour may stand 3 to 6 m off; and discovery has seen only part of it.
    So all three are taken, whatever was measured.
    """
    base = math.atan2(look[1] - here[1], look[0] - here[0])
    turn = math.radians(hfov_deg - overlap_deg)
    return [(OVERVIEW_LEFT, base - turn), (OVERVIEW, base), (OVERVIEW_RIGHT, base + turn)]


def clip_to_window(eaves: Sequence[Eave], window: Rectangle, margin: float = 1.0,
                   min_length: float = 1.0, across_margin: Optional[float] = None) -> List[Eave]:
    """
    Keep the parts of eaves within a townhouse survey window (along the row's long axis).

    Eaves across the row (end units' sides) are kept whole if inside.
    只保留扫描窗口内（沿联排长轴方向）的屋檐部分。
    """
    lo, hi = -window.length / 2 - margin, window.length / 2 + margin
    # An end unit's side eave lies past the unit's end by the roof overhang.
    # 端户侧面的屋檐比户界多出屋顶挑出的距离。
    am = margin if across_margin is None else across_margin
    alo, ahi = -window.length / 2 - am, window.length / 2 + am
    out = []
    for e in eaves:
        u0, v0 = window.to_uv(e.start)
        u1, v1 = window.to_uv(e.end)
        # Across the row (an end unit's side): judged by direction, not by exact
        # coordinates, since a measured eave is never exactly square to the row.
        # 横跨联排的屋檐（端户侧面）按方向判断：测得的屋檐不会与长轴严格垂直。
        if abs(u1 - u0) < 0.5 * e.length:
            if alo <= (u0 + u1) / 2 <= ahi:
                out.append(e)
            continue
        if max(u0, u1) < lo or min(u0, u1) > hi:
            continue

        def at(u):
            t = (u - u0) / (u1 - u0)
            return (round(e.start[0] + t * (e.end[0] - e.start[0]), 3),
                    round(e.start[1] + t * (e.end[1] - e.start[1]), 3))
        a, b = max(min(u0, u1), lo), min(max(u0, u1), hi)
        if b - a < min_length:
            continue
        s, t = (at(a), at(b)) if u0 < u1 else (at(b), at(a))
        out.append(Eave(e.name, s, t, e.height, e.side_bearing_deg))
    return out


def _length(start: Sequence[float], route: Sequence[Sequence[float]]) -> float:
    """Return how far route is from start, through each of its points, in metres."""
    pts = [tuple(start[:3])] + [tuple(p) for p in route]
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def _leg_errors(limits: Limits, home: Tuple[float, float], a: Sequence[float],
                b: Sequence[float], flown: Sequence[Sequence[float]] = (),
                margins_on_flown: bool = False) -> List[str]:
    """
    Return why the leg a -> b fails the plan check on its own, as Mission checks it.

    Looser than Planner.segment_free: from within a margin a leg may go out,
    not deeper (check_plan). Only the leg's own errors, not those of the
    landing the check needs at the end. flown: the points flown through, as
    Mission keeps them (HouseTask.trail); margins_on_flown: hold a leg along them to
    the margins of what was seen since too, which Mission does not (check_plan).
    与飞行检查一致：在余量内只能往外飞；只看这一段
    本身的错误，不看检查要求的结尾降落。flown：飞过的点，与 Mission 记录的一样。
    """
    errors = check_plan([GoTo(*b[:3]), Land()], limits, home, initial=tuple(a[:3]),
                        flown=flown, margins_on_flown=margins_on_flown).errors
    return [e for e in errors if e.startswith('skill 1 ')]


def _in_margin(planner: Planner, p: Sequence[float]) -> bool:
    """
    Return whether p is within the margin of any of the planner's no-fly zones, or off the lot.

    Off the lot (drifted past its edge, Codex, PR 19) every plan from p is refused, as
    within a margin, and the way out is the same: back along the trail or a step onto it.
    在地块外（漂移越过边界）时，从 p 出发的规划全被拒绝，和在余量内一样，退出的办法也一样。
    """
    return (any(z.contains(*p[:3]) for z in planner.zones_at(p))
            or not on_lot(planner.limits.lot, p[0], p[1]))


def _heading_after(legs: Sequence[GoTo], heading: float) -> float:
    """Return the heading after flying legs: towards the last point one was told to face."""
    for g in reversed(legs):
        if g.look_at is not None:
            return math.atan2(g.look_at[1] - g.east, g.look_at[0] - g.north)
    return heading


def _distance_to(hm: HeightMap, cells: np.ndarray, p: Sequence[float]) -> float:
    """Return the horizontal distance from p to the nearest of the height map's cells."""
    idx = np.argwhere(cells)
    return float(np.min(np.hypot(hm.origin[0] + (idx[:, 0] + 0.5) * hm.res - p[0],
                                 hm.origin[1] + (idx[:, 1] + 0.5) * hm.res - p[1])))


def _long_axis(r: Rectangle) -> Rectangle:
    """Return the same rectangle with u along its longer side (a row's long axis)."""
    if r.width > r.length:
        return Rectangle(r.center, r.width, r.length, (r.bearing_deg + 90) % 360)
    return r


def _at(p: Sequence[float]) -> str:
    """Return a point for the log: N 1.2 E -3.4 alt 5.6."""
    return f'N {p[0]:.1f} E {p[1]:.1f} alt {p[2]:.1f}'


def _along(r: Rectangle, a: Tuple[float, float], b: Tuple[float, float]) -> Rectangle:
    """Return the same rectangle with u along the side nearer the direction from a to b."""
    (ua, va), (ub, vb) = r.to_uv(a), r.to_uv(b)
    if abs(vb - va) > abs(ub - ua):
        return Rectangle(r.center, r.width, r.length, (r.bearing_deg + 90) % 360)
    return r


def _lot_mask(hm: HeightMap, lot: Sequence[Tuple[float, float]]) -> np.ndarray:
    """Return which of hm's cells have their centre over the lot (even-odd rule)."""
    rows, cols = hm.top.shape
    n = hm.origin[0] + (np.arange(rows) + 0.5) * hm.res
    e = hm.origin[1] + (np.arange(cols) + 0.5) * hm.res
    nn, ee = np.meshgrid(n, e, indexing='ij')
    inside = np.zeros((rows, cols), dtype=bool)
    for (n0, e0), (n1, e1) in zip(lot, list(lot[1:]) + [lot[0]]):
        if e0 == e1:
            continue
        cross = (e0 > ee) != (e1 > ee)
        at = n0 + (ee - e0) * (n1 - n0) / (e1 - e0)
        inside ^= cross & (nn < at)
    return inside


def _cell_points(z: HeightField) -> List[Tuple[float, float, float]]:
    """Return the middle of each of a zone's cells at its top (north, east, altitude)."""
    return [(z.origin[0] + (i + 0.5) * z.res, z.origin[1] + (j + 0.5) * z.res, top)
            for (i, j), top in z.cells.items()]


def _edges(pts: np.ndarray, res: float = 0.5) -> np.ndarray:
    """
    Return the points of the columns at the edge of what pts cover, on a grid of res.

    Each column at the highest of its points; an edge column has one of its four
    sides empty. A roof's edge holds its gutter: what a photo must not show of
    another building. res no finer than the points' own spacing (the survey's
    zones are 0.5 m), or every column is an edge. 每列取最高点；四邻有空的列在边缘上。
    屋面的边缘就是水槽所在。网格不能比点的间距更细（测绘的禁飞区是 0.5 米），否则每列都在边缘上。
    """
    if not len(pts):
        return pts
    ij = np.floor(pts[:, :2] / res).astype(np.int64)
    tops: dict = {}
    for c, z in zip(map(tuple, ij), pts[:, 2]):
        tops[c] = max(tops.get(c, -math.inf), float(z))
    out = [((i + 0.5) * res, (j + 0.5) * res, z) for (i, j), z in tops.items()
           if any((i + di, j + dj) not in tops for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)))]
    return np.array(out).reshape(-1, 3)


def _dilate_mask(mask: np.ndarray, k: int) -> np.ndarray:
    out = mask.copy()
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if di * di + dj * dj <= k * k:
                out |= np.roll(np.roll(mask, di, 0), dj, 1)
    return out


def _nearest_along(seeds: List[Tuple[float, Tuple[int, int], int]], cells: set, reach: int,
                   res: float) -> dict:
    """
    Return, per cell, the seed's label nearest it along cells within reach cells of each other.

    seeds: (distance, cell, label). Cells no seed reaches are left out.
    """
    best: dict = {}
    heap = list(seeds)
    heapq.heapify(heap)
    steps = [(di, dj, res * math.hypot(di, dj)) for di in range(-reach, reach + 1)
             for dj in range(-reach, reach + 1) if di or dj]
    while heap:
        d, c, k = heapq.heappop(heap)
        if c in best:
            continue
        best[c] = k
        for di, dj, step in steps:
            n = (c[0] + di, c[1] + dj)
            if n in cells and n not in best:
                heapq.heappush(heap, (d + step, n, k))
    return best


def measured_pieces(hm: HeightMap, neighbours: Sequence[np.ndarray], ij: np.ndarray,
                    h: np.ndarray, confirmed: Optional[np.ndarray], share: float = 0.9,
                    reach: float = 0.5, above: float = 0.5) -> np.ndarray:
    """
    Return which cells are a neighbour's the scans measured, piece by piece, as a model says.

    Where there is no site prior, the neighbours the scans tell by their roofs
    (heightmap.buildings, the house to inspect left out) stand in for its buildings
    (prior.agreed_pieces). ij: the cells' (row, column) on hm's grid; h: their heights
    above the takeoff point's ground; neighbours: each one's cells on hm's grid. A
    piece, 8-connected, is a neighbour's as a whole when share of its cells or more lie
    on it: within reach of its convex outline, and no higher than above over the
    highest that was measured of it (what sim/evaluate.py scores a look by, with the
    footprint). And only if a model has called most of its cells a building
    (confirmed, HouseTask._look): a piece that held roof would have been told a
    building by it, so the model's word is the only support it can have. In Gazebo
    (tree_corner, 20261214-201128) a 2 m strip of a neighbour's north eave, seen past
    the edge of the roof the scans had measured, was taken for a crown; its 3 m closed
    the way home along the trail, and the drone came home without a photo. What the
    model says narrows nothing by itself: the piece must still lie on a neighbour as a
    whole. The cells the model called a building are judged as pieces of their own
    too: a piece mostly of cells it was not shown, or said were something else, is
    left as it was, but for those of its cells the model did call a building, where
    they lie on a neighbour as a whole (tree_corner, 20261217-095813: the foot of the
    neighbour's wall, touching the spruce's low branches).
    """
    ij = np.asarray(ij, dtype=int).reshape(-1, 2)
    out = np.zeros(len(ij), dtype=bool)
    if confirmed is None or not len(ij) or not len(neighbours):
        return out
    said = np.asarray(confirmed, dtype=bool).reshape(-1)
    lo = ij.min(axis=0)
    grid = np.zeros(tuple(ij.max(axis=0) - lo + 1), dtype=bool)
    grid[tuple((ij - lo).T)] = True
    labels, count = _label(grid)
    lab = labels[tuple((ij - lo).T)]
    every = np.bincount(lab, minlength=count + 1)
    told = np.bincount(lab, weights=said.astype(float), minlength=count + 1)
    want = (told > 0) & (2 * told >= every)
    want[0] = False
    if want.any():
        k = max(1, int(round(reach / hm.res)))
        good = np.zeros(count + 1, dtype=bool)
        for cells in neighbours:
            outline = _dilate(_inside_hull(np.argwhere(cells), cells.shape), k)
            tallest = float(np.nanmax(hm.top[cells])) + hm.ground_level
            on = outline[ij[:, 0], ij[:, 1]] & (h <= tallest + above)
            good |= (np.bincount(lab, weights=on.astype(float), minlength=count + 1)
                     >= share * every)
        out = (good & want)[lab]
    # The cells the model called a building, as pieces of their own: joined to cells
    # it was not shown, or said were something else, they are still what it said.
    if said.any() and not said.all():
        sub = np.zeros(len(ij), dtype=bool)
        sub[said] = measured_pieces(hm, neighbours, ij[said], np.asarray(h)[said],
                                    np.ones(int(said.sum()), dtype=bool), share, reach, above)
        out |= sub
    return out


def ring_stations(rect: Rectangle, offset: float, spacing: float,
                  end_offsets: Optional[Tuple[float, float]] = None
                  ) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """
    Stations around an outline: (position, point to face), corners included.

    Each station faces the nearest point of the outline, so the depth camera
    looks straight at the wall and roof edge in front of it. end_offsets
    (at -u, at +u) replace offset along the length: a townhouse window ends at
    a party wall with a neighbour beyond it, so the ring must not grow there.
    沿外扩矩形布站，每个站点朝向建筑轮廓上离它最近的点。end_offsets 单独指定长轴两端的
    外扩距离：联排窗口在分户墙处结束，墙外是邻居，那一端不应外扩。
    """
    lo, hi = end_offsets if end_offsets is not None else (offset, offset)
    hv = rect.width / 2 + offset
    u_lo, u_hi = -rect.length / 2 - lo, rect.length / 2 + hi
    corners = [(u_hi, hv), (u_lo, hv), (u_lo, -hv), (u_hi, -hv)]
    out = []
    for k in range(4):
        (u0, v0), (u1, v1) = corners[k], corners[(k + 1) % 4]
        n = max(1, int(math.ceil(math.hypot(u1 - u0, v1 - v0) / spacing)))
        for i in range(n):
            u, v = u0 + (u1 - u0) * i / n, v0 + (v1 - v0) * i / n
            face = (max(-rect.length / 2, min(rect.length / 2, u)),
                    max(-rect.width / 2, min(rect.width / 2, v)))
            out.append((rect.to_ne(u, v), rect.to_ne(*face)))
    return out


def roof_seen(polygon: Sequence[Sequence[float]], hm: HeightMap, fill: float, res: float = 0.5
              ) -> Tuple[np.ndarray, np.ndarray]:
    """
    Return the places of the roof inside an outline, and which of them a scan saw.

    polygon: the home's outline marked from above, (north, east): inside it it is all
    roof, seen or not. The places are the middles of a grid of res within it, (N, 2);
    one is seen where the height map has a height within fill of it (a hole between a
    scan's rays is no roof missed).
    """
    from .outline import beyond
    poly = np.array(polygon, float)
    lo, hi = poly.min(axis=0), poly.max(axis=0)
    at = np.stack(np.meshgrid(np.arange(lo[0] + res / 2, hi[0], res),
                              np.arange(lo[1] + res / 2, hi[1], res), indexing='ij'),
                  axis=-1).reshape(-1, 2)
    at = at[beyond(at, poly) <= 0.0]
    seen = np.isfinite(hm.top)
    if fill > 0.0:
        seen = _dilate_mask(seen, max(1, int(round(fill / hm.res))))
    ij = np.floor((at - np.array(hm.origin)) / hm.res).astype(int)
    on = (ij >= 0).all(axis=1) & (ij < np.array(seen.shape)).all(axis=1)
    known = np.zeros(len(at), bool)
    known[on] = seen[ij[on, 0], ij[on, 1]]
    return at, known


def stand_by(piece: np.ndarray, at: np.ndarray, near: float,
             may_stand: Callable[[Sequence[float]], bool]) -> Optional[np.ndarray]:
    """
    Return where to stand to see into a piece of roof not seen, (north, east), or None.

    Of the places at, the one nearest the piece's middle that the drone may stand at
    and that has some of the piece within near of it: the down camera sees that far
    ahead. Its middle may be further: roof not seen is closed to the drone with the
    map's margin, so the middle of a piece 6 m wide has no place within near of it that
    is open, and a rule that asked for one gave no station at all (two_storey,
    20261221-193848: 56 m^2 of roof not seen with a margin of 2 m, the east eave over
    the garage measured over 3 of its 10 m). From its side the camera sees the piece's
    rim; what is left is nearer the next time.
    """
    mid = piece.mean(axis=0)
    gap = np.linalg.norm(at[:, None] - piece[None], axis=2).min(axis=1)
    for k in np.argsort(np.linalg.norm(at - mid, axis=1), kind='stable'):
        if gap[k] <= near and may_stand(at[k]):
            return at[k]
    return None


def pieces_of(places: np.ndarray, res: float) -> List[np.ndarray]:
    """Return places on a grid of res, (N, 2), in pieces that touch, corners too; largest first."""
    if not len(places):
        return []
    grid = np.round((places - places.min(axis=0)) / res).astype(int)
    cells = {(int(i), int(j)): k for k, (i, j) in enumerate(grid)}
    out = []
    while cells:
        first = next(iter(cells))
        todo, piece = [first], [cells.pop(first)]
        while todo:
            i, j = todo.pop()
            for c in ((i + a, j + b) for a in (-1, 0, 1) for b in (-1, 0, 1)):
                if c in cells:
                    piece.append(cells.pop(c))
                    todo.append(c)
        out.append(places[sorted(piece)])
    return sorted(out, key=len, reverse=True)


def roof_to_see(places: np.ndarray, res: float, told: float, reach: float) -> List[np.ndarray]:
    """
    Return what of the roof not seen to go and look at, in the order to do so: (N, 2) each.

    places: where no scan saw the roof, on a grid of res (roof_seen). What is gone to
    is what the report would tell of (roof_not_seen): the pieces of told m^2 or more,
    all of each and nothing else. With one measure for both, nothing is reported as
    not seen that the drone did not first go to see; with two, pieces between them
    were named in three reports of five and never gone to (2026-12-21). A piece is
    taken a round of reach at a time, where most of it lies first: one look sees
    about that much.
    """
    kept = [p for p in pieces_of(places, res) if len(p) * res ** 2 >= told - 1e-9]
    left = np.vstack(kept) if kept else np.empty((0, 2))
    out = []
    while len(left):
        near = np.linalg.norm(left[:, None] - left[None], axis=2) <= reach
        k = int(near.sum(axis=1).argmax())
        out.append(left[near[k]])
        left = left[~near[k]]
    return out


def roof_not_seen(polygon: Sequence[Sequence[float]], hm: HeightMap, fill: float, told: float,
                  rim: float, res: float = 0.5) -> List[Skipped]:
    """
    Return what HouseTask._roof_not_seen does, of the outline polygon and the map hm.

    A piece is what roof_seen leaves with fill, of told m^2 or more. With fill a piece
    is smaller all round than what was not seen, so it is told with every place by it
    that has no height itself, and with the places within rim of those: where a roof's
    edge runs into roof not seen, its last stretch is too short to make an eave or a
    piece of one (heightmap.eave_pieces: under 0.5 m, or within 0.6 m of another eave's
    end), and nothing else says that it may run on. On two_storey (20261221-193848) the
    east eave's first 0.6 m were measured so, the next 6 m not seen.
    """
    at, known = roof_seen(polygon, hm, fill, res)
    bare = at[~roof_seen(polygon, hm, 0.0, res)[1]]
    found = [p for p in pieces_of(at[~known], res) if len(p) * res ** 2 >= told - 1e-9]
    out = []
    for k, core in enumerate(found, 1):
        by = np.linalg.norm(bare[:, None] - core[None], axis=2).min(axis=1) <= fill + res
        cells = at[np.linalg.norm(at[:, None] - bare[by][None], axis=2).min(axis=1) <= rim]
        lo, hi = bare[by].min(axis=0) - res / 2, bare[by].max(axis=0) + res / 2
        mid = (lo + hi) / 2
        ends = (((mid[0], lo[1]), (mid[0], hi[1])) if hi[1] - lo[1] >= hi[0] - lo[0]
                else ((lo[0], mid[1]), (hi[0], mid[1])))
        why = (f"{by.sum() * res ** 2:.1f} m^2 of the roof inside the home's outline as "
               f'marked from above, N {lo[0]:.1f} to {hi[0]:.1f}, E {lo[1]:.1f} to '
               f'{hi[1]:.1f}: no scan saw it; an eave may run there, and a gutter hang')
        out.append(Skipped(f'roof not seen {k} of {len(found)}', ROOF_NOT_SEEN, k,
                           tuple(float(v) for v in ends[0]), tuple(float(v) for v in ends[1]),
                           why, len(found),
                           points=[(float(n), float(e)) for n, e in cells], cell=res))
    return out


class NotWanted(RuntimeError):
    """A decision given up: a sudden battery drop took the flight over (give_up)."""


class HouseTask(GutterTask):
    """State of one inspection in flight; answers MissionNode's callbacks."""

    def __init__(self, world: WorldMap, request: GutterRequest, start: Tuple[float, float],
                 out_dir: str, judge: Judge, instruction: str,
                 cfg: InspectionConfig = InspectionConfig(),
                 survey: SurveyConfig = SurveyConfig(),
                 log: Callable[[str], None] = print, facing: float = 0.0) -> None:
        # facing: the drone's heading on the ground (radians from north), the
        # way discovery moves on when the house is out of depth range; given a
        # rough position, it moves on towards that instead.
        # facing：起飞前的机头朝向（自北起算的弧度），环视看不到房屋时朝这个方向前进；
        # 地图给了大概位置时改为朝大概位置前进。
        super().__init__(world, request, start, out_dir, judge, instruction, cfg, log)
        self.hint: Optional[RoughHouse] = None
        if world.rough_houses:
            houses = {h.name: h for h in world.rough_houses}
            if request.house not in houses:
                raise ValueError(f'no house "{request.house}" on the map '
                                 f'(have: {", ".join(houses)})')
            self.hint = houses[request.house]
            c = self.hint.approx_center
            facing = math.atan2(c[1] - start[1], c[0] - start[0])
        self.facing = facing
        self.advances = 0              # discovery steps taken towards the house
        self.survey = survey
        # The open column's radius: the site's, where it gives one (WorldMap).
        self.column_radius = (world.open_column_radius if world.open_column_radius is not None
                              else survey.open_column_radius)
        # Line the survey scans up with each other before measuring the eaves
        # (register.align_scans): PX4's heading is off by up to several degrees,
        # differently from scan to scan, and an eave seen from two stations came
        # out in two places. 测量屋檐之前先把测绘扫描相互对齐：PX4 的航向误差可达数度，
        # 每次扫描都不一样，同一条屋檐从两个站点看会落在两个位置。
        self.register = True
        self.alignment: Optional[Alignment] = None
        self._aligned: Optional[Tuple[int, list]] = None   # (scans seen, scans lined up)
        self.rect: Optional[Rectangle] = None          # what the survey goes round
        # The whole building: as seen so far (seen_rect), and, once the model has marked
        # it from above, with the rest of its outline (_update_building).
        self.full_rect: Optional[Rectangle] = None
        self.seen_rect: Optional[Rectangle] = None
        self._whole: Optional[Rectangle] = None        # with the outline, if it is used
        self._others_cache: Optional[tuple] = None     # see _marked_others
        # Progress round the building is measured about this point, fixed after
        # discovery: the outline's centre moves as more of the building is seen.
        # 绕行进度以发现阶段确定的固定点为参考；外接矩形的中心会随着看到更多而移动。
        self.anchor: Optional[Tuple[float, float]] = None
        self.visited: List[Tuple[float, float]] = [start]   # where the drone has been
        # Photo-based judgement of the house (classify.py). None: nothing is
        # inspected; the mission refuses and flies home.
        self.classifier = None
        self.overview: Optional[Tuple[str, tuple]] = None   # (photo path, pose)
        self.overview_sides: Dict[str, Tuple[str, tuple]] = {}   # turned aside, by label
        self.house = None                                    # Classification
        self.is_row = world.townhouse
        self.look: Optional[Tuple[float, float]] = None     # where the overview photo looked
        self.refusal: Optional[str] = None                   # why nothing was inspected
        self.free = FreeSpace(start)                         # where rays went unhindered
        self._rays_added = 0
        # Seen free, occupied or unknown (L2); built when first needed.
        # 三态体素地图，第一次用到时才建立。
        self.voxels: Optional[VoxelMap] = None
        self._voxel_rays = 0
        # Shared with the keeper (keeper.Site), which takes frames into the map between
        # decisions and reads it: the map is written under this lock, by one of them.
        self.map_lock = threading.Lock()
        self._deciding: Optional[int] = None          # the thread a decision runs on
        self._unwanted = False
        self._way_limits: Optional[Limits] = None      # the last a decision gave
        self._ground: Optional[float] = None       # the latest height map's ground level
        # The zones _seen_in_flight made: worked out again from the others each time.
        # _seen_in_flight 生成的禁飞区：每次都从其他禁飞区重新算出。
        self._from_flight: 'weakref.WeakSet[HeightField]' = weakref.WeakSet()
        self._flight_cache: dict = {}
        self.explore = ExploreConfig()
        # The plan check knows the open column too (Limits.column_radius), with the
        # body _in_column takes. 计划检查也知道起飞通道，机体范围与 _in_column 相同。
        self.world = dataclasses.replace(world, limits=dataclasses.replace(
            world.limits, column_radius=self.column_radius,
            column_body=self.explore.radius + VoxelConfig().res))
        # Where the drone has flown, the first point above the takeoff point
        # (class A goes home this way), and the points of the skills just given.
        # 飞过的路线（A 级沿它回家），第一个点在起飞点上方；以及刚给出的技能经过的点。
        self.trail: List[Tuple[float, float, float]] = []
        self._flying: List[Tuple[float, float, float]] = []
        # Stops still to fly to (seen_free_only): a survey station or the photo
        # viewpoints. 还要去的站点或拍照视点。
        self._queue: List[Stop] = []
        self._queue_kind = ''
        self._queue_limits: Optional[Limits] = None
        self._station_from = (0.0, 0.0)        # progress and angle when the station was chosen
        self._skipped_stations: List[Tuple[float, float, float]] = []
        self._via_column: set = set()          # stops already sent round by the open column
        # Plans one eave's photos as _after_survey did, within the limits given; and the
        # segments that took another viewpoint in flight (_next_viewpoint).
        self._plan_photos = None
        self._replanned: set = set()
        self._column_chosen: set = set()       # ... because that was shorter (_by_column)
        self._looks: List[Tuple[Tuple[float, float, float], float]] = []
        self.way_checks = 0
        # What was photographed for the model to say what it is (_look): each piece's
        # cells (north, east) and whether it said a building; the piece being looked at,
        # its photo, and the decision the look came before; each look, as saved.
        self._looked_at: List[Tuple[np.ndarray, bool]] = []    # (cells n, e, h; building)
        # The piece being looked at: (cells, m^2, which cells are in sight).
        self._look_points: Optional[Tuple[np.ndarray, float, np.ndarray]] = None
        self._look_photo: Optional[Tuple[str, tuple]] = None
        self._after_look = SURVEY_STEP
        self.looks: List[dict] = []
        # The target marked from above (_top_view): the photo just taken, as on_photo
        # got it with the wall time, each answer placed (outline.Marked), and the
        # last one that gave an outline, its corners given their heights after the
        # survey (_measure_outline). Saved (outline.json). The survey goes round it
        # (_update_building), and what of it no eave was measured along goes in the
        # report (_outline_stretches).
        self._top_photo: Optional[Tuple[str, tuple, float]] = None
        self._top_views = 0
        self.marks: list = []
        self.outline = None
        self._roof_looks: List[Tuple[float, float, float]] = []   # see _roof_look
        self.building_top = 0.0
        self.ring = 'high'             # high ring first, then the roof ring (A+D), then low
        self._faces: dict = {}         # ring station label -> (ring, point faced, position)
        self.progress = 0.0            # radians travelled round the building in this ring
        self.stations = 0
        self.eaves = []
        # The site prior (prior.py): where it lies, placed by what is measured; its
        # zones, worked out again when that or the house's outline changes.
        self.prior = world.prior
        self.placement = unplaced(world.prior) if world.prior is not None else None
        self._prior_cache: Optional[tuple] = None
        self._placed_for: Optional[int] = None      # scans the prior was placed by
        self._prior_seen: Optional[HeightMap] = None   # the height map its zones agree with
        # Its buildings told apart, and those placed each by itself (prior.place_each).
        self._prior_labels = (building_labels(world.prior) if world.prior is not None
                              and world.prior.has_heights else None)
        self._prior_each: dict = {}

    # -- before takeoff ------------------------------------------------------------------

    def before_takeoff(self) -> Optional[str]:
        """
        Return why not to take off, from what is known before it; None to fly.

        Snow lying on the site: the gutters may be under it, and stereo depth finds
        little on smooth snow (docs/PLAN.md M4, "Seasons"). Something the site prior
        shows standing over the open column: the operator confirms the column clear,
        and a prior that may put a crown there asks for another spot
        (docs/OBSTACLE_AVOIDANCE.md, "Where to land").
        """
        p = self.prior
        if p is None:
            return None
        if p.snow:
            when = f' ({p.weather_date})' if p.weather_date else ''
            return (f'snow lies on the site{when}: the gutters may be under it, and the '
                    f'depth cameras find little on smooth snow')
        over = over_column(p, self.start, self.column_radius,
                           max(self.world.limits.min_altitude, PLAIN_SIGHT))
        if over:
            return f'{over}; place the drone where nothing stands over it'
        return None

    def plan(self) -> List[Skill]:
        """Climb above the takeoff point and look all around; the rest is decided in flight."""
        s = self.survey
        n0, e0 = self.start
        alt = s.discovery_altitude
        skills: List[Skill] = [Takeoff(alt)]
        for k in range(s.discovery_headings):
            b = 2 * math.pi * k / s.discovery_headings
            look = (round(n0 + 10 * math.cos(b), 2), round(e0 + 10 * math.sin(b), 2))
            skills += [GoTo(n0, e0, alt, look_at=look), Scan(f'{LOOK_AROUND} {k + 1}')]
        return skills + [Decide(DISCOVERY), ReturnHome()]

    # -- in flight -----------------------------------------------------------------------

    def _heightmap(self, survey_only: bool = False) -> Optional[HeightMap]:
        """
        Height map of the scans; survey_only takes only those that measure the house.

        Those are the survey's scans and the down camera's looks round
        (_survey_clouds). The forward camera's looks round are far away, coarse,
        and taken right after takeoff, when the position estimate is least
        settled: good for finding the house, not for measuring its eaves.
        环视扫描距离远、分辨率低，又是刚起飞时拍的，
        位置估计最不稳定：用来找房子可以，用来测量屋檐不行。

        The ground level still comes from all scans. The depth camera looks
        straight ahead, so a station facing a wall a few metres away sees no
        ground at all; only the discovery scans (and stations looking past the
        building) do. Without them the tallest peak near zero was a wall band
        (1.3 m), and every eave came out 1.3 m too low.
        地面高度仍用全部扫描估计：深度相机水平朝前，正对几米外墙面的站点完全看不到地面，
        只有环视扫描（以及从房屋旁边看过去的站点）能看到。不用它们时，0 附近最高的峰是墙面
        （1.3 米），所有屋檐都低了 1.3 米。
        """
        self._still_wanted()
        if not self.depth:
            return None
        clouds = list(self.depth.clouds)
        ground = None
        if survey_only:
            if self.register:
                clouds = self._lined_up()
            kept = self._survey_clouds(clouds)
            if kept is not None:
                everything = merge(clouds)
                if everything is not None:
                    ground = ground_height(everything[:, 2])
                clouds = kept
        pts = merge(clouds)
        if pts is None:
            return None
        hm = HeightMap.from_points(pts, res=0.2, ground_level=ground)
        self._ground = hm.ground_level
        return hm

    def _survey_clouds(self, clouds: list) -> Optional[list]:
        """
        Return the scans among clouds that measure the house (one per scan), or None.

        None while the survey has taken under four. They are the survey's scans and
        the down camera's looks round (class A+D): from discovery_altitude over the
        takeoff point it looks straight down at what stands within a few metres of
        the open column, as near as a roof station's down camera. The forward
        camera's looks round, far and coarse, stay out (_heightmap). In the owner's
        scene in Gazebo (2026-12-12) a porch canopy 2.7 m up, 2.8 m from the
        takeoff point, below the house's gable end, was in no survey scan of any
        flight: the ring stations were too high for a level camera to see it so
        near, the low ring could not stand in front for the trees, and the voxel
        map, which had it from those looks, told the edge ring that past the
        gable's edge had been seen. Its gutter, with leaves in it, was never
        photographed nor reported; the looks round had seen 2.3 m of it.

        They are not lined up with the survey (_survey_scans): looking down at the
        ground and a canopy they have little that fixes a turn, and lined up they
        moved other scans and the short eaves measured from them. PX4's heading
        was 6 deg off then, alike at every heading, which moves what stands 3 m
        away by 0.3 m round the column; the canopy's eave, squared to the house,
        came out 0.15 m from its gutter's line, as the house's other eaves do.
        """
        take = self._survey_scans()
        if sum(take) < 4:
            return None
        labels = list(getattr(self.depth, 'labels', []))
        labels += [''] * (len(clouds) - len(labels))
        return [c for c, s, lab in zip(clouds, take, labels)
                if s or (str(lab).startswith(LOOK_AROUND) and str(lab).endswith(DOWN_LABEL))]

    def _survey_scans(self) -> List[bool]:
        """Return, per scan, whether it looked at the house (not on the way, nor around)."""
        labels = list(getattr(self.depth, 'labels', []))
        labels += [''] * (len(self.depth.clouds) - len(labels))
        # Scans along the way look past the house, not at it. A roof look sees
        # only roof: lined up with the rest, one was turned 9 deg and made a
        # false eave near the ridge (row_middle, 10 m depth range).
        # 沿途的扫描不是对着房屋。从屋顶上方看过去只看到屋面：与其他扫描对齐时曾有一次被
        # 转了 9 度，在屋脊附近多出一条假屋檐（row_middle，10 米量程）。
        return [not str(lab).startswith((LOOK_AROUND, LOOK_AHEAD, WAY_CHECK, ROOF_LOOK))
                for lab in labels]

    def _lined_up(self) -> list:
        """
        Return the scans with the survey scans lined up with each other.

        Each is turned about where the vehicle was (register.align_scans); made
        once for the scans there are, a second or two offline for a survey of 46.
        每次扫描绕当时飞机的位置旋转对齐；对已有的扫描只算一次。
        """
        clouds = list(self.depth.clouds)
        if self._aligned is not None and self._aligned[0] == len(clouds):
            return self._aligned[1]
        poses = list(getattr(self.depth, 'poses', []))
        if len(poses) != len(clouds):         # no pose to turn each about: as they are
            return clouds
        out, self.alignment = align_scans(clouds, [p[:2] for p in poses],
                                          survey=self._survey_scans())
        self._aligned = (len(clouds), out)
        moved = [h for h, m in zip(self.alignment.headings, self.alignment.matched) if m > 0]
        if moved:
            self.log(f'[house] {len(moved)} scan(s) lined up: heading corrected by '
                     f'{min(moved):+.1f}..{max(moved):+.1f} deg')
        return out

    def on_decide(self, label: str, pose: Sequence[float]
                  ) -> Tuple[Optional[list], Optional[Limits], str]:
        """Answer a Decide skill; from here to the answer the keeper leaves the map as it is."""
        with self.map_lock:             # a round of the keeper's that runs ends first
            self._deciding = threading.get_ident()
        try:
            out = self._decided(label, pose)
            if out[1] is not None:
                self._way_limits = self._bare_kept_from(out[1])
        finally:
            self._deciding = None
        return out

    def _decided(self, label: str, pose: Sequence[float]
                 ) -> Tuple[Optional[list], Optional[Limits], str]:
        # Where the drone has been counts as known round it (visit_radius), at the
        # heights it works at; high above the house for the photo from above it says
        # nothing of what stands below.
        if not (label == OUTLINE or (label == CONTINUE and self._queue_kind == 'top view')):
            self.visited.append((pose[0], pose[1]))
        self._record_trail(pose)
        if label == WHAT_IT_IS:
            self._what_it_is()
            label = self._after_look
        if label in (SURVEY_STEP, CONTINUE):
            look = self._look(label, pose)
            if look is not None:
                return look
        if label == DISCOVERY:
            return self._after_discovery(pose)
        if label == OUTLINE:
            return self._outline_step(pose)
        if label == CONTINUE:
            return self._continue(pose)
        if label == SURVEY_STEP:
            return self._survey_step(pose)
        if label == CLASSIFY:
            why = self._classify()
            if why:
                return self._refuse(why)
            return self._survey_step(pose)
        return None, None, f'unknown decision {label}'

    def _after_discovery(self, pose):
        hm = self._heightmap()
        if hm is None:
            return None, None, 'no depth scans'
        # Placed as soon as buildings are seen: until then its zones keep their
        # margins as far off as it may lie.
        self._place_prior(hm)
        found = self._found(hm)
        if not found:
            self.decide_note = self._nothing_found(pose)
            step = self._advance(pose)          # may say why it cannot move on
            if step is None:
                step = self._look_over(pose)
            if step is not None:
                return step
            if self.hint is not None:
                # Stopped outside the circle, the depth range may reach only part
                # of the house, too little for a whole one; the circle surely holds
                # it. 停在圆外时，有效深度距离可能只够看到房屋的一部分，不到一整栋的
                # 面积；而圆里一定有这栋房屋。
                found = self._found(hm, self.survey.min_part_area)
            if not found:
                return None, None, self.decide_note
        target = found[0]
        self._update_building(hm, target)
        r = self.rect
        self.anchor = r.center
        which = 'nearest building' if self.hint is None else 'building at the rough position'
        self.log(f'[house] {which} {target.distance:.1f} m away: about '
                 f'{r.length:.0f} x {r.width:.0f} m so far, at least {target.top:.1f} m high')
        if self.classifier is None:
            return self._refuse('no way to judge what kind of house this is')
        step = self._top_view(pose, hm)
        if step is not None:
            return step
        return self._front_photos(pose, hm, target)

    def _front_photos(self, pose, hm: HeightMap, target):
        """Face the building and photograph it, to judge what kind of house it is."""
        # Before choosing what to survey. 先判断房屋类型再决定扫描范围。
        limits = self._survey_limits(hm)
        planner = Planner(limits, home=self.start)
        cur = (round(pose[0], 2), round(pose[1], 2), round(pose[2], 2))
        way, here = self._overview(cur, hm, target, planner)
        look = self.look = self._front_point()
        if self.survey.seen_free_only:
            heading = float(pose[3]) if len(pose) > 3 else self.facing
            skills: List[Skill] = list(legs_facing_ahead(cur, heading, way, None, self.explore))
        else:
            skills = [GoTo(*p) for p in way]
        self._flying = list(way) + [here]
        # Turning on the spot, left to right (overview_shots). Steady: the ruler is
        # drawn with the recorded pose. 刻度尺按记录的位姿绘制，须等稳定。
        shots = overview_shots(here, look, self.world.camera_hfov_deg,
                               self.survey.overview_overlap_deg)
        for label, bearing in shots:
            at = look if label == OVERVIEW else (round(here[0] + 10.0 * math.cos(bearing), 2),
                                                 round(here[1] + 10.0 * math.sin(bearing), 2))
            skills += [GoTo(*here, look_at=at), TakePhoto(label, steady=True)]
        skills.append(Decide(CLASSIFY))
        home = self._way_home(here, planner)
        if self.survey.seen_free_only:
            home_legs = legs_facing_ahead(here, shots[-1][1], home, None, self.explore)
        else:
            home_legs = [GoTo(*p) for p in home]
        return (skills + home_legs + [ReturnHome()], self._flight_limits(limits),
                'photographing the house to judge what kind it is')

    def _top_view(self, pose, hm: HeightMap, over: Optional[Tuple[float, float]] = None):
        """
        Fly to above the target and photograph straight down for its outline; None if not.

        The target's outline first (SurveyConfig.top_view): up the open column to
        top_view_altitude, level to above the target (over: where, else the middle of
        what has been seen of it), the picture's wider side along the building's
        longer one, and a photo with the gimbal camera straight down; the model marks
        the target on it next (OUTLINE, _outline_step). The way is flown as any other,
        only through space seen free, a stop of the queue (_run_queue): at that height
        nothing seen stands near, and the camera looks ahead as the drone goes.
        None without a gimbal camera or a classifier that marks (classify), where the
        map's altitude limit is below that height, or after the photos allowed.
        """
        s, lim = self.survey, self.world.limits
        if not s.top_view or self._top_views > s.top_view_retakes or not self.has_gimbal() \
                or not hasattr(self.classifier, 'mark_target') or self.full_rect is None:
            return None
        if lim.max_altitude < s.top_view_altitude - 1e-6:
            if not self._top_views:
                self.log(f'[house] no photo from above: it needs {s.top_view_altitude:g} m, '
                         f'the map allows {lim.max_altitude:g} m')
                self._top_views = s.top_view_retakes + 1
            return None
        # Above the ground, but no higher than the map allows above the takeoff point.
        alt = round(min(hm.ground_level + s.top_view_altitude, lim.max_altitude), 2)
        c = over if over is not None else self.full_rect.center
        goal = (round(float(c[0]), 2), round(float(c[1]), 2), alt)
        # The picture is wider than high: its top faces across the longer side, the
        # way nearer north (the model was measured with north up).
        up = math.radians(_long_axis(self.full_rect).bearing_deg + 90.0)
        if math.cos(up) < 0.0:
            up += math.pi
        face = (round(goal[0] + 10.0 * math.cos(up), 2), round(goal[1] + 10.0 * math.sin(up), 2))
        self._top_views += 1
        label = TOP_VIEW if self._top_views == 1 else f'{TOP_VIEW} {self._top_views}'
        self._top_photo = None
        self._queue = [Stop(goal, face, (TakePhoto(label, gimbal_pitch=-90.0, steady=True),
                                         Decide(OUTLINE)), label)]
        self._queue_kind = 'top view'
        note = (f'climbing to {alt:.0f} m to photograph the target from above, over '
                f'N {goal[0]:.1f} E {goal[1]:.1f}, for its outline' if over is None else
                f'photographing the target again from above the middle of its outline, '
                f'N {goal[0]:.1f} E {goal[1]:.1f}')
        self.log(f'[house] {note}')
        return self._run_queue(pose, self._survey_limits(hm), note)

    def _no_top_view(self, stop: Stop, why: str, pose):
        """Go on without the photo from above that cannot be reached (_run_queue)."""
        self.log(f'[house] no {stop.label}: {why}; going on without it')
        self._queue = []
        self._top_views = self.survey.top_view_retakes + 1
        return self._after_top_view(pose)

    def _after_top_view(self, pose):
        """Go on to judging the kind of house, from wherever the drone is."""
        hm = self._heightmap()
        target = self._target(hm) if hm is not None else None
        if target is None:
            self.decide_note = 'lost the building after the photo from above'
            return None, None, self.decide_note
        self._update_building(hm, target)
        return self._front_photos(pose, hm, target)

    def _outline_step(self, pose):
        """
        Have the model mark the target on the photo from above, keep it, and go on.

        The answer is placed on the level of the building's top as seen so far, by
        the pose the photo was taken at (outline.place), and saved with every other
        of the flight in outline.json, for the evaluator to score against the truth
        (sim/outline_check.py --flight). Where the picture cuts the outline, or its
        middle is not below the drone, another photo is taken from above that middle
        (SurveyConfig.top_view_off). The survey then goes round it (_update_building);
        without one, round what is measured. No answer, nor a failure to answer, lets the
        drone nearer to anything.
        """
        from . import outline as ol
        s = self.survey
        photo = self._top_photo
        self._top_photo = None
        k = len(self.marks) + 1
        if photo is None:
            self.log('[house] no photo from above came: no outline')
            return self._after_top_view(pose)
        path, shot, taken = photo
        ground = self._ground if self._ground is not None else 0.0
        marked = os.path.join(self.out_dir, f'target_from_above_{k}_marked.jpg')
        try:
            answer = self.classifier.mark_target(
                (path, shot), marked, ground, self.world.camera_hfov_deg,
                ol.MAP_KINDS.get(self.world.house_kind or ''))
            m = ol.place(os.path.basename(path), shot, taken, answer, self.building_top)
        except Exception as e:   # noqa: B902 - network, model, image: no outline
            m = ol.Marked(os.path.basename(path), tuple(shot), taken, why=str(e))
        self.marks.append(m)
        self._save_marks()
        if not m.ok:
            self.log(f'[house] no outline from photo {k} from above: {m.why}')
            return self._after_top_view(pose)
        self.outline = m
        if os.path.isfile(marked):       # a replayed answer comes without its picture
            ol.draw(marked, os.path.join(self.out_dir, f'target_from_above_{k}_outline.jpg'),
                    m.pixels)
        a = m.answer
        off, cut = m.off_centre(), bool(a.get('cut_by_picture'))
        p = np.array(m.outline)
        size = p.max(axis=0) - p.min(axis=0)
        self.log(f'[house] the target marked from above (photo {k}, {a.get("seconds", 0):.0f} s'
                 f'): {len(m.outline)} corners, {size[0]:.1f} m north to south by '
                 f'{size[1]:.1f} m, its middle {off:.1f} m from below the drone'
                 + (', cut by the picture' if cut else '')
                 + f'; {len(a.get("others", []))} other building(s), '
                 f'{len(a.get("trees", []))} tree(s); {a.get("kind", "?")}: {a.get("note", "")}')
        if cut or off > s.top_view_off:
            hm = self._heightmap()
            step = self._top_view(pose, hm, m.middle()) if hm is not None else None
            if step is not None:
                return step
        return self._after_top_view(pose)

    def _save_marks(self) -> None:
        with open(os.path.join(self.out_dir, 'outline.json'), 'w', encoding='utf-8') as f:
            json.dump([x.as_dict() for x in self.marks], f, indent=1)

    def _measure_outline(self, hm: HeightMap) -> None:
        """
        Give the outline's corners the heights the survey measured (outline.measure).

        Placed on one level, the building's top as discovery saw it, the corners of a
        low wing lay up to 1.6 m too near the point below the camera (tree_corner,
        2026-12-18). Saved with the outline.
        """
        if self.outline is None:
            return
        from .outline import measure
        corners = self.outline.corners = measure(self.outline, hm)
        self._save_marks()
        seen = [c.height for c in corners if c.seen]
        self.log(f"[house] the target's outline by depth: {len(corners)} corners, "
                 f'{len(seen)} of them measured'
                 + (f', {min(seen):.1f} to {max(seen):.1f} m high' if seen else ''))

    def _overview(self, cur: Tuple[float, float, float], hm: HeightMap, target,
                  planner: Planner
                  ) -> Tuple[List[Tuple[float, float, float]], Tuple[float, float, float]]:
        """
        Return the way to the viewpoint of the overview photos, and the viewpoint.

        The photos are for judging what kind of house it is. From above a house
        lower than the drone, the level camera looks down on its roof and its
        walls fall below the picture: in Gazebo, from 6 m up and 8-10 m off,
        single-storey houses showed only 0.5 m of wall and were judged with low
        confidence, so not inspected. Then the drone goes straight down the
        open column above the takeoff point until the bottom of the picture
        meets the ground a metre in front of the house (2 deg to spare for
        tilt), so the whole front shows, from the ground up. Ending half a metre
        up the wall was not enough: a plain wall cut off by the frame was once
        judged with low confidence again. A house as tall as the drone goes down
        too: from 6 m up, 9.6 m off, two_storey's ground floor was below the
        picture, and it was judged one storey 12 times in 31 (2026-12-06).
        Outside the column class A does not go straight down (L0): with a 10 m
        depth range a house is found only after moving on from the takeoff point
        (3 m, 6 m up), and from there the picture showed only a roof, once judged
        not a house. So it first goes back the way it came, into the column,
        which also puts the house further off, more of it in the picture; with
        no such way it stays where it is.
        从比房屋高的地方，水平的相机俯视屋顶，墙在画面以下：Gazebo 中从 6 米高、8 到
        10 米外看单层房屋，墙只露出 0.5 米，判断把握不大，于是不检查。这时沿起飞点上方的
        竖直通道直接下降，直到画面下沿落在房屋前方 1 米的地面上（留 2 度给倾斜），让整个
        正面从地面起都在画面里。下沿只到墙上离地 0.5 米处还不够：被画面截断的素墙曾再次被
        判为把握不大。竖直通道以外 A 级不竖直下降：10 米
        量程下要离开起飞点前进（3 米、6 米高）才找到房屋，从那里拍的照片只有屋面，曾被判为
        不是房屋。所以先沿来路回到竖直通道里；没有这样的路时保持高度。
        """
        ground = hm.ground_level
        way: List[Tuple[float, float, float]] = []
        if not self._in_column(cur):
            back = back_along(self.trail, cur, planner.segment_free)
            k = next((k for k, p in enumerate(back) if self._in_column(p)), None)
            if k is None:
                return [], cur
            way = [tuple(round(float(v), 2) for v in p) for p in back[:k + 1]]
        at = way[-1] if way else cur
        half = math.radians(self.world.camera_vfov_deg / 2 - 2.0)
        ahead = max(_distance_to(hm, target.cells, at[:2]) - 1.0, 0.0)
        alt = min(at[2], max(self.world.limits.min_altitude + 0.5,
                             ground + ahead * math.tan(half)))
        return way, (at[0], at[1], round(alt, 2))

    def _advance(self, pose):
        """
        Move one step on towards the house, scan, and decide again; None if not allowed.

        Straight on from the takeoff point the way the drone faced on the ground,
        at the discovery altitude, the depth camera facing the way it moves. Not
        past _search_reach(); not if any depth point lies in the corridor ahead
        (whatever it is, the
        drone does not fly towards it blind); and only if all the step sweeps
        was seen free. Not seeing anything in the way is not enough: a frame may
        be missing or may not cover the way. 沿起飞时的朝向直线前进一步，深度相机朝前。
        最远到 _search_reach()；前方走廊里有任何
        深度点就不前进（不管那是什么，都不盲目飞过去）；并且这一步扫过的空间必须全部确认
        为空。只是没看到障碍不够：可能缺了一帧，或者那一帧没照到前进的路线。
        """
        s = self.survey
        u = (math.cos(self.facing), math.sin(self.facing))
        here = (pose[0], pose[1], pose[2])
        done = self._along(pose)
        reach = min(done + s.advance_step, self._search_reach())
        if reach - done < s.min_advance:
            return None
        ahead = self._in_the_way(here, u, reach - done + s.advance_clearance)
        if ahead is not None:
            self.decide_note += f'; something {ahead:.1f} m ahead: not moving on towards it'
            return None
        nxt = (round(self.start[0] + reach * u[0], 2), round(self.start[1] + reach * u[1], 2),
               round(here[2], 2))
        x = self.explore
        clear = self._update_voxels().first_blocked(here, nxt, x.radius, x.half_height)
        if clear is not None:
            self.decide_note += (f'; the way ahead is seen free for only {clear:.1f} m of '
                                 f'{math.dist(here, nxt):.1f}: not moving on')
            return None
        look = (round(nxt[0] + 10 * u[0], 2), round(nxt[1] + 10 * u[1], 2))
        self.advances += 1
        self._flying = [nxt]
        note = f'{self.decide_note}: moving {reach:.1f} m on to look again'
        self.decide_note = note
        skills = [GoTo(*nxt, look_at=look), Scan(f'{LOOK_AHEAD} {self.advances}'),
                  Decide(DISCOVERY), ReturnHome()]
        return skills, self.world.limits, note

    def _look_over(self, pose):
        """
        Climb in the open column above what stands ahead, look again, and decide again.

        A house whose gable end faces the drone shows, from the discovery
        altitude, a wall: its roof falls away to the sides, steeply, and is
        seen edge on, so too little of it shows to be taken for a building
        (min_building_area); and the drone may not move on towards it
        (_advance). It goes back the way it came into the open column above the
        takeoff point and climbs straight up there instead, to the corridor's
        half height and half a metre above the highest point seen ahead, so that
        it can move on over it, and looks again; from above, the roof shows
        (class A+D's down camera sees it whole). None if there is no way back
        into the column, or it would climb less than a metre or above the
        highest altitude allowed. 山墙正对飞机的房屋，从发现高度看是一面墙：屋面向两侧
        陡峭地落下、只看到侧边，看到的部分不够算一栋建筑；飞机也不能朝它前进。这时沿来路
        回到起飞点上方的竖直通道里直线爬升，到前方所见最高点之上走廊半高再加半米，好从它
        上方前进，并再看一次：从上方能看到屋面（A+D 的下视相机能看到整个屋面）。没有回到
        竖直通道的路、爬升不到 1 米或超过允许的最高高度时返回 None。
        """
        here = tuple(round(float(v), 2) for v in pose[:3])
        if not self.depth or not self.depth.clouds:
            return None
        way: List[Tuple[float, float, float]] = []
        if not self._in_column(here):
            planner = Planner(self.world.limits, home=self.start)
            back = back_along(self.trail, here, planner.segment_free)
            k = next((k for k, p in enumerate(back) if self._in_column(p)), None)
            if k is None:
                return None
            way = [tuple(round(float(v), 2) for v in p) for p in back[:k + 1]]
        at = way[-1] if way else here
        u = (math.cos(self.facing), math.sin(self.facing))
        pts = merge(list(self.depth.clouds))
        rel = pts - np.array(at)
        along = rel[:, 0] * u[0] + rel[:, 1] * u[1]
        side = np.abs(-rel[:, 0] * u[1] + rel[:, 1] * u[0])
        half = self.world.limits.margin + 1.0
        ahead = (along > 0) & (along < DEPTH_RANGE) & (side < half)
        if not ahead.any():
            return None
        alt = round(float(pts[ahead, 2].max()) + half + 0.5, 2)
        if alt > self.world.limits.max_altitude or alt < at[2] + 1.0:
            return None
        look = (round(at[0] + 10 * u[0], 2), round(at[1] + 10 * u[1], 2))
        self.advances += 1
        self._flying = way + [(at[0], at[1], alt)]
        note = (f'{self.decide_note}; '
                + ('going back into the open column, ' if way else '')
                + f'climbing to {alt:.1f} m there to look over it')
        self.decide_note = note
        heading = float(pose[3]) if len(pose) > 3 else self.facing
        skills: List[Skill] = list(legs_facing_ahead(here, heading, way, None, self.explore))
        skills += [GoTo(at[0], at[1], alt, look_at=look),
                   Scan(f'{LOOK_AHEAD} {self.advances}'), Decide(DISCOVERY), ReturnHome()]
        return skills, self.world.limits, note

    def _along(self, pose: Sequence[float]) -> float:
        """Return how far pose is from the takeoff point along the heading it had on the ground."""
        return ((pose[0] - self.start[0]) * math.cos(self.facing)
                + (pose[1] - self.start[1]) * math.sin(self.facing))

    def _search_radius(self) -> float:
        """Return how far from the takeoff point the house may be."""
        if self.hint is None:
            return self.world.search_radius
        return math.dist(self.start, self.hint.approx_center) + self.hint.radius

    def _search_reach(self) -> float:
        """
        Return how far discovery may move on: until the scans reach the whole search area.

        Given a rough position, also not into its circle (a no-fly zone until
        the house is seen) or within the margin of it.
        扫描覆盖整个搜索范围为止；给了大概位置时，也不进入那个圆（看到房屋之前是禁飞区）
        及其安全距离。
        """
        reach = self._search_radius() - DEPTH_RANGE
        if self.hint is not None:
            edge = math.dist(self.start, self.hint.approx_center) - self.hint.radius
            reach = min(reach, edge - self.world.limits.margin - 0.5)
        return reach

    def _found(self, hm: HeightMap, min_area: Optional[float] = None) -> list:
        """
        Return the buildings that may be the house, the likeliest first.

        Without a rough position: those within search_radius, nearest the
        takeoff point first. With one: those reaching into its circle, nearest
        its centre first (the circle surely holds the house; a neighbour may
        reach into it). 没有大概位置时：搜索半径内的建筑，离起飞点近的在前。有大概位置时：
        伸进那个圆的建筑，离圆心近的在前（圆一定包住房屋，邻居也可能伸进来）。
        """
        s = self.survey
        area = s.min_building_area if min_area is None else min_area
        found = self._by_lot(hm, buildings(hm, self.start, min_height=s.min_building_height,
                                           min_area=area, unseen_gap=s.unseen_gap,
                                           open_from=self._update_voxels().open_down_from),
                             area, off=False)
        if self.hint is None:
            return [b for b in found if b.distance <= self.world.search_radius]
        c = self.hint.approx_center
        near = [(_distance_to(hm, b.cells, c), b) for b in found]
        return [b for d, b in sorted(near, key=lambda x: x[0]) if d <= self.hint.radius]

    def _by_lot(self, hm: HeightMap, found: list, min_area: float, off: bool = True) -> list:
        """
        Return found with each building split where the owner's lot ends, nearest first.

        The house to inspect stands on the owner's lot; what lies past it is a
        neighbour's, however it joins on. Close neighbours' roofs, 2 m apart, joined
        the house as one building across the gap when noise filled it
        (heightmap.buildings joins pieces across unseen cells; close_neighbours with
        3 deg of heading drift). Pieces under min_area are dropped; found as it is
        without a lot. off: keep the pieces off the lot (as what is in the way); without
        them, only what may be the house (Codex, PR 19: a neighbour's roof seen whole
        before enough of the house's was ended discovery on it). 要检查的房屋在业主的
        地块上，地块以外的部分属于邻居，不管它怎么连过来：噪声填满 2 米的缝隙时，邻居的屋面
        曾与房屋连成一栋。off：是否保留地块以外的部分（作为障碍）；不保留时只剩可能是房屋的。
        """
        lot = self.world.limits.lot
        if not lot or not found:
            return found
        on = _lot_mask(hm, lot)
        out = []
        for b in found:
            for cells in (b.cells & on, b.cells & ~on) if off else (b.cells & on,):
                if cells.sum() * hm.res ** 2 < min_area:
                    continue
                idx = np.argwhere(cells)
                c = np.column_stack([hm.origin[0] + (idx[:, 0] + 0.5) * hm.res,
                                     hm.origin[1] + (idx[:, 1] + 0.5) * hm.res])
                dist = float(np.min(np.hypot(c[:, 0] - self.start[0], c[:, 1] - self.start[1])))
                out.append(dataclasses.replace(b, cells=cells, distance=dist,
                                               top=float(np.nanmax(hm.top[cells]))))
        # On the lot first, then nearest. 地块上的在前，再按远近。
        return sorted(out, key=lambda b: (not (b.cells & on).any(), b.distance))

    def _nothing_found(self, pose: Sequence[float]) -> str:
        """Say how far discovery has looked from pose and found no building."""
        if self.hint is not None:
            c, r = self.hint.approx_center, self.hint.radius
            if math.dist(pose[:2], c) + r <= DEPTH_RANGE:
                return f'no building within {r:g} m of the rough position {c}'
            return (f'no building seen yet within {r:g} m of the rough position {c} '
                    f'({math.dist(pose[:2], c):.1f} m away)')
        r = self.world.search_radius
        if DEPTH_RANGE >= r:
            return f'no building within {r:g} m'
        ahead = min(max(self._along(pose), 0.0) + DEPTH_RANGE, r)
        return (f'no building within {DEPTH_RANGE:g} m all round, '
                f'nor {ahead:.1f} m ahead on the takeoff heading')

    def _update_voxels(self) -> VoxelMap:
        """
        Add the depth frames not yet in the voxel map, and return the map.

        Made on first use, with the open column above the takeoff point
        counted free. 第一次用到时建立，起飞点上方的开阔竖直通道算空。
        """
        self._still_wanted()
        with self.map_lock:
            return self.frames_to_map(by_decision=True)[0]

    # -- for the keeper (keeper.Site) ----------------------------------------------------

    def frames_to_map(self, by_decision: bool) -> Tuple[VoxelMap, List[tuple]]:
        """
        Take the frames since the last time into the map; return it and them.

        The caller holds map_lock. by_decision: False for the keeper's rounds between
        two decisions, whose frames are recorded with the next decision's
        (DepthRecord.took), so that a replay finds the same map.
        """
        record = getattr(self.depth, 'record', None)
        if record is not None:
            record.between = not by_decision
        if self.voxels is None:
            self.voxels = VoxelMap(self.start)
            self.voxels.assume_free(Column(self.start, self.column_radius, 0.0,
                                           self.world.limits.max_altitude + 1.0))
        # The frames since the last time, in order: the scans and the frames
        # taken in flight, each saying whether it may count space free. A
        # source without take_frames (a test's) has its scans' rays only.
        # 上次以来的深度帧，按顺序：扫描和飞行中的帧，每帧说明能否计为空。没有
        # take_frames 的深度来源（测试用的）只有扫描的射线。
        take = getattr(self.depth, 'take_frames', None)
        if take is not None:
            frames = take()
        else:
            rays = getattr(self.depth, 'rays', [])
            n = len(rays)        # frames may keep arriving: take those there are now
            frames = [(*r, True) for r in rays[self._voxel_rays:n]]
            self._voxel_rays = n
        for cam, ends, hit, free in frames:
            self.voxels.add_rays(cam, ends, hit, free)
        return self.voxels, frames

    def way_limits(self) -> Limits:
        """Return the zones and limits of the last decision; before any, the flight's own."""
        return self._way_limits if self._way_limits is not None else self.world.limits

    def zones_seen(self) -> bool:
        """Return whether a decision has made zones of what was seen."""
        return self._way_limits is not None

    def _bare_kept_from(self, limits: Limits) -> Limits:
        """
        Return limits with every bare crown at the margin it has while surveying.

        The photos are planned with less (SurveyConfig.bare_clear), their legs against all
        that the scans saw of the crown. A way down goes where nobody planned to fly.
        """
        wide = self.world.limits.tree_margin + self.survey.bare_clear
        return dataclasses.replace(limits, no_fly=tuple(
            HeightField(z.origin, z.res, z.cells, z.name, wide, z.prior)
            if getattr(z, 'name', '') == SEEN_BARE and margin_of(z, limits) < wide else z
            for z in limits.no_fly))

    def way_ground(self) -> float:
        """Return the ground's height, by the latest height map."""
        return self._ground if self._ground is not None else 0.0

    def flown_at_takeoff(self) -> Column:
        """Return the part of the open column the drone flew at takeoff (L0)."""
        return Column(self.start, self.column_radius, 0.0,
                      self.survey.discovery_altitude + self.explore.half_height)

    def deciding(self) -> bool:
        """Return whether a decision runs."""
        return self._deciding is not None

    def give_up(self) -> None:
        """Have the decision that runs end soon, and no other begin: nobody wants its answer."""
        self._unwanted = True

    def _still_wanted(self) -> None:
        """
        Raise NotWanted in a decision that was given up; called where one spends its time.

        Only on the decision's own thread: the report is still to be made from the same task.
        """
        if self._unwanted and self._deciding == threading.get_ident():
            raise NotWanted('given up: a sudden battery drop')

    # -- flying only through space seen free (seen_free_only) ----------------------------

    def _record_trail(self, pose: Sequence[float]) -> None:
        """Add what was flown since the last decision, and where the drone is now."""
        self.trail.extend(self._flying)
        self._flying = []
        p = tuple(round(float(v), 2) for v in pose[:3])
        if not self.trail or math.dist(self.trail[-1], p) > 0.1:
            self.trail.append(p)

    def _continue(self, pose):
        """Go on with the queued stops after looking along the way."""
        if not self._queue:
            return None, None, 'nothing left to fly to'
        limits = self._queue_limits
        if self._queue_kind == 'station':
            # The survey's map grows with every scan. 扫描阶段的地图随每次扫描更新。
            hm = self._heightmap()
            if hm is not None:
                limits = self._survey_limits(hm)
        return self._run_queue(pose, limits, f'on to {self._queue[0].label}')

    def _run_queue(self, pose, limits: Limits, note: str):
        """
        Fly to the queued stops as far as the way has been seen free; look where it has not.

        Each stop's route is planned from where the drone will be (Planner, on
        the optimistic map) and cut to the part whose swept volume the voxel
        map has seen free (explore.reach). Stops reached whole are chained; at
        the first that is not, the drone flies the part seen free, turns to face
        the rest of the way, scans and decides again. A stop it still cannot go
        towards after looking from there is skipped. Legs are flown facing the
        way the drone goes. 每个站点的路线从飞机届时所在的位置规划，再截取扫过的空间已确认
        为空的一段。能完整到达的站点连续飞；第一个不能完整到达的，先飞已确认的一段，转向
        剩下的路线扫描一次，再重新决定。在那里看过以后仍然无法前进的站点跳过。每段都朝着
        前进方向飞。
        """
        self._queue_limits = limits
        voxels = self._update_voxels()
        # What this plan flies, as it grows: a climb back up a column it comes down in
        # this same plan is known (_column_top). 这次计划要飞的路线，随规划增长：同一计划里
        # 降下的通道可以原路爬回。
        flying: List[Tuple[float, float, float]] = []
        self._flying = flying
        # What the frames on the way here saw is in the way too. 来这里的路上看到的也算。
        ground = self._ground if self._ground is not None else self._ground_level()
        base = tuple(z for z in limits.no_fly if z not in self._from_flight)
        limits = dataclasses.replace(limits, no_fly=base + self._seen_in_flight(base, ground))
        planner = Planner(limits, home=self.start)
        x = self.explore
        cur = tuple(round(float(v), 2) for v in pose[:3])
        heading = float(pose[3]) if len(pose) > 3 else self.facing
        skills: List[Skill] = []
        if _in_margin(planner, cur):
            # Within the margin of something seen only once here (a short depth
            # range shows things late): back out the way it came first, facing
            # that way, to the first point clear of it. 到了这里才看到、已在其余量
            # 以内：先沿来路朝前退出，到第一个不在余量以内的点。
            back = self._back_out(cur, planner)
            legs = legs_facing_ahead(cur, heading, back, None, x)
            skills += legs
            heading = _heading_after(legs, heading)
            cur = tuple(back[-1]) if back else cur
            note = f'{note}; backing out of the margin of what was seen here'
        while self._queue:
            stop = self._queue[0]
            if stop.home:
                # Seen free or flown already: no need to check. 已确认为空或已飞过，不必检查。
                way = self._way_home(cur, planner, flying)
                legs = legs_facing_ahead(cur, heading, way, None, x)
                skills += legs
                heading = _heading_after(legs, heading)
                flying += [tuple(p) for p in way]
                cur = tuple(way[-1]) if way else cur
                self._queue.pop(0)
                continue
            route = self._route(planner, cur, stop.goal, self._came_from(cur, flying))
            if route is not None and self._by_column(planner, cur, stop, route, flying):
                self._column_chosen.add(stop.label)
                self._queue.insert(0, Stop(cur, None, (), 'above the takeoff point', home=True))
                continue
            if route is None:
                why = 'no way there clear of what has been seen'
            else:
                part, whole = reach(voxels, cur, route, x)
                if not whole:
                    part = self._checked_part(cur, part, planner)
                too_steep_here = False
                if not self._legal(cur, route):
                    # Never a leg steeper than class A flies, though seen free
                    # from the side; looking along it would not make it less
                    # steep. 即使已从侧面确认为空，也不飞比 A 级更陡的一段；朝它看一眼也不会
                    # 让它变缓。
                    legal = self._legal_part(cur, part)
                    too_steep_here = len(legal) < len(part)
                    part, whole = legal, False
                if too_steep_here:
                    why = 'the way there is steeper than the camera sees ahead, with no room ' \
                          'for a slope'
                    self._log_no_slope(cur, route, planner, self._came_from(cur, flying))
                elif whole:
                    legs = legs_facing_ahead(cur, heading, route, stop.face, x)
                    skills += legs + list(stop.actions)
                    flying += [tuple(p) for p in route]
                    heading = _heading_after(legs, heading)
                    cur = tuple(stop.goal)
                    self._queue.pop(0)
                    if any(isinstance(a, Decide) for a in stop.actions):
                        break
                    continue
                else:
                    end = tuple(part[-1]) if part else cur
                    nxt = next((tuple(p) for p in route if tuple(p) not in part),
                               tuple(route[-1]))
                    dn, de = nxt[0] - end[0], nxt[1] - end[1]
                    bearing = math.atan2(de, dn)
                    down = math.hypot(dn, de) < 0.1 and nxt[2] < end[2]
                    if down and self.has_down_camera():
                        # Class A+D: the down camera looks down the column from there.
                        # A+D 级：从那里由下视相机朝下看这段竖直通道。
                        bearing = DOWN
                    looking = 'along'
                    if not part and bearing != DOWN and self._looked(end, bearing):
                        # Looked along it already: what blocks it may lie beside the way,
                        # out of that view. 已经朝前看过：挡路的可能在路旁，不在那个视野里。
                        aside = self._look_at_block(voxels, end, nxt)
                        if aside is not None:
                            bearing, looking = aside, 'beside'
                    if math.hypot(dn, de) < 0.1 and bearing != DOWN:
                        why = 'the way there goes straight up or down, which the camera cannot see'
                    elif not part and self._looked(end, bearing):
                        why = 'the way there is not seen free, also after looking along it'
                    else:
                        self._looks.append((end, bearing))
                        self.way_checks += 1
                        ahead = None if bearing == DOWN else (
                            round(end[0] + 10.0 * math.cos(bearing), 2),
                            round(end[1] + 10.0 * math.sin(bearing), 2))
                        legs = legs_facing_ahead(cur, heading, part, ahead, x)
                        heading = _heading_after(legs, heading)
                        skills += legs + [Scan(f'{WAY_CHECK} {self.way_checks}'),
                                          Decide(CONTINUE)]
                        flying += [tuple(p) for p in part]
                        cur = end
                        note = f'{note}; looking {looking} the way to {stop.label}'
                        break
            way = planner.path(cur, stop.goal) if route is None else route
            if not self._in_column(cur) and self._climbs(cur, way) \
                    and stop.label not in self._via_column:
                # Change altitude above the takeoff point instead, where the way
                # up or down is known open. 改到起飞点上方升降，那里的竖直通道是开阔的。
                self._via_column.add(stop.label)
                self._queue.insert(0, Stop(cur, None, (), 'above the takeoff point', home=True))
                continue
            if self._queue_kind == 'station':
                return self._skip_station(stop, why, pose)
            if self._queue_kind == 'top view':
                return self._no_top_view(stop, why, pose)
            self._queue.pop(0)
            again = self._next_viewpoint(stop, planner, cur)
            if again:
                self._queue[:0] = again
            else:
                self._skip_photos(stop, why)
        self._flying = flying
        self.decide_note = note
        home = legs_facing_ahead(cur, heading, self._way_home(cur, planner), None, x)
        return skills + home + [ReturnHome()], self._flight_limits(limits), note

    @staticmethod
    def _checked_part(cur: Tuple[float, float, float], part: Sequence[Sequence[float]],
                      planner: Planner, step: float = 0.25) -> List[Tuple[float, float, float]]:
        """
        Return part with its end pulled back until its last leg passes the plan check's test.

        Cut where the way stops being seen free, the last leg is part of a leg
        the planner checked whole; checked at other points along it, it may come
        within the margin of a corner (row_middle with a 10 m depth range). Every
        leg a plan gives must pass on its own. 在确认为空的地方截断后，最后一段只是规划器
        整段检查过的一段的一部分；换了取样点再检查，可能碰到某个转角的余量（10 米量程下的
        row_middle）。计划里的每一段都必须单独通过检查。
        """
        pts = [tuple(p) for p in part]
        if not pts:
            return pts
        a = pts[-2] if len(pts) > 1 else tuple(cur[:3])
        b = pts[-1]
        length = math.dist(a, b)
        s = length
        while s > 0.1:
            p = tuple(round(a[i] + (b[i] - a[i]) * s / length, 2) for i in range(3))
            if planner.segment_free(a, p):
                return pts[:-1] + [p]
            s -= step
        return pts[:-1]

    def _out_of_margin(self, cur: Tuple[float, float, float], planner: Planner
                       ) -> List[Tuple[float, float, float]]:
        """
        Return the way out of every margin: back along the trail, or straight out.

        Back along the trail to its first point clear of every margin, if that
        way passes the plan check; a leg of it flown before may pass within the
        margin of what has been seen since, nearer than the drone is now. Or
        the shortest level move straight out (_step_out), if there is one: that
        one when the trail is longer. On close_neighbours the roof ring's back
        corner came within the margin of a bare crown seen on arrival, and the
        trail out of it led 15 m back round the roof, from where the stations
        ahead could no longer be reached; a step of a metre away from the woods
        was out. 沿来路退到第一个不在任何余量以内的点，前提是这条路通过飞行检查：早先飞过
        的一段，可能比飞机现在更靠近后来才看到的东西。或者最短的水平直线退出（_step_out），
        来路更长时取它：close_neighbours 中屋顶圈的后角到达时才看到光秃树冠、进了它的余量，
        沿来路退出要绕回屋顶另一侧 15 米，从那里前面的站点就去不了了；而离开树林一米就出来了。
        """
        way = [tuple(q) for q in back_along(self.trail, cur, planner.segment_free)]
        for k, p in enumerate(way):
            if not _in_margin(planner, p):
                way = way[:k + 1]
                break
        trail_ok = not self._way_errors(cur, way, planner.limits)
        step = self._step_out(cur, planner)
        if step is not None and (not trail_ok or _length(cur, [step]) < _length(cur, way)):
            return [step]
        return way

    def _way_errors(self, cur: Tuple[float, float, float],
                    way: Sequence[Tuple[float, float, float]], limits: Limits) -> List[str]:
        """Return why flying way from cur fails the plan check, as Mission checks it."""
        if not way:
            return []
        errors = check_plan([GoTo(*p) for p in way] + [Land()], self._flight_limits(limits),
                            self.start, initial=tuple(cur[:3]), flown=self.trail).errors
        return [e for e in errors
                if e.startswith('skill ') and int(e.split()[1]) <= len(way)]

    def _step_out(self, cur: Tuple[float, float, float], planner: Planner, step: float = 0.25,
                  directions: int = 16) -> Optional[Tuple[float, float, float]]:
        """
        Return the nearest point level with cur out of every margin, flown to straight.

        The leg must pass the plan check (from within a margin only out, never
        nearer) and its swept volume be seen free in the voxel map, as any move
        of class A. None if there is none within the widest margin and a step.
        On tree_corner the drone went round the neighbour's far side, more of it
        seen there put it within the margin, and the way back along its trail
        came nearer the neighbour's corner, seen since: every plan was refused
        and it landed. 与 cur 同高、直线飞到、不在任何余量以内的最近一点。这一段要通过飞行
        检查（在余量内只能往外），扫过的空间要在体素地图里确认为空，和 A 级的任何移动一样。
        """
        v = self.voxels
        if v is None:
            return None
        x, lim = self.explore, planner.limits
        flight = self._flight_limits(lim)
        widest = max((margin_of(z, lim) for z in lim.no_fly), default=lim.margin)
        for k in range(1, int(math.ceil((widest + step) / step)) + 1):
            d = k * step
            for i in range(directions):
                a = 2 * math.pi * i / directions
                p = (round(cur[0] + d * math.cos(a), 2), round(cur[1] + d * math.sin(a), 2),
                     round(float(cur[2]), 2))
                if (planner.free(p)
                        and v.first_blocked(cur, p, x.radius, x.half_height) is None
                        and not _leg_errors(flight, self.start, cur, p, self.trail)):
                    return p
        return None

    def _plan_start(self, pose: Sequence[float], planner: Planner
                    ) -> Tuple[float, float, float]:
        """
        Return where plans made at pose start: there, or where the way back out leaves the margin.

        Within the margin of something seen only on arrival, the drone first
        backs out along the trail (_run_queue); planned from inside the margin,
        every way anywhere is refused. In Gazebo (tree_corner), halfway to a
        station over the neighbour's eave, its roof was seen just beside and
        below: that station was rightly skipped, and with it every other
        station, every photo and the way home. 刚到达才看到、已在其余量以内时，飞机先
        沿来路退出（_run_queue）；从余量以内规划，去哪里都会被拒绝。Gazebo 的 tree_corner
        中，飞往邻居屋檐上方的站点途中，看到其屋面就在旁边稍下方：那个站点被合理地跳过，但随后
        其余站点、所有照片和回家路线也都被拒绝。
        """
        here = tuple(round(float(v), 2) for v in pose[:3])
        if not _in_margin(planner, here):
            return here
        way = self._out_of_margin(here, planner)
        return tuple(way[-1]) if way else here

    def _back_out(self, cur: Tuple[float, float, float], planner: Planner
                  ) -> List[Tuple[float, float, float]]:
        """
        Return the way back along the trail to its first point clear of every margin.

        The trail is cut back to that point: the way home must not lead into the
        margin again. 沿来路退到第一个不在任何余量以内的点；来路截到那里，回家的路线
        不能再进入余量。
        """
        way = self._out_of_margin(cur, planner)
        if way:
            end = tuple(way[-1])
            last = max((i for i, q in enumerate(self.trail) if tuple(q) == end), default=None)
            if last is None:
                # Straight out (_step_out): flown from where the drone is.
                # 直线退出：从飞机所在处飞出。
                self.trail.append(end)
            else:
                del self.trail[last + 1:]
        return [tuple(p) for p in way]

    def _route(self, planner: Planner, cur: Tuple[float, float, float],
               goal: Sequence[float], before: Optional[Sequence[float]] = None
               ) -> Optional[List[Tuple[float, float, float]]]:
        """
        Plan the way from cur to goal, changing altitude where the camera can see it.

        Above the takeoff point straight up or down: the open column is the
        only place class A changes altitude without seeing where it goes
        (docs/OBSTACLE_AVOIDANCE.md, L0). Elsewhere on a slope it sees ahead
        (explore.sloped). Of the ways that keep to this, the one costing least
        (_cost). If none can be done, the route as planned: it is flown only
        up to its first leg too steep (_legal_part), and the stop then goes
        round by the column or is skipped. explore.steep_seen_free (for
        measuring only) also takes a route as planned, however steep, if its
        swept volume is all seen free already. 起飞点上方竖直升降：那是 A 级唯一可以
        不看就升降的地方；其他地方按前方看得见的坡度升降。在符合这些的走法中取代价最小的。
        都做不到时返回原路线：只飞到第一段太陡的航段之前，这一站改为绕到竖直通道升降，或者
        跳过。steep_seen_free（只用于测量）时，扫过的空间已全部确认为空的原路线不论多陡
        也可以用。
        """
        self._still_wanted()
        goal = tuple(goal)
        planned = []
        if abs(goal[2] - cur[2]) > 0.3:
            # Straight up or down here first, where it may (_steep_ok): class A in the
            # open column; class A+D also down anywhere, and up a column it came down,
            # as far as its top. 先在这里竖直升降（允许的地方）：A 级在开阔竖直通道里；
            # A+D 级也可以在任何地方下降，或沿下降过的通道爬升，最高到通道顶部。
            alt = float(goal[2])
            if alt > cur[2] and not self._in_column(cur):
                top = self._column_top(cur) if self.has_down_camera() else None
                alt = min(alt, top) if top is not None else cur[2]
            up = (cur[0], cur[1], round(alt, 2))
            if abs(up[2] - cur[2]) > 0.3 and self._steep_ok(cur, up) \
                    and planner.segment_free(cur, up):
                rest = planner.path(up, goal)
                if rest is not None:
                    planned.append([up] + rest)
        if self.has_down_camera() and goal[2] < cur[2] - 0.3:
            # Class A+D: level to above the goal, then straight down to it.
            # A+D 级：平飞到目标上方，再直线下降。
            over = (goal[0], goal[1], cur[2])
            if planner.free(over) and planner.segment_free(over, goal):
                rest = planner.path(cur, over)
                if rest is not None:
                    planned.append(rest + [goal])
        direct = planner.path(cur, goal)
        if direct is not None:
            planned.append(direct)
        ways = [w for w in (self._sloped(cur, r, planner, before) for r in planned)
                if w is not None]
        if self.explore.steep_seen_free:
            ways += [r for r in planned if self._seen_free(cur, r)]
        if ways:
            return min(ways, key=lambda w: self._cost(cur, w))
        return planned[0] if planned else None

    def _sloped(self, cur: Sequence[float], route: Sequence[Sequence[float]], planner: Planner,
                before: Optional[Sequence[float]] = None
                ) -> Optional[List[Tuple[float, float, float]]]:
        """
        Return route with its climbs and descents as class A flies them, or None if it cannot.

        No steeper than the camera sees under (over) as it goes at this depth
        range, and each not seen free yet after a level start (explore.sloped,
        ExploreConfig.lead_in). Where there is no room for the level start,
        without it: the drone may then get only part of the way before it must
        look again, as it did before. before: the point the drone comes
        straight on to cur from. 按 A 级的方式改造航线中的升降：坡度不超过这个有效距离下
        相机边飞边看得到下方（上方）的坡度；还没确认为空的升降先平飞一段。没有平飞的余地时
        不平飞：飞机可能只飞一部分就要再看一眼，和以前一样。before：飞机直线飞到 cur 之前
        所在的点。
        """
        x, voxels = self.explore, self._update_voxels()

        def seen(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> bool:
            return voxels.first_blocked(a, b, x.radius, x.half_height) is None
        route = [tuple(p) for p in route]
        out = sloped(cur, route, planner.segment_free, self._steep_ok, x.max_slope_deg,
                     x.lead_in, seen, before)
        if out is None and x.lead_in > 0.0:
            out = sloped(cur, route, planner.segment_free, self._steep_ok, x.max_slope_deg)
        return out

    def _log_no_slope(self, cur: Sequence[float], route: Sequence[Sequence[float]],
                      planner: Planner, before: Optional[Sequence[float]]) -> None:
        """
        Log the climb or descent no slope fits, each way tried, and what stopped it.

        For finding out afterwards: in Gazebo, row_middle's far low ring was
        once skipped for this, and what stopped every way could not be told.
        As _sloped's last try (without the level start). 用于事后查明：Gazebo 中
        row_middle 远侧的低圈曾因此被跳过，而每种走法被什么挡住已无从得知。与 _sloped
        最后一次尝试相同（不加先平飞的一段）。
        """
        x = self.explore
        why: List[tuple] = []
        sloped(cur, [tuple(p) for p in route], planner.segment_free, self._steep_ok,
               x.max_slope_deg, why=why)
        if not why:
            return
        _, a, b, need = why[0]
        tried = '; '.join(
            f'{name}: ' + ((planner.why_blocked(p, q) or 'blocked') if kind == 'blocked'
                           else f'too steep from {_at(p)} to {_at(q)}')
            for name, p, q, kind in why[1:])
        self.log(f'[house] no slope from {_at(a)} to {_at(b)} '
                 f'({"down" if b[2] < a[2] else "up"} {abs(b[2] - a[2]):.1f} m, '
                 f'{need:.1f} m of run needed): {tried or "no way to try"}')

    def _came_from(self, cur: Sequence[float], flying: Sequence[Sequence[float]]
                   ) -> Optional[Tuple[float, float, float]]:
        """Return the point the drone comes to cur from: the trail, then what it is to fly."""
        for p in reversed(list(self.trail) + list(flying)):
            if math.dist(p, cur[:3]) > 0.1:
                return tuple(p)
        return None

    def _seen_free(self, cur: Sequence[float], route: Sequence[Sequence[float]]) -> bool:
        """Return whether all that flying route from cur sweeps is seen free."""
        return reach(self._update_voxels(), cur, route, self.explore)[1]

    def _cost(self, cur: Sequence[float], route: Sequence[Sequence[float]]) -> float:
        """Return what flying route from cur costs, in metres: its length, and a look if needed."""
        return _length(cur, route) + (0.0 if self._seen_free(cur, route) else LOOK_COST)

    def _by_column(self, planner: Planner, cur: Tuple[float, float, float], stop: Stop,
                   route: Sequence[Sequence[float]],
                   flying: Sequence[Tuple[float, float, float]]) -> bool:
        """
        Return whether going round by the open column costs less than route to stop.

        Outside the column a climb or descent needs a run of nearly three times
        its height (explore.sloped), and where there is no room for that run
        nearby it goes far round (in Gazebo, 26 m out and 18 m back to come
        down 6.7 m in front of a row). Flying back above the takeoff point,
        changing altitude there and flying on can cost less. Once per stop,
        lest it go back and forth. 竖直通道以外升降要近三倍于高度的水平距离，附近没有
        这段距离时就要绕远（Gazebo 中为了在联排正面下降 6.7 米，先飞出 26 米再飞回 18 米）。
        先回到起飞点上方，在那里升降再飞过去，可能更省。每个站点只这样做一次，以免来回往返。
        """
        if (stop.label in self._column_chosen or self._in_column(cur)
                or not self._climbs(cur, route) or not self._legal(cur, route)):
            return False
        home = self._way_home(cur, planner, flying)
        end = tuple(home[-1]) if home else cur
        came = tuple(home[-2]) if len(home) > 1 else cur
        rest = self._route(planner, end, stop.goal, came) if self._in_column(end) else None
        if rest is None or not self._legal(end, rest):
            return False
        # Only if it changes altitude there: from the column a row is also gone
        # round level, the long way, through space not seen. 只在竖直通道里升降时才算：
        # 从那里出发也可能在同一高度绕过整排房屋，路远，而且都是没看过的空间。
        if self._column_climb(cur, list(home) + list(rest)) <= 1.0:
            return False
        return _length(cur, home) + self._cost(end, rest) < self._cost(cur, route)

    def _column_climb(self, cur: Sequence[float], route: Sequence[Sequence[float]]) -> float:
        """Return how many metres route climbs and descends inside the open column."""
        pts = [tuple(cur[:3])] + [tuple(p) for p in route]
        return sum(abs(b[2] - a[2]) for a, b in zip(pts, pts[1:])
                   if self._in_column(a) and self._in_column(b))

    @staticmethod
    def _climbs(cur: Sequence[float], route: Optional[Sequence[Sequence[float]]]) -> bool:
        """
        Return whether route goes more than a metre up or down from cur on the way.

        Not only at its end: from one side of a row to the other at the same
        altitude it goes over the roof. 不只看终点：在联排两侧同一高度之间要越过屋顶。
        """
        return bool(route) and max(abs(p[2] - cur[2]) for p in route) > 1.0

    def _legal(self, cur: Sequence[float], route: Sequence[Sequence[float]]) -> bool:
        """Return whether route climbs and descends as class A may (see _route)."""
        self._still_wanted()
        if len(self._legal_part(cur, route)) == len(route):
            return True
        return self.explore.steep_seen_free and self._seen_free(cur, route)

    def _legal_part(self, cur: Sequence[float], route: Sequence[Sequence[float]]
                    ) -> List[Tuple[float, float, float]]:
        """Return route up to its first leg steeper than class A climbs or descends there."""
        out: List[Tuple[float, float, float]] = []
        a = tuple(cur[:3])
        for p in (tuple(q) for q in route):
            if too_steep(a, p, self.explore.max_slope_deg) and not self._steep_ok(a, p):
                break
            out.append(p)
            a = p
        return out

    def _in_column(self, p: Sequence[float]) -> bool:
        """Return whether the body at p is wholly inside the open column above the takeoff."""
        return in_column(self.world.limits, self.start, p)

    def _steep_ok(self, a: Sequence[float], b: Sequence[float]) -> bool:
        """
        Return whether the leg a -> b may climb or descend more steeply than class A's slope.

        Class A only in the open column above the takeoff point. Class A+D also
        straight down anywhere, its down camera seeing the column below (that
        what the leg sweeps is seen free is for explore.reach to say, as for
        any leg), and straight back up a column it came down, seen on the way
        down (docs/OBSTACLE_AVOIDANCE.md, section 3). A 级只在起飞点上方的开阔
        竖直通道里。A+D 级还可以在任何地方直线下降（下视相机看得到下方；扫过的空间是否
        确认为空由 explore.reach 判断，和任何航段一样），以及沿下降过的竖直通道原路直线
        爬回（下降时看到过）。
        """
        if self._in_column(a) and self._in_column(b):
            return True
        if not self.has_down_camera() or math.dist(a[:2], b[:2]) > STRAIGHT:
            return False
        if b[2] <= a[2]:
            return True
        top = self._column_top(a)
        return top is not None and b[2] <= top + 0.05

    def _column_top(self, p: Sequence[float]) -> Optional[float]:
        """
        Return the top of the column the drone came straight down to p, or None.

        From the trail and what it is about to fly. A column may have been come
        down in steps, a look between them (row_middle: 9.6 to 8.3 m, then to
        4.5 m): steps at the same place, each starting within the column so far,
        are one column. 根据飞过的路线和将要飞的路线，返回飞机直线下降到 p 所经过的竖直
        通道的顶部；没有时返回 None。分几段降下来（中间看了一眼）的算同一条通道。
        """
        pts = list(self.trail) + list(self._flying)
        columns: List[List[float]] = []          # [north, east, top, bottom]
        col: Optional[List[float]] = None
        for q, r in zip(pts, pts[1:]):
            if math.dist(q[:2], r[:2]) > STRAIGHT:
                col = None                       # moved away 离开了
                continue
            if r[2] >= q[2] - 0.05:
                continue                         # still, or up within it 原地，或在通道内上升
            if (col is not None and math.dist(q[:2], col[:2]) <= STRAIGHT
                    and col[3] - 0.05 <= q[2] <= col[2] + 0.05):
                col[3] = min(col[3], r[2])
            else:
                col = [q[0], q[1], q[2], r[2]]
                columns.append(col)
        tops = [c[2] for c in columns if math.dist(p[:2], c[:2]) <= STRAIGHT
                and c[3] - 0.05 <= p[2] <= c[2] + 0.05]
        return max(tops) if tops else None

    def _flight_limits(self, limits: Limits) -> Limits:
        """
        Return the limits a decision is checked against.

        Class A (seen_free_only) leaves out the building's unseen cells: they
        steer the planner, but whether a leg may be flown is settled by the
        voxel map, and a trail flown earlier may pass over cells still unseen
        below it. A 级不按建筑没看到的格子检查：它们只用来引导规划；一段能不能飞由体素地图
        决定，而且早先飞过的路线下方可能仍有没看到的格子。
        """
        if not self.survey.seen_free_only:
            return limits
        return dataclasses.replace(limits, no_fly=tuple(
            z for z in limits.no_fly if getattr(z, 'name', '') != UNSEEN_HOUSE))

    def _looked(self, at: Tuple[float, float, float], bearing: float) -> bool:
        """Return whether the drone has already looked from here in this direction (or DOWN)."""
        return any(math.dist(p, at) < 0.5
                   and ((b == DOWN) == (bearing == DOWN))
                   and (b == DOWN or abs((b - bearing + math.pi) % (2 * math.pi) - math.pi)
                        < math.radians(10))
                   for p, b in self._looks)

    def _look_at_block(self, voxels: VoxelMap, at: Tuple[float, float, float],
                       to: Tuple[float, float, float]) -> Optional[float]:
        """
        Return the bearing to look at what first blocks the leg at -> to, if that may help.

        Only space not seen at all, out of the frame looking along the leg, in the
        frame looking at it, and not looked at from here that way: beside the drone's
        body leaving a narrow open column, the camera looking along the way sees
        neither side within about 2 m (OBSTACLE_AVOIDANCE.md, L0). None otherwise.
        挡住这一段的如果是完全没看过的空间、不在朝这一段看的画面里、在朝它看的画面里、
        并且从这里还没朝那边看过，返回朝它看的方位；否则 None。离开窄的起飞通道时，
        朝前看看不到机体两侧约 2 米以内。
        """
        x = self.explore
        block = voxels.blocking(at, to, x.radius, x.half_height)
        if block is None or block[2]:
            return None
        _, (n, e, z), _ = block
        level = math.hypot(n - at[0], e - at[1]) + voxels.res / 2
        rise = max(abs(z - at[2] - CAMERA_ABOVE_BODY) - voxels.res / 2, 0.0)
        if level < voxels.res or math.degrees(math.atan2(rise, level)) > FRAME_VIEW_DEG:
            return None
        bearing = math.atan2(e - at[1], n - at[0])
        along = math.atan2(to[1] - at[1], to[0] - at[0])
        aside = abs((bearing - along + math.pi) % (2 * math.pi) - math.pi)
        if math.degrees(aside) < FRAME_SIDE_DEG:
            return None
        return None if self._looked(at, bearing) else bearing

    def _skip_station(self, stop: Stop, why: str, pose):
        """Give up on a survey station and choose the next one from here."""
        self.log(f'[house] skipping {stop.label}: {why}')
        self._skipped_stations.append(tuple(stop.goal))
        self._faces.pop(stop.label, None)
        self._queue = []
        # Count only the way actually gone round. 只计实际绕过的角度。
        before, a0 = self._station_from
        moved = (self._angle(pose) - a0 + math.pi) % (2 * math.pi) - math.pi
        self.progress = before + max(moved, 0.0)
        return self._survey_step(pose)

    def _next_viewpoint(self, stop: Stop, planner: Planner,
                        cur: Tuple[float, float, float]) -> List[Stop]:
        """
        Return the stops to photograph a stop's segment from instead, where one may not stand.

        Where the viewpoint now lies within a margin of something seen since the photos
        were planned, the segment is planned again, by itself, with what is known now; one
        that the new photos show in parts keeps its number. On tree_corner in Gazebo
        (20261220-005547) more of the spruce's top came into view on the way, and the
        west gutter's first 2.7 m were given up with a place 2 m higher free. Once for each
        segment: what cannot be photographed then is reported. A stop where several
        segments are photographed (stops_of) comes back as one for each, to be asked in turn.
        """
        self._still_wanted()
        if self._plan_photos is not None and len(stop.actions) > 1 and not planner.free(stop.goal):
            return [dataclasses.replace(stop, actions=(a,), label=getattr(a, 'label', stop.label))
                    for a in stop.actions]
        a = stop.actions[0] if len(stop.actions) == 1 else None
        t = self.targets.get(getattr(a, 'label', ''))
        if (self._plan_photos is None or t is None or t.label in self._replanned
                or planner.free(stop.goal)):
            return []
        skills, targets, skipped = self._plan_photos(t, cur, planner.limits)
        if not targets:
            return []
        skipped = [sk for sk in skipped if sk.gutter]       # not its way home: the queue has one
        del self.targets[t.label]
        n, names = len(targets) + len(skipped), {}
        for i, (old, new) in enumerate(
                sorted([*targets.items(), *((sk.label, sk) for sk in skipped)],
                       key=lambda p: math.dist(t.start, p[1].start)), 1):
            names[old] = t.label if n == 1 else f'{t.label}, part {i} of {n}'
            new.label, new.segment, new.segments = names[old], t.segment, t.segments
        self.targets.update({g.label: g for g in targets.values()})
        self._replanned.update(g.label for g in targets.values())
        self.skipped += skipped
        stops = [dataclasses.replace(
                     s, label=names[s.label],
                     actions=tuple(dataclasses.replace(b, label=names[b.label])
                                   for b in s.actions)) for s in stops_of(skills)]
        self.log(f'[house] {t.label}: its viewpoint is within a margin of what was seen since; '
                 + ', '.join('from N {:.1f} E {:.1f} alt {:.1f}'.format(*s.goal) for s in stops)
                 + ' instead')
        for sk in skipped:
            self.log(f'[house] skipping {sk.label}: {sk.reason}')
        return stops

    def _skip_photos(self, stop: Stop, why: str) -> None:
        """Record the photos of a stop that cannot be reached as skipped."""
        for a in stop.actions:
            t = self.targets.pop(getattr(a, 'label', ''), None)
            if t is None:
                continue
            self.skipped.append(Skipped(t.label, t.gutter, t.segment, t.start, t.end, why,
                                        t.segments, t.height))
            self.log(f'[house] skipping {t.label}: {why}')

    def _way_home(self, end: Tuple[float, float, float], planner: Planner,
                  flying: Optional[Sequence[Tuple[float, float, float]]] = None
                  ) -> List[Tuple[float, float, float]]:
        """
        Return the way from end back above the takeoff point.

        The planned way home if all of it has been seen free and it climbs and
        descends as class A may (see _route: the planner climbs straight up
        where it must go over something), otherwise (class A, seen_free_only)
        back along the trail flown. flying: the points the drone will have
        flown by end since the last decision (default: those of the skills last
        given). The trail is followed only to the first point in the open
        column above the takeoff point: the drone may have been there since, and
        gone round the house again (with a 10 m depth range a row was crossed
        both ways, and its way home went back over the roof from beside the
        takeoff point, along a leg flown at the margin and later found within
        it, the ridge measured 0.1 m higher). 规划的回家路线全部确认为空、而且按 A 级
        的方式升降时走它（规划器要越过东西时会就地竖直爬升），否则（A 级）沿飞过的路线原路
        返回，但只到第一个在起飞点上方竖直通道里的点：飞机可能后来回过那里，又绕着房屋飞了
        一圈（10 米量程下来回越过联排两次，回家的路线从起飞点旁边又越过屋顶，其中一段当初
        贴着余量飞，后来屋脊测高了 0.1 米，就进了余量）。
        """
        if not self.survey.seen_free_only:
            return route_home(planner, end, self.start) or []
        route = self._planned_home(end, planner)
        if route is not None:
            return route
        back = back_along(self.trail + list(self._flying if flying is None else flying), end,
                          planner.segment_free)
        for k, p in enumerate(back):
            if self._in_column(p):
                above = (self.start[0], self.start[1], p[2])
                back = back[:k + 1] + ([above] if math.dist(p, above) > 0.1 else [])
                break
        return self._corners_cut(end, back, planner)

    def _planned_home(self, end: Tuple[float, float, float], planner: Planner
                      ) -> Optional[List[Tuple[float, float, float]]]:
        """Return the planned way home from end if class A may fly it, else None."""
        route = route_home(planner, end, self.start)
        if route is not None and not self.explore.steep_seen_free:
            route = self._sloped(end, route, planner)
        if route is not None and self._seen_free(end, route):
            return route
        return None

    def _corners_cut(self, end: Tuple[float, float, float],
                     way: Sequence[Tuple[float, float, float]], planner: Planner
                     ) -> List[Tuple[float, float, float]]:
        """
        Return way with corners cut where the straight leg may be flown.

        Seen free, no steeper than class A flies, and clear on the planner's
        map, as any other leg. The trail of a survey that crept on, a few metres
        between looks, otherwise makes the way home long, and too many skills for
        one plan (row_end with a 10 m depth range). From each point it goes to
        the farthest one it may, found by doubling then halving the step.

        From each point, first level to above the takeoff point, if it may: the
        open column is the way down. A leg of the trail itself is flown again
        only if it passes on the latest map, as Mission checks it: by what was
        seen, not by the site prior's zones, which a placement moves (check_plan,
        flown); if not, the planned way home from there, if class A may fly it.
        On row_end at 10 m the trail went back up a slope flown from the high
        ring, now within the margin of a corner seen since; the plan check
        rejected the step and the survey ended, though the way level to the
        column was seen free and clear.
        拉直回家路线：直飞的一段像其他航段一样要确认为空、不比 A 级更陡、在规划器的地图上
        空闲。测绘时每隔几米看一眼地往前挪，飞过的路线会很长，回家的技能也会超出一次计划的
        上限（10 米量程下的 row_end）。从每个点出发直飞到能飞到的最远点，先加倍步长再折半。
        """
        pts = [tuple(end)] + [tuple(p) for p in way]
        voxels, x = self._update_voxels(), self.explore
        flight = self._flight_limits(planner.limits)       # what Mission checks against

        def ok(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> bool:
            if too_steep(a, b, x.max_slope_deg) and not self._steep_ok(a, b):
                return False
            return (planner.segment_free(a, b)
                    and voxels.first_blocked(a, b, x.radius, x.half_height) is None)

        out, i = [], 0
        while i < len(pts) - 1:
            above = (self.start[0], self.start[1], pts[i][2])
            if math.dist(pts[i], above) > 0.1 and ok(pts[i], above):
                return out + [above]
            good, step = i + 1, 2
            bad = None
            while i + step < len(pts):
                if not ok(pts[i], pts[i + step]):
                    bad = i + step
                    break
                good, step = i + step, step * 2
            if bad is None and good < len(pts) - 1:
                bad = len(pts) if ok(pts[i], pts[-1]) else len(pts) - 1
                if bad == len(pts):
                    good = len(pts) - 1
            while bad is not None and bad - good > 1:
                mid = (good + bad) // 2
                if ok(pts[i], pts[mid]):
                    good = mid
                else:
                    bad = mid
            errors = (_leg_errors(flight, self.start, pts[i], pts[i + 1], self.trail, True)
                      if good == i + 1 else [])
            if errors:
                # Flown before, within the margin of something seen since.
                # 以前飞过，但现在进了后来看到的东西的余量。
                planned = self._planned_home(pts[i], planner)
                if planned is not None:
                    return out + planned
                detour = self._rejoin(pts, i, planner)
                if detour is not None:
                    i, way = detour
                    out += way
                    continue
                # No other way: the leg as it was flown, which Mission holds to what
                # was seen since itself, not to its margin (check_plan).
                if _leg_errors(flight, self.start, pts[i], pts[i + 1], self.trail):
                    self.log(f'[house] the way home fails the check, and no other way is '
                             f'seen free: {errors[0]}')
                else:
                    self.log(f'[house] the way home keeps to the trail flown, no other way '
                             f'being seen free: {errors[0]}')
            out.append(pts[good])
            i = good
        return out

    def _rejoin(self, pts: Sequence[Tuple[float, float, float]], i: int, planner: Planner,
                tries: int = 8) -> Optional[Tuple[int, List[Tuple[float, float, float]]]]:
        """
        Return a way round from pts[i] to a later point of pts, as (its index, the way).

        The leg on from pts[i] fails the check on the latest map: something seen
        since is within its margin. The way round is planned to each later point
        in turn, from the last (above the takeoff point) back, at its own
        altitude, and taken if class A may fly it (seen free, sloped, passing the
        check). On tree_front in Gazebo the trail went down a slope that a street
        light's lamp, seen only later, put within the tree margin; the planned
        way home, level from there, was not seen free, while the way to above
        the takeoff point at the altitude the trail had left it was. With no way
        home that passes the check, every plan was refused and the drone landed
        where it was.

        Straight there first. The planner keeps up to a cell's diagonal more
        than a margin (HeightField.inflated; the check measures it, Within), so
        from a point just out of one, where a step out (_step_out) leaves the
        drone, it refuses a straight leg along the margin's edge and goes round
        further out, through space that may never have been seen. In the owner's
        scene in Gazebo the roof ring's back corner came within a margin seen
        there; the step out of it ended 0.25 m clear, the straight leg from
        there to the trail's point before the corner was seen free and passed
        the check, the planner's way round crossed a roof not looked at, and
        every plan was refused for want of a way home.
        """
        flight = self._flight_limits(planner.limits)
        for j in list(range(len(pts) - 1, i + 1, -1))[:tries]:
            planned = planner.path(pts[i], pts[j])
            if planned is not None and not self.explore.steep_seen_free:
                planned = self._sloped(pts[i], planned, planner)
            for route in ([pts[j]], planned):
                if (route is None or not self._seen_free(pts[i], route)
                        or not self._legal(pts[i], route)):
                    continue
                route = [tuple(p) for p in route]
                if not any(_leg_errors(flight, self.start, a, b, self.trail)
                           for a, b in zip([pts[i]] + route[:-1], route)):
                    return j, route
        return None

    def _in_the_way(self, here: Tuple[float, float, float], u: Tuple[float, float],
                    length: float) -> Optional[float]:
        """Return how far ahead along u the nearest depth point in the corridor is, or None."""
        pts = merge(list(self.depth.clouds)) if self.depth else None
        if pts is None:
            return None
        rel = pts - np.array(here)
        along = rel[:, 0] * u[0] + rel[:, 1] * u[1]
        side = np.abs(-rel[:, 0] * u[1] + rel[:, 1] * u[0])
        half = self.world.limits.margin + 1.0
        near = (along > 0) & (along < length) & (side < half) & (np.abs(rel[:, 2]) < half)
        return float(along[near].min()) if near.any() else None

    def _front_point(self, keep_in: float = 3.0) -> Tuple[float, float]:
        """
        Return the point of the building's front nearest the takeoff point, for the overview.

        The photo's centre line marks the home to inspect, so it must fall on the
        home in front of the takeoff point. Aiming at the centre of what discovery
        saw put it on a neighbour when more of the row showed on one side. Kept
        keep_in metres from the corners so it falls on a home, not on its edge
        (discovery measures the ends to within a couple of metres).
        照片中线标出要检查的那一户，所以必须落在起飞点正前方的那一户上。对准环视所见部分的
        中心时，若一侧看到的更多，中线会落在邻居家。离两端至少 keep_in 米，避免落在墙角上
        （环视测出的两端可能差两米）。
        """
        from .classify import front_of
        a, b = (np.array(p, float) for p in front_of(self.full_rect, self.start))
        d = b - a
        length = float(np.linalg.norm(d))
        if length < 1e-6:
            return (round(float(a[0]), 2), round(float(a[1]), 2))
        t = float((np.array(self.start, float) - a) @ d) / length
        t = min(max(t, min(keep_in, length / 2)), max(length - keep_in, length / 2))
        p = a + d * (t / length)
        return (round(float(p[0]), 2), round(float(p[1]), 2))

    def _target(self, hm: HeightMap):
        # Found, perhaps from only part of it (_after_discovery). 已经找到，可能只看到一部分。
        found = self._found(hm, self.survey.min_part_area if self.hint is not None else None)
        return found[0] if found else None

    def _update_building(self, hm: HeightMap, target) -> None:
        """
        Take up what is known of the building by now: its rectangle, what to go round, its top.

        As measured so far, until the house has been judged. From then on, where the
        model has marked it from above, the rectangle round its outline and what was
        measured of it (outline.around): a survey laid out by the part seen so far put
        its stations over the neighbour and gave them up, three flights in a row
        (tree_corner in Gazebo, 2026-12-19). What keeps the drone away from the part not
        seen yet covers both (_unknown_cells), so the outline only adds to it.
        """
        self.seen_rect = building_rectangle(hm, target)
        self._whole = self._whole_home(hm, target)
        self.full_rect = self._whole or self.seen_rect
        self.rect = self.full_rect
        if self.is_row:
            self._end_unit_from_depth(hm)
            self.rect = self._row_window(self.full_rect)
        self.building_top = target.top + hm.ground_level

    def _whole_home(self, hm: HeightMap, target) -> Optional[Rectangle]:
        """Return the rectangle round the outline marked and what was measured, if there is one."""
        if self.outline is None or self.house is None or self.is_row:
            return None
        from .outline import around
        r = around(self.outline, (np.argwhere(target.cells) + 0.5) * hm.res
                   + np.array(hm.origin, float))
        first = self.ring == 'high' and not self.stations and not self._roof_looks
        if first:
            # Progress is counted from here on: about the middle of the whole home, not
            # of the corner discovery saw.
            if r is not None:
                self.anchor = r.center
            self.log('[house] the survey goes round '
                     + ('what was measured: the outline from above is not of it, or not whole'
                        if r is None else
                        f'the outline from above: {_long_axis(r).length:.1f} x '
                        f'{_long_axis(r).width:.1f} m about N {r.center[0]:.1f} '
                        f'E {r.center[1]:.1f}'))
        return r

    def _marked_others(self, hm: HeightMap, res: float = 0.5) -> Tuple[HeightField, ...]:
        """
        Return the other buildings the model marked from above, as tall as any may stand.

        For choosing where to stand only (_next_station): a station over a neighbour not
        measured yet would be given up on the way there. With outline.OFF more margin
        than a building's, what such an outline may lie off: a station moved to the very
        edge of the margin was given up too (tree_corner offline). What the drone keeps
        away from stays what is measured and what was not seen.
        """
        if self.outline is None or not self.outline.whole:
            return ()
        top = self._tallest(hm)
        key = (id(self.outline), hm.origin, round(top, 2))
        if self._others_cache is None or self._others_cache[0] != key:
            from .outline import beyond, OFF
            cells = {}
            for shape in self.outline.beside('others'):
                lo = np.floor((shape.min(axis=0) - hm.origin) / res).astype(int)
                hi = np.ceil((shape.max(axis=0) - hm.origin) / res).astype(int)
                ij = np.array([(i, j) for i in range(lo[0], hi[0]) for j in range(lo[1], hi[1])])
                if len(ij):
                    at = np.array(hm.origin, float) + (ij + 0.5) * res
                    cells.update({(int(i), int(j)): top for i, j in ij[beyond(at, shape) <= 0.0]})
            zone = HeightField(hm.origin, res, cells, MARKED_OTHERS,
                               self.world.limits.margin + OFF)
            self._others_cache = (key, (zone,) if cells else ())
        return self._others_cache[1]

    def _row_window(self, r: Rectangle, around_unit: float = 2.0) -> Rectangle:
        """
        Return the part of a townhouse row to survey, as a rectangle.

        The target unit and around_unit metres either side when the photo told
        where it is; otherwise row_window either side of the takeoff point.
        已知户界时取该户两侧各外扩 around_unit 米；否则取起飞点两侧各 row_window 米。
        """
        # The row's long axis is the rectangle's longer side. 长轴是矩形的长边。
        if r.width > r.length:
            r = Rectangle(r.center, r.width, r.length, (r.bearing_deg + 90) % 360)
        unit = self._unit_range(r)
        if unit is not None:
            lo, hi = unit[0] - around_unit, unit[1] + around_unit
        else:
            u0, _ = r.to_uv(self.start)
            lo, hi = u0 - self.survey.row_window, u0 + self.survey.row_window
        lo = max(-r.length / 2, lo)
        hi = min(r.length / 2, hi)
        if hi - lo >= r.length - 1e-6:
            return r
        c = r.to_ne((lo + hi) / 2, 0.0)
        return Rectangle(c, hi - lo, r.width, r.bearing_deg)

    def on_photo(self, label: str, path: str, pose: Sequence[float]) -> None:
        if label == OVERVIEW:              # for judging the house, not a gutter photo
            self.overview = (path, pose)
            return
        if label in (OVERVIEW_LEFT, OVERVIEW_RIGHT):
            self.overview_sides[label] = (path, pose)
            return
        if label.startswith(TOP_VIEW):     # for the model to mark the target (_top_view)
            # Straight down, the roll the gimbal reports says nothing: at that pitch
            # roll and heading are one turn, and the reading was -80 and +59 deg in
            # one flight (20261218-200353). The gimbal holds the camera level and
            # turns it with the body, so the picture's top faces the heading.
            import time
            shot = tuple(pose[:7]) + (0.0,) if len(pose) >= 8 else tuple(pose)
            self._top_photo = (path, shot, time.time())
            return
        if label.startswith(LOOK_AT):      # for the model to say what it is (_look)
            self._look_photo = (path, tuple(pose))
            return
        super().on_photo(label, path, pose)

    def _refuse(self, why: str):
        """Insert nothing: the plan goes on with its checked way home, nothing inspected."""
        self.refusal = why
        self.decide_note = f'not inspecting: {why}'
        self.log(f'[house] {self.decide_note}; flying home')
        return None, None, self.decide_note

    def _classify(self) -> Optional[str]:
        """
        Judge the house from the overview photo; return why not to inspect it, if so.

        Fails closed. Without knowing the kind of house (and, in a townhouse row,
        where the home to inspect begins and ends) the drone would inspect the
        neighbours' gutters: a row taken for one long house, or a guessed
        stretch of it. Then it flies home without inspecting anything.
        An answer the model gives with low confidence is still used: a plain
        house (in Gazebo, a gable end without doors or windows) was judged
        right but with low confidence, and so not inspected. The report says
        how sure the judgement was (run_task.understood_with_house); in a row
        the close-ups still check where the home ends.
        不确定时不检查：不知道房屋类型、或联排中目标户的户界时，可能把联排当成一栋长房子，
        或按猜测的范围检查到邻居家的水槽。这时直接返航，什么都不检查。模型把握不大的
        回答仍然采用：Gazebo 中没有门窗的山墙被判断对了，但把握不大，于是没有检查。
        报告里写明判断的把握；联排中近照照样核对户界。
        """
        from .classify import front_of
        if self.overview is None or self.full_rect is None:
            return 'no photo of the house to judge it from'
        path, pose = self.overview
        photos = [self.overview_sides[k] for k in (OVERVIEW_LEFT,) if k in self.overview_sides]
        aim = len(photos)
        photos.append((path, pose))
        photos += [self.overview_sides[k] for k in (OVERVIEW_RIGHT,) if k in self.overview_sides]
        front = self._wall_line(front_of(self.full_rect, self.start))
        # Draw the ruler 1.5 m below the camera: across the front, a little below
        # the middle of the picture, numbers in view. (At 2.5 m above the ground,
        # seen from 6 m and 10 m away, it fell off the bottom of the picture.)
        # 刻度尺画在相机下方 1.5 米：横穿房屋正面、位于画面中部偏下，数字可见。
        height = pose[2] + 0.26 - 1.5
        try:
            c = self.classifier.classify_house(photos, aim, front, height, self.out_dir)
        except Exception as e:   # noqa: B902 - network, model, image: fly home
            return f'could not judge what kind of house this is ({e})'
        said = self.world.house_kind
        if said is not None and c.kind in ('detached', 'townhouse_row') and c.kind != said:
            # The owner knows: in close_neighbours a gable end between neighbours 3 m
            # off both sides, its gaps out of sight from in front, was judged a middle
            # unit of a row. A row's unit is still read off the photo. 业主清楚：
            # close_neighbours 中两侧 3 米外就是邻居的山墙，从正面看不到缝隙，被判成联排
            # 中间户。联排的户界仍从照片读出。
            self.log(f'[house] the owner says {said}; the photo was judged {c.kind}: '
                     f'inspecting it as the owner says')
            c = dataclasses.replace(c, kind=said, source='site')
        self.house = c
        self.log(f'[house] {c.describe()}: {c.notes}')
        if c.kind == 'not_a_house':
            return 'the nearest building does not look like a house'
        if c.confidence == 'low':
            self.log('[house] judged with low confidence: inspecting it as judged; '
                     'the report says so')
        self.is_row = c.kind == 'townhouse_row'
        if not self.is_row:
            return None
        if c.unit is None:
            return 'could not tell where the home to inspect begins and ends in the row'
        hm = self._heightmap()
        if hm is not None:
            self._end_unit_from_depth(hm)
        # The home read off the ruler must be the one the drone looked at.
        # 从刻度尺上读出的那一户必须是无人机正对的那一户。
        r = _long_axis(self.full_rect)
        lo, hi = self._unit_range(r)
        u = r.to_uv(self.look)[0] if self.look is not None else (lo + hi) / 2
        if not lo - 0.3 <= u <= hi + 0.3:
            return (f'the home read from the photo ({lo:+.1f}..{hi:+.1f} m along the row) is '
                    f'not the one the drone looked at ({u:+.1f} m)')
        return None

    def _wall_line(self, front):
        """
        Move the front line from the roof's outer edge back onto the wall.

        Unit boundaries (colour changes, downspouts) are on the wall, which sits
        behind the overhang and gutter; a ruler drawn on the outer edge reads
        them off by up to a metre when seen at an angle (parallax).
        户界（墙面颜色变化、落水管）在墙上，比屋檐外沿靠里；刻度尺画在外沿时，
        斜着看会因视差偏差一米左右。所以把刻度尺平移到墙面上。
        """
        if not self.depth or not self.depth.clouds:
            return front
        a, b = np.array(front[0], float), np.array(front[1], float)
        d = b - a
        length = float(np.linalg.norm(d))
        if length < 1e-6:
            return front
        d /= length
        inward = np.array([-d[1], d[0]])
        if (np.array(self.full_rect.center) - a) @ inward < 0:
            inward = -inward
        pts = np.vstack(self.depth.clouds)
        g = self._ground_level()
        low = pts[(pts[:, 2] - g > 0.8) & (pts[:, 2] - g < 2.5)]
        if not len(low):
            return front
        rel = low[:, :2] - a
        along = rel @ d
        depth_in = rel @ inward
        near = (along > 0) & (along < length) & (depth_in > -0.5) & (depth_in < 3.0)
        if near.sum() < 50:
            return front
        inset = float(np.clip(np.percentile(depth_in[near], 10), 0.0, 1.5))
        return (tuple(a + inward * inset), tuple(b + inward * inset))

    def _ground_level(self) -> float:
        """Ground level in the vehicle's altitude frame (from the latest height map)."""
        hm = self._heightmap()
        return hm.ground_level if hm is not None else 0.0

    def _unit_range(self, r: Rectangle) -> Optional[Tuple[float, float]]:
        """
        Return the target unit's extent along r's long axis, if known.

        An end within a metre of the row's end is the row's end (with its roof
        overhang), not a party wall. 离整排末端不到 1 米的一端就是整排的尽头（含挑出的屋檐）。
        """
        if self.house is None or self.house.unit is None:
            return None
        u0, _ = r.to_uv(self.house.unit[0])
        u1, _ = r.to_uv(self.house.unit[1])
        lo, hi = min(u0, u1), max(u0, u1)
        # An end unit: its outer end (the one nearer a row end) is the row's end,
        # however far off the reading is. Ruler and measured outline each err by a
        # metre or two (pose, drift); a 3 m limit once left an end unit's gable,
        # gutter and all, outside the survey. 端户：靠近整排末端的那一端就是整排的末端，
        # 不论读数差多少。刻度尺和实测轮廓各有一两米误差，曾因 3 米的限制把端户的山墙
        # 连同水槽一起排除在扫描范围外。
        if self.house.end_unit:
            if lo + r.length / 2 <= r.length / 2 - hi:
                lo = -r.length / 2
            else:
                hi = r.length / 2
            return lo, hi
        if lo + r.length / 2 < 1.0:
            lo = -r.length / 2
        if r.length / 2 - hi < 1.0:
            hi = r.length / 2
        return lo, hi

    def _row_ends_seen(self, hm: HeightMap, r: Rectangle) -> Tuple[bool, bool]:
        """
        Return whether depth shows the row ending at each end of r along u (-u, +u).

        r: the row's outline as seen, u along the row.
        Seen ending: over end_seen_share of the strip just past that end, across
        the row, nothing was seen standing end_clear above the ground, and either
        the ground was seen or rays crossed lower than that. (A ray under
        something seen standing, as through a gateway, does not count.)
        深度是否看到整排在轮廓两端（-u、+u）结束：轮廓外那条地带横穿整排的部分里，至少
        end_seen_share 的格子没看到高于离地 end_clear 米的东西，并且看到了地面或有射线
        低于这个高度穿过（从看到的东西下面穿过的射线不算，比如过街门洞）。
        """
        s = self.survey
        self._update_free_space()
        g = hm.ground_level
        rows, cols = hm.top.shape
        across = np.arange(-r.width / 2 + 0.5, r.width / 2 - 0.5 + 1e-6, 0.5)
        past = np.arange(s.end_strip[0], s.end_strip[1] + 1e-6, 0.5)
        seen = []
        for side in (-1, 1):
            low = []
            for d in past:
                for v in across:
                    n, e = r.to_ne(side * (r.length / 2 + d), v)
                    i, j = hm.cell(n, e)
                    if 0 <= i < rows and 0 <= j < cols and np.isfinite(hm.top[i, j]):
                        top = float(hm.top[i, j])
                    else:
                        top = self.free.ceiling_at(n, e)
                    low.append(top - g < s.end_clear)
            seen.append(bool(low) and float(np.mean(low)) >= s.end_seen_share)
        return seen[0], seen[1]

    def _end_unit_from_depth(self, hm: HeightMap) -> None:
        """
        Take the target for an end unit if depth shows the row ending just past it.

        The photo's judgement of middle or end gives way to what depth measured;
        the report says so. 照片判断的中间户/端户让位于深度测量的结果，报告中写明。
        """
        c = self.house
        if c is None or c.unit is None or c.end_unit or self.full_rect is None:
            return
        # Along the row as the photo was read: the unit's ends lie on the ruler, along
        # the front. The part seen at first may be deeper than it is wide, its longer
        # side across the row (row_end at 10 m in Gazebo: 6.6 m deep, 5.8 m wide).
        # 沿照片读数的方向：户界在沿房屋正面的刻度尺上。刚看到的部分可能进深比宽度大，
        # 长边横穿联排（Gazebo 中 10 米的 row_end：进深 6.6 米，宽 5.8 米）。
        r = _along(self.full_rect, *c.unit)
        lo, hi = sorted(r.to_uv(p)[0] for p in c.unit)
        ends = self._row_ends_seen(hm, r)
        for seen, gap, bearing in ((ends[0], lo + r.length / 2, r.bearing_deg + 180),
                                   (ends[1], r.length / 2 - hi, r.bearing_deg)):
            if seen and gap <= self.survey.end_unit_gap:
                why = (f'depth shows the row ending {max(gap, 0.0):.1f} m past it, at its '
                       f'{compass(bearing)} end')
                self.house = dataclasses.replace(
                    c, end_unit=True,
                    notes=f'{c.notes} Judged a middle unit from the photo, but {why}.')
                self.log(f'[house] an end unit after all: {why}')
                return

    def _unit_rect(self) -> Optional[Rectangle]:
        r = self.full_rect
        if r is None:
            return None
        if r.width > r.length:
            r = Rectangle(r.center, r.width, r.length, (r.bearing_deg + 90) % 360)
        unit = self._unit_range(r)
        if unit is None:
            return None
        lo, hi = max(-r.length / 2, unit[0]), min(r.length / 2, unit[1])
        return Rectangle(r.to_ne((lo + hi) / 2, 0.0), hi - lo, r.width, r.bearing_deg)

    def _limits(self, zones) -> Limits:
        lim = self.world.limits
        return dataclasses.replace(lim, max_skills=max(lim.max_skills, 200),
                                   no_fly=tuple(zones) + self._prior_zones())

    def _prior_zones(self) -> tuple:
        """
        Return the site prior's no-fly zones where it now lies, the house left out.

        With the zones of what was seen, from the survey on, once the prior is placed
        by what was measured (_place_prior). Discovery flies by no zones: it moves only
        where the voxel map has seen the way free and nothing stands ahead (_advance),
        in and near the open column, and has no way out of a margin. Unplaced, the
        prior's margins grow by all of its position error, 2.5 m: in tree_front_prior
        they reached the takeoff point (a crown and a lamp 5.1 m off), and the overview
        photo, 3 m on, was refused (offline). The house is the prior's building
        overlapping the outline measured (prior.target_mask).
        """
        p = self.prior
        if p is None or not p.has_heights or not self.placement.support:
            return ()
        hm = self._prior_seen
        each = tuple(sorted((k, v.shift, v.error) for k, v in self._prior_each.items()))
        key = (self.placement, self.seen_rect, self.full_rect, id(hm), each)
        if self._prior_cache is None or self._prior_cache[0] != key:
            target = self._prior_target()
            seen = measured_as_given(p, self.placement, hm) if hm is not None else None
            lim = self.world.limits
            self._prior_cache = (key, prior_zones(
                p, self.placement, target, lim.margin, lim.tree_margin, seen,
                self._prior_labels[0], self._prior_each, (self.start, lim.column_radius)))
        return self._prior_cache[1]

    def _prior_target(self) -> np.ndarray:
        """
        Return the prior's cells of the house to inspect, where the prior now lies.

        By the house as measured: they are no no-fly zone, so the model's outline has no
        say in which they are.
        """
        near = self.hint.approx_center if self.hint is not None else self.start
        return target_mask(self.prior, self.world.limits.lot, near, self.placement.shift,
                           around=self.seen_rect if self.seen_rect is not None
                           else self.full_rect)

    def _prior_on(self, hm: HeightMap
                  ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], float]:
        """
        Return, on hm's grid, the placed site prior's house and the rest, and its error.

        How high the prior has the house, and what is not a building, above hm's ground
        (nan where it has none); (None, None, 0) with no prior placed. Where an eave's
        roof was not seen, its gutter may go on along the prior's house at its height,
        and under what of the rest stands over it (heightmap.runs_on).
        """
        p = self.prior
        if p is None or not p.has_heights or not self.placement.support:
            return None, None, 0.0
        rows, cols = hm.top.shape
        n = hm.origin[0] + (np.arange(rows) + 0.5) * hm.res
        e = hm.origin[1] + (np.arange(cols) + 0.5) * hm.res
        nn, ee = np.meshgrid(n, e, indexing='ij')
        house = np.where(self._prior_target(), np.asarray(p.buildings, dtype=float), np.nan)
        return (heights_at(p, self.placement, house, nn, ee) - hm.ground_level,
                heights_at(p, self.placement, np.asarray(p.other, dtype=float), nn, ee)
                - hm.ground_level, self.placement.error)

    def _agreed_buildings(self, hm: HeightMap, candidate: np.ndarray,
                          neighbours: Sequence[np.ndarray] = ()) -> np.ndarray:
        """
        Return the cells of candidate the placed site prior and the scans agree are buildings.

        Without it, a piece of close_neighbours' own roof near its back end, seen from
        the side, was taken for a crown, filled out to its top 1 m above the roof, and
        its 3 m margin closed the trail home along the west eave (offline,
        close_neighbours_prior): the drone held for the pilot. Piece by piece
        (prior.agreed_pieces). None while a prior is not placed. With no prior's
        buildings (no prior, or the weather only), neighbours (_neighbours) stand in
        for them (measured_pieces): what the model has said is a building and lies on
        one of them as a whole.
        """
        out = np.zeros(hm.top.shape, dtype=bool)
        ij = np.argwhere(candidate & np.isfinite(hm.top))
        if not len(ij):
            return out
        n, e = hm.origin[0] + (ij[:, 0] + 0.5) * hm.res, hm.origin[1] + (ij[:, 1] + 0.5) * hm.res
        h = hm.top[ij[:, 0], ij[:, 1]] + hm.ground_level
        ok = self._agreement(hm, ij, h, self._said(n, e, h, hm.res), neighbours)
        if ok is not None:
            out[ij[ok, 0], ij[ok, 1]] = True
        return out

    def _agreement(self, hm: HeightMap, ij: np.ndarray, h: np.ndarray,
                   confirmed: Optional[np.ndarray], neighbours: Sequence[np.ndarray]
                   ) -> Optional[np.ndarray]:
        """
        Return which cells (ij on hm's grid, heights h) are buildings, piece by piece.

        By the placed site prior (prior.agreed_pieces); with no prior's buildings, by
        the neighbours the scans measured (measured_pieces), and then only for what the
        model confirmed. None while a prior is not placed. confirmed: the cells the
        model has said are a building's (_said).
        """
        p = self.prior
        if p is not None and p.has_heights:
            if not self.placement.support:
                return None
            return agreed_pieces(p, self.placement, ij, hm.origin, hm.res, h,
                                 confirmed=confirmed)
        return measured_pieces(hm, neighbours, ij, h, confirmed)

    def _neighbours(self, pieces: Sequence[np.ndarray], hm: HeightMap,
                    gap: float = 1.0) -> List[np.ndarray]:
        """
        Return the buildings among pieces (their cells) that are not the house to inspect.

        Those whose every cell lies more than gap outside the house's outline as
        measured so far (_off_the_house; the gap as _seen_in_flight keeps it): the
        house's own crowns, by which the photos are flown, are told by the frozen rules
        alone. None before the house has been found.
        """
        if self.full_rect is None:
            return []
        out = []
        for cells in pieces:
            idx = np.argwhere(cells)
            if all(self._off_the_house((hm.origin[0] + (i + 0.5) * hm.res,
                                        hm.origin[1] + (j + 0.5) * hm.res), gap)
                   for i, j in idx):
                out.append(cells)
        return out

    def _said(self, n: np.ndarray, e: np.ndarray, h: np.ndarray, res: float,
              building: bool = True) -> Optional[np.ndarray]:
        """
        Return which cells (centres n, e, tops h) are cells looked at (_look), still.

        Within res of one across, and within look_same of its top as photographed:
        what has been measured over it since was not shown to the model. building:
        only those the model said are part of a building. None if there are none of
        those. Heights above the takeoff point's ground.
        """
        mine = [cells for cells, yes in self._looked_at if yes or not building]
        if not mine:
            return None
        p = np.vstack(mine)
        q = np.column_stack([np.asarray(n, float).reshape(-1), np.asarray(e, float).reshape(-1),
                             np.asarray(h, float).reshape(-1)])
        out = np.zeros(len(q), dtype=bool)
        for k in range(0, len(q), 1000):
            d = np.linalg.norm(q[k:k + 1000, None, :2] - p[None, :, :2], axis=2)
            same = np.abs(q[k:k + 1000, None, 2] - p[None, :, 2]) <= self.survey.look_same + 1e-9
            out[k:k + 1000] = ((d <= res + 1e-9) & same).any(axis=1)
        return out

    def _look_candidates(self, hm: HeightMap) -> List[np.ndarray]:
        """
        Return the pieces worth a look (_look), each as its cells (north, east, height).

        A piece of what was seen that its roofs do not tell as a building
        (_roofs_seen) and the placed site prior would take for its building as a whole
        if it held positive support, but does not (prior.agreed_pieces), not half looked
        at already; with no prior, that a neighbour the scans measured would
        (measured_pieces). Pieces within look_join of each other are one look, if they
        hold look_least or more together: one photo, one answer for all of them. Heights
        are above the takeoff point's ground.
        """
        p, s = self.prior, self.survey
        if p is not None and p.has_heights and not self.placement.support:
            return []
        seen, pieces, _ = self._buildings_seen(hm)
        neighbours = [] if p is not None and p.has_heights else self._neighbours(pieces, hm)
        if (p is None or not p.has_heights) and not neighbours:
            return []
        built = np.any(pieces, axis=0) if pieces else np.zeros(hm.top.shape, dtype=bool)
        ij = np.argwhere(seen & ~built & np.isfinite(hm.top))
        if not len(ij):
            return []
        h = hm.top[ij[:, 0], ij[:, 1]] + hm.ground_level
        n, e = hm.origin[0] + (ij[:, 0] + 0.5) * hm.res, hm.origin[1] + (ij[:, 1] + 0.5) * hm.res
        could = self._agreement(hm, ij, h, np.ones(len(ij), dtype=bool), neighbours)
        want = could & ~self._agreement(hm, ij, h, self._said(n, e, h, hm.res), neighbours)
        if not want.any():
            return []
        grid = np.zeros(hm.top.shape, dtype=bool)
        grid[ij[want, 0], ij[want, 1]] = True
        labels, count = _label(grid)
        lab = labels[ij[:, 0], ij[:, 1]]
        looked = self._said(n, e, h, hm.res, building=False)
        pieces = []
        for k in range(1, count + 1):
            mine = lab == k
            if not mine.any() or (looked is not None
                                  and 2 * looked[mine].sum() >= mine.sum()):
                continue
            pieces.append(np.column_stack([n[mine], e[mine], h[mine]]))
        # Pieces within look_join of each other, one look.
        group = list(range(len(pieces)))

        def root(k: int) -> int:
            while group[k] != k:
                group[k] = group[group[k]]
                k = group[k]
            return k
        for a in range(len(pieces)):
            for b in range(a + 1, len(pieces)):
                d = np.linalg.norm(pieces[a][:, None, :2] - pieces[b][None, :, :2], axis=2)
                if d.min() <= s.look_join + 1e-9:
                    group[root(a)] = root(b)
        out = []
        for g in sorted({root(k) for k in range(len(pieces))}):
            cells = np.vstack([q for k, q in enumerate(pieces) if root(k) == g])
            if len(cells) * hm.res ** 2 >= s.look_least - 1e-9:
                out.append(cells)
        return out

    @staticmethod
    def _sight(hm: HeightMap, eye: Sequence[float], piece: np.ndarray, clear: float = 0.3,
               near: float = 0.6) -> np.ndarray:
        """
        Return which of the piece's cells are in sight from eye (north, east, height).

        In sight: nothing measured stands more than clear above the straight line from
        eye to the cell's top, but within near of the cell (a crown or a roof hides its
        own cells behind the first). Heights above the takeoff point's ground.
        """
        top = hm.top + hm.ground_level
        rows, cols = top.shape
        step = hm.res / 2
        out = np.ones(len(piece), dtype=bool)
        for m, (n, e, h) in enumerate(piece):
            dist = math.hypot(n - eye[0], e - eye[1])
            k = int(max(0.0, dist - near) / step)
            if k > 0:
                t = np.arange(1, k + 1) * step / dist
                i = np.floor((eye[0] + t * (n - eye[0]) - hm.origin[0]) / hm.res).astype(int)
                j = np.floor((eye[1] + t * (e - eye[1]) - hm.origin[1]) / hm.res).astype(int)
                ok = (i >= 0) & (i < rows) & (j >= 0) & (j < cols)
                above = np.full(k, -np.inf)
                above[ok] = np.nan_to_num(top[i[ok], j[ok]], nan=-np.inf)
                out[m] = not np.any(above > eye[2] + t * (h - eye[2]) + clear)
        return out

    def _look(self, label: str, pose) -> Optional[tuple]:
        """
        Before deciding, photograph a piece worth a look and ask what it is; None if none.

        The frozen rules take a neighbour's wall, seen from the side with none of its
        roof, for a crown (SurveyConfig.look_range). The site prior's agreement wants
        positive support before it makes it a building, and a wall gives none it can
        measure: only roof cells where the prior has its roof count, and a crown by a
        wall stands where its edges are (prior.agreed_pieces). With no prior, a
        neighbour the scans told by its roofs stands in for it, and only the model's
        word supports (measured_pieces). A model looking at it can tell. While
        surveying, the drone turns to the nearest piece worth a look
        (_look_candidates) within look_range, the line to half of it clear (_sight), and
        as much of it as a look needs (_look_need) in sight and in the photo as planned
        (what _what_it_is will ask about), points the gimbal camera at it and takes a
        photo; the decision asked comes after the answer (WHAT_IT_IS, _what_it_is).
        Nothing moves but the heading and the gimbal, and the plan's rest, checked
        already, is kept meanwhile: the skills end without a way home and with no new
        limits (Mission.decide_done).
        """
        s = self.survey
        if label == CONTINUE and self._queue_kind != 'station':
            return None              # the photos fly by the limits they were planned on
        if len(self.looks) >= s.look_max or not self.has_gimbal() \
                or not hasattr(self.classifier, 'what_is_it'):
            return None
        hm = self._heightmap()
        if hm is None:
            return None
        self._place_prior(hm)
        from .classify import in_photo
        eye = (float(pose[0]), float(pose[1]), float(pose[2]))
        best = None
        for piece in self._look_candidates(hm):
            d = float(np.min(np.hypot(piece[:, 0] - eye[0], piece[:, 1] - eye[1])))
            if d > s.look_range or (best is not None and d >= best[0]):
                continue
            sight = self._sight(hm, eye, piece)
            if 2 * int(sight.sum()) < len(piece):
                continue
            # What the photo will show (_what_it_is), taken as planned: worth a look only
            # if it holds enough. 20261213-225523 photographed 0.56 m^2 half hidden.
            pitch, heading = self._aim(eye, piece)
            planned = (*eye, heading, 0.0, 0.0, math.radians(pitch), 0.0)
            shown = (sight & in_photo(piece, planned)).sum() * hm.res ** 2
            if shown >= self._look_need(eye, piece) - 1e-9:
                best = (d, piece, sight, pitch)
        if best is None:
            return None
        d, piece, sight, pitch = best
        c = piece.mean(axis=0)
        area = len(piece) * hm.res ** 2
        self._look_points = (piece, area, sight)
        self._look_photo, self._after_look = None, label
        cur = tuple(round(v, 2) for v in eye)
        note = (f'photographing what was taken for a crown, {area:.1f} m^2 '
                f'{d:.1f} m off, to ask what it is')
        self.decide_note = note
        self.log(f'[house] {note}')
        return ([GoTo(*cur, look_at=(round(float(c[0]), 2), round(float(c[1]), 2))),
                 TakePhoto(f'{LOOK_AT} {len(self.looks) + 1}', gimbal_pitch=round(pitch, 1),
                           steady=True),
                 Decide(WHAT_IT_IS)], None, note)

    def _look_need(self, eye: Sequence[float], piece: np.ndarray) -> float:
        """
        Return how much of a piece (m^2) a photo from eye must show for a look.

        As much as is as large in the picture as look_area at look_range: less nearer,
        as the square of the distance to the piece's middle, but no less than
        look_least, and no more than look_area.
        """
        s = self.survey
        d = math.dist(tuple(float(v) for v in eye[:3]), tuple(piece.mean(axis=0)))
        return max(s.look_least, s.look_area * min(1.0, (d / s.look_range) ** 2))

    @staticmethod
    def _aim(eye: Sequence[float], piece: np.ndarray) -> Tuple[float, float]:
        """Return the gimbal's pitch (deg) and the heading (rad) that face a piece's middle."""
        c = piece.mean(axis=0)
        level = math.hypot(c[0] - eye[0], c[1] - eye[1])
        pitch = max(-90.0, min(0.0, -math.degrees(math.atan2(eye[2] - c[2], level))))
        return pitch, math.atan2(c[1] - eye[1], c[0] - eye[0])

    def _what_it_is(self) -> None:
        """
        Ask the model what the piece just photographed is (_look), and keep the answer.

        The model is shown, and answers for, only the cells in the photo's picture
        (classify.in_photo) and in sight from where it was taken (_sight): what the
        dots mark. It is asked if those hold what a look needs (_look_need); a piece
        near and spread wide may not fit in the picture whole. Only building,
        said with medium or high confidence, is positive support for the site prior's
        agreement (prior.agreed_pieces), or with no prior a neighbour's the scans
        measured (measured_pieces), and only for the cells shown; anything else,
        a failure included, leaves them as they were. The cells not shown are looked
        at, not confirmed: a piece joined to the rest from 2 m away but outside the
        picture, a tree by the wall perhaps, still needs support of its own. Each look
        is saved in looks.json, for the evaluator to check against the truth
        (sim/evaluate.py).
        """
        from .classify import in_photo
        looking, photo = self._look_points, self._look_photo
        self._look_points = self._look_photo = None
        if looking is None:
            return
        piece, area, sight = looking
        k = len(self.looks) + 1
        kind, confidence, notes = 'not asked', '', 'no photo came'
        shown = np.zeros(len(piece), dtype=bool)
        share = 0.0
        if photo is not None:
            shown = sight & in_photo(piece, photo[1])
            share = float(shown.mean())
            if shown.sum() * area / len(piece) < self._look_need(photo[1][:3], piece) - 1e-9:
                shown[:] = False
                notes = 'too little of it in the photo and in sight'
            else:
                out = os.path.join(self.out_dir, f'look_{k:02d}_outlined.jpg')
                try:
                    a = self.classifier.what_is_it(photo, piece[shown], out)
                    kind, confidence, notes = a.kind, a.confidence, a.notes
                except Exception as e:   # noqa: B902 - network, model, image: left as it was
                    kind, notes = 'error', str(e)
        building = kind == 'building' and confidence in ('medium', 'high')
        if shown.any():
            self._looked_at.append((piece[shown].copy(), building))
        if not shown.all():
            self._looked_at.append((piece[~shown].copy(), False))
        c = piece.mean(axis=0)
        asked = piece[shown] if shown.any() else piece
        self.looks.append({
            'label': f'{LOOK_AT} {k}', 'photo': os.path.basename(photo[0]) if photo else None,
            'at': [round(float(c[0]), 2), round(float(c[1]), 2)],
            'area': round(area, 2), 'shown': round(share, 2),
            'kind': kind, 'confidence': confidence, 'notes': notes, 'building': building,
            'points': [[round(float(v), 2) for v in q] for q in asked]})
        part = '' if share >= 1.0 else f' ({share:.0%} of it shown)'
        self.log(f'[house] look {k} at N {c[0]:.1f} E {c[1]:.1f}{part}: {kind}'
                 + (f' ({confidence})' if confidence else '') + f': {notes}'
                 + ('; a building where it lies on one as a whole' if building else
                    '; it stays as it was'))
        with open(os.path.join(self.out_dir, 'looks.json'), 'w', encoding='utf-8') as f:
            json.dump(self.looks, f, indent=1)

    def _place_prior(self, hm: Optional[HeightMap]) -> None:
        """
        Place the site prior by the scans, when there are new ones (prior.place).

        Each time afresh, from where it was given, by all the scans: narrowing only
        what an earlier placement found kept a first one, made from the look round
        alone, 0.58 m off in Gazebo (tree_front_prior), where more scans placed it
        0.2 m off. The scans as they are, not lined up (_lined_up): lining 14 of them up
        at every decision took seconds of the node's time in Gazebo, its vehicle status
        went 2 s stale, and it landed.
        """
        p = self.prior
        if p is None or not p.has_heights or hm is None or not self.depth:
            return
        clouds = list(self.depth.clouds)
        if len(clouds) == self._placed_for:
            return
        self._placed_for = len(clouds)
        pts = merge(clouds)
        new = place(p, pts, unplaced(p))
        if not new.support:
            return
        moved = (new.shift, new.error) != (self.placement.shift, self.placement.error)
        self.placement = new
        if moved:
            self.log(f'[house] site prior placed by what was measured: {new.describe()}')
        # Each building by itself too, the house to inspect left out (prior.place_each).
        labels, count = self._prior_labels
        skip = set(np.unique(labels[self._prior_target()]).tolist()) - {0}
        each = place_each(p, pts, new, labels, count, skip)
        if {k: (v.shift, v.error) for k, v in each.items()} != {
                k: (v.shift, v.error) for k, v in self._prior_each.items()} and each:
            self.log('[house] site prior buildings placed each by itself: ' + '; '.join(
                f'{v.shift[0]:+.2f} m north, {v.shift[1]:+.2f} m east within {v.error:g} m'
                for _, v in sorted(each.items())))
        self._prior_each = each

    def _survey_limits(self, hm: HeightMap) -> Limits:
        """
        Everything seen, plus the unseen parts of the building as tall as allowed.

        Seen in the scans (_seen_zones) or only in flight (_seen_in_flight).
        Inside the building's outline (grown by a metre), cells with no data at
        all may hide anything up to the tallest building the map allows; cells
        already seen count at their measured height. Unknown space is an
        obstacle. 外接矩形内没有任何数据的格子按地图允许的最高建筑高度禁飞，
        已看到的格子按实测高度：未知空间就是障碍。
        """
        self._place_prior(hm)
        self._prior_seen = hm
        seen = self._seen_zones(hm, self.survey.bare_clear)
        zones = seen + (self._unknown_cells(hm, seen[0].res, seen),)
        return self._limits(zones + self._seen_in_flight(zones, hm.ground_level))

    def _seen_zones(self, hm: HeightMap, bare_clear: float = 0.0) -> Tuple[HeightField, ...]:
        """
        Return everything seen as no-fly zones: the buildings, the rest, bare crowns if any.

        A building is told by its roofs (heightmap.buildings): the house and its
        neighbours keep the map's margin. So does a piece of roof of any size: a
        roof seen in parts is joined up only as more of it is seen, and with the
        tree margin one such piece of two_storey's back roof turned a ring station
        away; but not one lying mostly within a crown's outline. The rest keeps
        tree_margin: a crown, a street light, anything that
        cannot be told. Branches sway and droop, and a bare tree's twigs are not
        seen at all: rays pass between them, and in Gazebo photo legs came 1.4 m
        from the twigs of one, under its crown. A zone's cell stands from the
        ground up to the highest point seen in it, and a crown is filled out to
        its outline and its top (heightmap.crowns): under a crown is crown. Bare
        crowns (heightmap.bare_crowns) are a zone of their own, keeping
        bare_clear more (SurveyConfig.bare_clear).
        """
        s = self.survey
        seen, pieces, rest = self._buildings_seen(hm)
        built = np.any(pieces, axis=0) if pieces else np.zeros(hm.top.shape, dtype=bool)
        # Where the placed site prior has a building, and no tree, no lower than what
        # was measured, that is the building (prior.as_built), a piece of it as a whole
        # (prior.agreed_pieces): measured geometry agrees, so its margin is the
        # buildings' (docs/OBSTACLE_AVOIDANCE.md, L0). With no prior, what the model
        # said is a building and lies on a neighbour as a whole (measured_pieces).
        p = self.prior
        agreed = self._agreed_buildings(
            hm, seen & ~built,
            () if p is not None and p.has_heights else self._neighbours(pieces, hm))
        if agreed.any():
            built |= agreed
            rest = crowns(hm, seen & ~built, min_top=s.min_building_height)
        rest[built] = np.nan                 # a crown trimmed to a roof is not over it
        bare = bare_crowns(hm, seen & ~built, min_top=s.min_building_height) & np.isfinite(rest)
        margin = self.world.limits.tree_margin
        zones = (surfaces_from_heightmap(hm, keep=built, name=SEEN_BUILDINGS),
                 surfaces_from_heightmap(HeightMap(hm.origin, hm.res, np.where(bare, np.nan, rest),
                                                   hm.ground_level),
                                         name=SEEN_OTHER, margin=margin))
        if not bare.any():
            return zones
        return zones + (surfaces_from_heightmap(
            HeightMap(hm.origin, hm.res, np.where(bare, rest, np.nan), hm.ground_level),
            name=SEEN_BARE, margin=margin + bare_clear),)

    def _roofs_seen(self, hm: HeightMap) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Return what was seen, what of it its roofs tell as buildings, and the crowns of the rest.

        (seen, built, rest): masks of hm's cells, and the rest's heights filled out as
        crowns (heightmap.crowns), before the site prior has its say (_seen_zones).
        """
        seen, pieces, rest = self._buildings_seen(hm)
        built = np.any(pieces, axis=0) if pieces else np.zeros(hm.top.shape, dtype=bool)
        return seen, built, rest

    def _buildings_seen(self, hm: HeightMap) -> Tuple[np.ndarray, List[np.ndarray], np.ndarray]:
        """Return what _roofs_seen does, with each building's cells in place of all of them."""
        s = self.survey
        # The voxel map as it stands: updating it here would take depth frames at
        # another point of the decision than before, and replays compare those.
        v = self.voxels
        pieces = [b.cells for b in buildings(
            hm, self.start, min_height=s.min_building_height, min_area=0.0,
            unseen_gap=s.unseen_gap, open_from=v.open_down_from if v is not None else None)]
        seen = np.nan_to_num(hm.top, nan=-1.0) >= 0.8
        built = np.any(pieces, axis=0) if pieces else np.zeros(hm.top.shape, dtype=bool)
        rest = crowns(hm, seen & ~built, min_top=s.min_building_height)
        # Branches can lie flat enough to look like a small roof: in a Gazebo flight
        # of tree_front, 2.5 m^2 of the bare crown did, and kept 2 m, cut out of the
        # crown. A piece of roof mostly within a crown's outline is the crown's.
        inside = [2 * (c & np.isfinite(rest)).sum() > c.sum() for c in pieces]
        if any(inside):
            built &= ~np.any([c for c, crown in zip(pieces, inside) if crown], axis=0)
            pieces = [c & built for c, crown in zip(pieces, inside) if not crown]
            rest = crowns(hm, seen & ~built, min_top=s.min_building_height)
        return seen, pieces, rest

    def _seen_in_flight(self, zones: Sequence, ground: float, min_height: float = 0.8,
                        same: float = 0.5, house_gap: float = 1.0) -> Tuple[HeightField, ...]:
        """
        Return what the voxel map holds of a bare crown or a neighbour and no zone does, as zones.

        The zones are made of the scans (_seen_zones); the frames taken in flight
        go to the voxel map only. Offline, tree_front flew south between two
        stations along the bare crown's east side: the frames on the way saw its
        branches ahead, the scans there all faced the house, and a way check then
        came 2.5 m from the branches, 5.4 m from every zone. An occupied voxel
        min_height above the ground and within `same` of a zone is what that
        zone holds. The others are what the zone nearest them along what was
        seen is: from the columns within a zone's margin on through columns
        within `same` of each other. Those of a bare crown are zones of their
        own, as tall as they are, with its margin and name. So are those of a
        building more than house_gap outside the house's outline as measured so
        far, with the buildings' margin: in Gazebo the way to a tree_corner
        station stopped over the neighbour's front roof, seen only in flight,
        1.6 m from it. Early in the survey some of the house's own roof is
        taken in so: a building all the same.

        The rest is left out, as it was. The house's own, within house_gap: the
        frames in flight are not lined up as the scans are (register.align_scans),
        and a roof seen in them can stand a little off. A dense crown's sides: the
        scans see them whole (87 to 94% of its outline's cells,
        heightmap.bare_crowns). Not its top, which stands above where they look: what
        was seen over the crown is the crown, with its margin. In Gazebo
        (20261219-233819) the scans had tree_corner's spruce 14 m tall, the frames on
        the way its 16 m, and a photo from above was taken 2.6 m from its tip. What no
        zone is nearest along what was seen. The
        voxel map as it stands: see
        _roofs_seen.
        """
        v = self.voxels
        if v is None:
            return ()
        pts = v.occupied()
        pts = pts[pts[:, 2] >= ground + min_height]
        if not len(pts):
            return ()
        lim = self.world.limits
        zones = [z for z in zones if z not in self._from_flight]      # made of the others
        fields = [z for z in zones if isinstance(z, HeightField)]
        held = np.zeros(len(pts), bool)
        for z in zones:
            if isinstance(z, HeightField):
                held |= self._gaps(z, pts, same) <= same
            else:
                held |= np.array([z.inflated(same).contains(*p) for p in pts], bool)
        pts = pts[~held]
        if not len(pts):
            return ()
        cell = [tuple(c) for c in np.floor((pts[:, :2] - v.origin[:2]) / v.res).astype(int)]
        tops: dict = {}
        for c, z in zip(cell, pts[:, 2]):
            tops[c] = max(tops.get(c, -math.inf), round(float(z) + v.res / 2, 3))
        # Each column the kind of the zone nearest it along what was seen: from the
        # columns within a zone's margin outwards through those within `same` of
        # each other. 每列取沿着看到的东西最近的禁飞区的类别。
        seeds = []
        for k, z in enumerate(fields):
            m = margin_of(z, lim)
            gap: dict = {}
            for c, g in zip(cell, self._gaps(z, pts, m)):
                if g <= m:
                    gap[c] = min(gap.get(c, math.inf), float(g))
            seeds += [(g, c, k) for c, g in gap.items()]
        kind = _nearest_along(seeds, set(tops), int(round(same / v.res)), v.res)
        # Where the placed site prior has a building no lower, a building, whatever is
        # nearest (_agreed_buildings): behind tree_front's garage, its roof's back slope,
        # seen in flight, took the kind of a bare crown's zone nearby, and its 4.5 m
        # closed the trail home (offline, tree_front_prior).
        cols = list(tops)
        agreed = set()
        if self.prior is not None and self.placement is not None and self.placement.support:
            # Piece by piece, as the scans' (prior.agreed_pieces).
            ij = np.array(cols)
            high = np.array([tops[c] for c in cols]) - v.res / 2
            whole = agreed_pieces(self.prior, self.placement, ij,
                                  (float(v.origin[0]), float(v.origin[1])), v.res, high,
                                  confirmed=self._said(v.origin[0] + (ij[:, 0] + 0.5) * v.res,
                                                       v.origin[1] + (ij[:, 1] + 0.5) * v.res,
                                                       high, v.res))
            agreed = {c for c, w in zip(cols, whole) if w}
        # Over a dense crown: within `same` sideways of its cells.
        low = np.column_stack([v.origin[:2] + (np.array(cols) + 0.5) * v.res,
                               np.full(len(cols), -math.inf)])
        over = [{c for c, g in zip(cols, self._gaps(z, low, same)) if g <= same}
                if z.name == SEEN_OTHER else () for z in fields]
        groups: dict = {}
        for c, top in tops.items():
            k = kind.get(c)
            name = None if k is None else fields[k].name
            if c in agreed:
                name = SEEN_BUILDINGS
            if name in (SEEN_BUILDINGS, UNSEEN_HOUSE):
                n = v.origin[0] + (c[0] + 0.5) * v.res
                e = v.origin[1] + (c[1] + 0.5) * v.res
                if not self._off_the_house((n, e), house_gap):
                    continue
                groups.setdefault((SEEN_BUILDINGS, None), {})[c] = top
            elif name == SEEN_BARE:
                groups.setdefault((SEEN_BARE, fields[k].margin), {})[c] = top
            elif name == SEEN_OTHER and c in over[k]:
                groups.setdefault((SEEN_OTHER, fields[k].margin), {})[c] = top
        out = []
        for (name, margin), cells in groups.items():
            key = (name, margin, tuple(sorted(cells.items())))
            z = self._flight_cache.get(key)
            if z is None:
                # The same zone as last time is the same object, so the planner's
                # inflation of it (cached per zone) is not done again: in Gazebo a
                # decision took 3 s at the median, and the vehicle's state went
                # stale while it ran. 与上次相同的禁飞区沿用同一个对象，规划器对它的
                # 膨胀（按禁飞区缓存）不必重算：Gazebo 中决策的中位数曾达 3 秒，其间
                # 飞机状态过期。
                z = HeightField((float(v.origin[0]), float(v.origin[1])), v.res, cells, name,
                                margin)
            out.append((key, z))
        self._flight_cache = dict(out)
        self._from_flight.update(z for _, z in out)
        return tuple(z for _, z in out)

    def _off_the_house(self, p: Tuple[float, float], gap: float) -> bool:
        """
        Return whether p lies more than gap outside the house (False if it is not known).

        Outside what was measured of it and outside its outline from above, where there is
        one: what it calls off the house may get a building's margin, the narrower.
        """
        rects = [r for r in (self.seen_rect, self.full_rect) if r is not None]
        for r in rects:
            u, w = r.to_uv(p)
            if abs(u) <= r.length / 2 + gap and abs(w) <= r.width / 2 + gap:
                return False
        return bool(rects)

    @staticmethod
    def _gaps(z: HeightField, pts: np.ndarray, reach: float) -> np.ndarray:
        """
        Return how far each point is from the zone's cells, sideways and over their tops.

        Only cells within reach sideways are looked at: inf where there is none.
        """
        out = np.full(len(pts), np.inf)
        if not z.cells or not len(pts):
            return out
        ij = np.array(list(z.cells.keys()), np.int64)
        k = int(math.ceil(reach / z.res)) + 1           # cells further are further than reach
        lo = ij.min(axis=0) - k
        top = np.full(tuple(ij.max(axis=0) - lo + k + 1), np.nan)
        top[tuple((ij - lo).T)] = list(z.cells.values())
        org = np.asarray(z.origin)
        at = np.floor((pts[:, :2] - org) / z.res).astype(np.int64) - lo
        near = np.all((at >= 0) & (at < np.array(top.shape)), axis=1)
        at, p = at[near], pts[near]
        best = np.full(len(p), np.inf)
        for di in range(-k, k + 1):
            for dj in range(-k, k + 1):
                c = at + (di, dj)
                ok = np.all((c >= 0) & (c < np.array(top.shape)), axis=1)
                t = np.full(len(p), np.nan)
                t[ok] = top[c[ok, 0], c[ok, 1]]
                sw = org + (c + lo) * z.res                  # each cell's south-west corner
                dn = np.maximum(np.maximum(sw[:, 0] - p[:, 0], 0.0), p[:, 0] - sw[:, 0] - z.res)
                de = np.maximum(np.maximum(sw[:, 1] - p[:, 1], 0.0), p[:, 1] - sw[:, 1] - z.res)
                dz = np.maximum(p[:, 2] - t, 0.0)
                gap = np.sqrt(dn * dn + de * de + dz * dz)
                best = np.where(np.isfinite(t) & (gap < best), gap, best)
        out[near] = best
        return out

    def _unknown_cells(self, hm: HeightMap, res: float, seen_zones: Sequence = ()) -> HeightField:
        """
        Mark the building's unseen cells as tall as the map allows (or as rays show).

        Covers the outline grown by a metre across, and along a townhouse row's
        long axis by row_extension: a row goes on past what has been seen. Not
        past the row's own end at an end unit (the target unit reaching it,
        _unit_range, as the ring does): with a 10 m depth range the ground past
        row_end's end was never seen, and every station there stood in this
        zone. Given a rough position, as tall as the map says that house is at
        most. A ray that crossed a cell unhindered caps what can stand there; so
        does the voxel map's column seen free, unbroken, from above that height
        down (frames in flight too: the far side of a steep roof, behind its
        ridge, is seen from above only on the way over it, close_neighbours), or
        from 2 m above the highest building seen over this ground (seen_zones:
        those of _seen_zones), if that is lower.
        Unseen space elsewhere (near-ground blind spots, trees) is M4's
        obstacle work. 建筑外接矩形范围内没看到的格子按允许的最高建筑高度禁飞；联排沿
        长轴方向再向两侧延伸，因为联排会在看到的部分之外继续；端户在整排的尽头那一端不延伸
        （目标户到了整排末端，_unit_range，与布站的判断相同）：10 米量程下 row_end 端头外面
        的地面一直没看到，那里的站点全落在这个范围里。射线无阻经过的格子按射线高度封顶。
        其他未知空间（近地盲区、树木）属于 M4 的避障工作。
        """
        s = self.survey
        top = self._tallest(hm)
        self._update_free_space()
        seen = _dilate_mask(np.isfinite(hm.top), max(1, int(round(s.seen_fill / hm.res))))
        r = _long_axis(self.full_rect)
        lo = hi = s.row_extension if self.is_row else 1.0
        unit = self._unit_range(r) if self.is_row else None
        if unit is not None:
            if unit[0] <= -r.length / 2 + 1e-6:
                lo = 1.0                         # the row ends here
            if unit[1] >= r.length / 2 - 1e-6:
                hi = 1.0
        u0, hv = -r.length / 2 - lo, r.width / 2 + 1.0
        cells = {}
        rows, cols = hm.top.shape
        voxels = self._update_voxels()
        lot = self.world.limits.lot
        spots = [r.to_ne(u0 + a * res, -hv + b * res)
                 for a in range(int((r.length + lo + hi) / res) + 1)
                 for b in range(int(2 * hv / res) + 1)]
        m = self.seen_rect
        if m is not None and m is not self.full_rect and not self.is_row:
            # What was measured of it too, where the outline from above leaves some out.
            spots += [m.to_ne(-m.length / 2 - 1.0 + a * res, -m.width / 2 - 1.0 + b * res)
                      for a in range(int((m.length + 2.0) / res) + 1)
                      for b in range(int((m.width + 2.0) / res) + 1)]
        # As high as anything may stand here: the tallest house allowed, or 2 m above
        # the highest building seen over this ground if that is lower (not a crown
        # reaching in over it: tree_corner's spruce, 11.9 m). A house stands on
        # the ground: no part of it not seen yet hangs 2 m above all that was seen of
        # it with the air under it seen free. On tree_corner in Gazebo (2026-12-16)
        # the rays of a whole survey reached up to 12.1 to 13.9 m over the 3.5 m gap
        # to the neighbour, the tallest house allowed being 12.0 m: of two cells side
        # by side, both seen free from 4.9 m up, one was taken 4.5 m tall and the next
        # 12 m, and the 12 m ones closed every viewpoint over 5.5 m of the west gutter.
        tops = [t for z in seen_zones if getattr(z, 'name', '') == SEEN_BUILDINGS
                for n, e in spots for t in [z.height_at(n, e)] if t is not None]
        above = min(top, max(tops) + 2.0) if tops else top
        # From the lower height first, then from the tallest house allowed as before:
        # air seen free up there only, over something not seen, still caps the cell.
        steps = range(int(2.0 / voxels.res) + 1)
        starts = sorted({round(z + k * voxels.res, 3) for z in (above, top) for k in steps})
        for n, e in spots:
            i, j = hm.cell(n, e)
            if 0 <= i < rows and 0 <= j < cols and seen[i, j]:
                continue                     # seen: its measured height applies
            if not on_lot(lot, n, e):
                # The house is on the owner's lot (_by_lot); past it are the gaps
                # to the neighbours, what is there seen as it is. Unseen cells over
                # close_neighbours' gap, 12 m tall, kept the roof ring off the east
                # eave. 房屋在业主地块上；地块外是到邻居的缝隙，那里有什么按看到的算。
                continue
            if any(math.hypot(n - v[0], e - v[1]) <= s.visit_radius for v in self.visited):
                continue                     # the drone has been here
            h = min(top, self.free.ceiling_at(n, e) - 0.3)
            # Free from as high as anything may stand (or up to 2 m above) on down:
            # nothing there stands above the bottom of that run. 从可能的最高处（或
            # 再往上 2 米以内）往下连续确认为空：那里的东西不会高过这段的底部。
            for z in starts:
                below = voxels.open_down_from(n, e, z)
                if math.isfinite(below):
                    h = min(h, below - 0.3)
                    break
            if h <= hm.ground_level + 0.5:
                continue                     # rays show it empty down to the ground
            cells[(int(np.floor((n - hm.origin[0]) / res)),
                   int(np.floor((e - hm.origin[1]) / res)))] = h
        return HeightField(hm.origin, res, cells, UNSEEN_HOUSE)

    def _tallest(self, hm: HeightMap) -> float:
        """
        Return the altitude the building's unseen cells may reach: the tallest house allowed.

        A rough position comes with how tall that house is at most. 给了大概位置时，
        地图同时给出这栋房屋最高多高。
        """
        tallest = self.hint.max_height if self.hint else self.world.max_building_height
        return tallest + hm.ground_level

    def _update_free_space(self) -> None:
        rays = getattr(self.depth, 'rays', [])
        for cam, ends, hit in rays[self._rays_added:]:
            self.free.add(cam, ends, hit)
        self._rays_added = len(rays)

    def _survey_step(self, pose):
        hm = self._heightmap()
        target = self._target(hm) if hm is not None else None
        if target is None:
            self.decide_note = 'lost the building during the survey'
            return None, None, self.decide_note
        self._update_building(hm, target)
        return self._next_station(pose, hm)

    def _ring_end_offsets(self, offset: float, tol: float = 0.5) -> Tuple[float, float]:
        """
        Return how far the ring reaches past each end of the survey window (at -u, at +u).

        A detached house: offset at both ends, all round. A townhouse window: offset
        only at an end that is the row's own end (an end unit's gable); at a party
        wall it stops, or it would put stations in front of every neighbour.
        独立屋两端都外扩。联排窗口只在整排真正的尽头（端户的山墙）外扩；在分户墙处不外扩，
        否则会在每一户邻居门前布站。
        """
        if not self.is_row or self.full_rect is None:
            return offset, offset
        f, w = self.full_rect, self.rect
        if f.width > f.length:             # long axis = the longer side
            f = Rectangle(f.center, f.width, f.length, (f.bearing_deg + 90) % 360)
        ends = sorted(w.to_uv(f.to_ne(s * f.length / 2, 0.0))[0] for s in (-1, 1))
        lo = offset if ends[0] >= -w.length / 2 - tol else 0.0
        hi = offset if ends[1] <= w.length / 2 + tol else 0.0
        return lo, hi

    def _high_ring(self) -> Tuple[float, float]:
        """
        Return how far above the building's top the high ring flies, and how far out.

        From there the near roof edge, up to eave_below_top below the top, must
        be in the depth camera's view (2 deg to spare for tilt) and within its
        range, less a metre. With 18.5 m that is high_above_top and high_offset;
        a shorter range brings the ring lower and nearer. 高圈比建筑最高点高多少、
        离轮廓多远：从那里看，比最高点低 eave_below_top 以内的近处屋檐要在深度相机的视场里
        （留 2 度给倾斜），并在有效距离减 1 米以内。18.5 米时就是 high_above_top 和
        high_offset；量程更短时高圈更低、更近。
        """
        s = self.survey
        look = math.radians(s.depth_half_vfov_deg - 2.0)
        above = min(s.high_above_top, (DEPTH_RANGE - 1.0) * math.sin(look) - s.eave_below_top)
        return above, min(s.high_offset, (above + s.eave_below_top) / math.tan(look))

    def _angle(self, p) -> float:
        c = self.anchor
        return math.atan2(p[1] - c[1], p[0] - c[0])

    def _next_station(self, pose, hm: HeightMap):
        """
        Fly to the next station round the building, scan, and decide again.

        Stations are recomputed from the latest outline. The next one is the
        nearest station counter-clockwise, at least min_step_deg on. The high
        ring comes first; after a full turn the low ring starts, and after that
        the inspection is planned. Class A+D flies the roof ring between them,
        where the high ring could not stand (_roof_stations), and after the low
        ring goes above the roof where nothing past its edge was seen yet
        (_edge_stations), then over what of the roof itself was not (_top_stations).
        """
        s, lim = self.survey, self.world.limits
        if self.stations + len(self._roof_looks) >= s.max_stations:
            return self._after_survey(pose)
        ground = hm.ground_level
        roof = self.ring in ('roof', 'edge', 'top')
        if self.ring == 'low':
            offset, alt = s.low_offset, ground + s.low_altitude
        elif roof:
            offset, alt = -s.roof_inset, self._roof_altitude()
        else:
            above, offset = self._high_ring()
            alt = min(max(self.building_top + above, ground + s.low_altitude + 1.0),
                      lim.max_altitude)
        limits = self._survey_limits(hm)
        planner = Planner(limits, home=self.start)
        marked = self._marked_others(hm)
        chooser = planner if not marked else Planner(
            dataclasses.replace(limits, no_fly=limits.no_fly + marked), home=self.start)
        here = self._plan_start(pose, planner)
        # Angles round from where the drone is: progress counts the way round to
        # here already, and backing out retraces it. 角度从飞机所在处算：progress 已
        # 计入绕到这里的角度，退出是走回头路，不是新绕的。
        a0 = self._angle(pose)
        # The very first station may be straight ahead; later ones must move on.
        # Counted in stations, not degrees: the first station can sit at 0 deg.
        # 按站数判断而不是角度：第一站可能正好在 0 度处。
        first = self.ring == 'high' and self.stations == 0
        min_step = 0.0 if first else math.radians(s.min_step_deg)
        candidates = []
        keep_off = self.world.limits.margin + 1.0
        wide = None                         # the planner for stations moved (_wider)
        if self.ring == 'top':
            # In the order given, not the way round: each is chosen by what is left to see.
            candidates = [(k * 1e-6, (*at, round(alt, 2)), face)
                          for k, (at, face) in enumerate(self._top_stations(planner))]
            stations = []
        elif self.ring == 'edge':
            stations = self._edge_stations()
        elif roof:
            stations = self._roof_stations()
        else:
            stations = ring_stations(self.rect, offset, s.spacing,
                                     self._ring_end_offsets(offset))
        for (n, e), face in stations:
            if roof:
                # Above the roof: blocked only by the part not seen yet, it is
                # looked across first (_roof_look). 在屋面上方：只被没看到的部分挡住时，
                # 先从屋顶上方看过去。
                moved = self._roof_spot(planner, (n, e), face, alt)
                if moved is None:
                    continue
                n, e = moved
                if any(math.dist((n, e, alt), p) < 2.0 for p in self._skipped_stations):
                    continue
                # Not again where it has been: roof stations stand closer together
                # than min_step_deg round the anchor, set from what discovery saw.
                # 去过的地方不再去：屋顶站点之间绕锚点的角度可能小于 min_step_deg，锚点是
                # 发现阶段根据当时看到的部分定的。
                if any(ring in ('roof', 'edge') and math.dist((n, e), g[:2]) < s.roof_spacing / 2
                       for ring, _, g in self._faces.values()):
                    continue
                d = (self._angle((n, e)) - a0) % (2 * math.pi)
                candidates.append((d, (round(n, 2), round(e, 2), round(alt, 2)), face))
                continue
            # Never a station over the building (a townhouse row continues past
            # the survey window). 站点不放在建筑上方（联排在扫描窗口外还在延伸）。
            u, v = self.full_rect.to_uv((n, e))
            if (abs(u) < self.full_rect.length / 2 + keep_off
                    and abs(v) < self.full_rect.width / 2 + keep_off):
                continue
            if not chooser.free((n, e, alt)):
                if wide is None:
                    wide = self._wider(chooser)
                moved = self._station_near(wide, (n, e), alt, offset)
                if moved is None:
                    continue
                (n, e), face = moved
            if any(math.dist((n, e, alt), p) < 2.0 for p in self._skipped_stations):
                continue                    # could not get there; 去不了的站点不再选
            d = (self._angle((n, e)) - a0) % (2 * math.pi)
            if d < min_step:
                continue
            candidates.append((d, (round(n, 2), round(e, 2), round(alt, 2)), face))
        candidates.sort()
        for d, goal, face in candidates:
            if self.progress + d > 2 * math.pi + math.radians(5):
                break                                  # would go past the start
            look = self._roof_look(here, goal, hm, planner)
            if look is not None:
                # Look across the roof first; the station is chosen again from
                # there. 先从屋顶上方看过去，再从那里重新选站点。
                self._roof_looks.append(look[0])
                k = len(self._roof_looks)
                step = self._to_station(pose, here, planner, limits, look[0], look[1], 0.0, a0,
                                        f'{ROOF_LOOK} {k}',
                                        f'looking across the roof before going over it ({k})')
                if step is not None:
                    return step
            step = self._to_station(pose, here, planner, limits, goal, face, d, a0, None, None)
            if step is not None:
                return step
        # This ring is done (or nothing more is reachable). 这一圈完成。
        if self.ring == 'high':
            self.progress = 0.0
            if self.has_down_camera() and not self.is_row and self._roof_stations():
                self.ring = 'roof'
                self.log(f'[house] high ring done after {self.stations} stations; above the '
                         'roof next, where it could not stand')
            else:
                self.ring = 'low'
                self.log(f'[house] high ring done after {self.stations} stations; going lower')
            return self._next_station(pose, hm)
        if self.ring == 'roof':
            self.ring, self.progress = 'low', 0.0
            self.log(f'[house] roof ring done after {self.stations} stations; going lower')
            return self._next_station(pose, hm)
        if (self.ring == 'low' and self.has_down_camera() and not self.is_row
                and self._edge_stations()):
            self.ring, self.progress = 'edge', 0.0
            self.log(f'[house] low ring done after {self.stations} stations; above the roof '
                     'next, where nothing past its edge was seen')
            return self._next_station(pose, hm)
        if (self.ring in ('low', 'edge') and self.has_down_camera()
                and self._top_stations(planner)):
            self.log(f'[house] {self.ring} ring done after {self.stations} stations; above the '
                     'roof next, over what of it was not seen')
            self.ring, self.progress = 'top', 0.0
            return self._next_station(pose, hm)
        self.log(f'[house] survey done: {self.stations} stations'
                 + (f', {len(self._roof_looks)} roof look(s)' if self._roof_looks else ''))
        return self._after_survey(pose)

    def _roof_altitude(self) -> float:
        """Return the altitude above the roof: the margin and half a metre above its top."""
        lim = self.world.limits
        return round(min(self.building_top + lim.margin + 0.5, lim.max_altitude), 2)

    def _roof_stations(self) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
        """
        Return the roof ring's stations: (position, point to face).

        Above the roof, roof_inset inside its edge, every roof_spacing metres
        and at the corners, where no high ring station faced within roof_cover
        of the edge. Each faces straight out from the edge; the down camera sees
        the eave below, and the ground past it if within range. 屋顶圈的站点：
        在屋面上方、边缘内侧 roof_inset 处，每隔 roof_spacing 米，含转角；只取高圈没有
        正对过的边缘（离高圈某站正对的点超过 roof_cover）。每站朝边缘的正外方；下视相机
        看得到下方的屋檐，在量程内时还有屋檐外的地面。
        """
        s, r = self.survey, self.rect
        if r is None:
            return []
        # Only a station standing out from the house faced the edge: one moved over the
        # roof (_station_near), its scan along the roof, did not. With a site prior, high
        # ring station 2 of close_neighbours_prior stood over the west eave's back end,
        # facing its middle, and 5 m of the eave was neither surveyed nor photographed
        # (offline).
        faced = [f for ring, f, at in self._faces.values()
                 if ring == 'high' and self._outside(r, at) >= s.high_offset / 2]
        out = []
        for (n, e), _ in ring_stations(r, -s.roof_inset, s.roof_spacing):
            u, v = r.to_uv((n, e))
            du, dv = abs(u) - r.length / 2, abs(v) - r.width / 2
            ou = math.copysign(1.0, u) if du >= dv - 1e-6 else 0.0
            ov = math.copysign(1.0, v) if dv >= du - 1e-6 else 0.0
            edge = r.to_ne(u + ou * s.roof_inset, v + ov * s.roof_inset)
            if any(math.dist(edge, f) <= s.roof_cover for f in faced):
                continue
            out.append(((n, e), r.to_ne(u + ou * 10.0, v + ov * 10.0)))
        return out

    def _edge_stations(self) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
        """
        Return stations above the roof where nothing past its edge was seen: (position, face).

        From the survey's scans (as the eaves are measured), the stretches of the
        building's outline at least unseen_edge long past which no point and no
        ray was seen, or beside which a cell not seen yet may stand higher than
        the roof (heightmap.unseen_edges); one every roof_spacing at most,
        roof_inset inside the edge and facing straight out, as the roof ring's.
        On driveway in Gazebo (2026-12-09) the low ring station before the porch
        fell in a crown's margin, and the porch's gutter was missed: on main a
        roof ring station had stood over it only because high ring stations
        were skipped. 屋面边缘外侧什么都没看到的地方，在屋面上方的站点：（位置，朝向点）。
        按测绘扫描（与测量屋檐相同），建筑轮廓上外侧没有点、也没有射线经过、长度至少
        unseen_edge 的几段；每 roof_spacing 至多一站，像屋顶圈那样在边缘内侧 roof_inset
        处，朝正外方。
        """
        s = self.survey
        hm = self._heightmap(survey_only=True)
        target = self._target(hm) if hm is not None else None
        if target is None:
            return []
        # And where a cell not seen yet still stands higher than the roof beside its
        # edge: it closes the viewpoints of that edge's gutter (unseen_edges).
        unseen = None
        if self.full_rect is not None:
            full = self._heightmap()
            seen = self._seen_zones(full, s.bare_clear)
            unseen = self._unknown_cells(full, seen[0].res, seen)

        def closed(north: float, east: float, altitude: float) -> bool:
            top = unseen.height_at(north, east) if unseen is not None else None
            return top is not None and top > altitude + 0.5
        cells = unseen_edges(hm, target.cells, clear_below=self._update_voxels().open_down_from,
                             closed=closed)
        out = []
        for (n, e), (dn, de) in unseen_stretches(hm, cells, s.unseen_edge, s.roof_spacing):
            out.append(((round(n - dn * s.roof_inset, 2), round(e - de * s.roof_inset, 2)),
                        (round(n + dn * 10.0, 2), round(e + de * 10.0, 2))))
        return out

    def _top_stations(self, planner: Planner
                      ) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
        """
        Return stations above the roof over what of it was not seen yet: (position, face).

        Inside the outline marked from above it is all roof, seen or not. Rings round
        the whole home pass a wing 8 m off: the main roof behind it, and the main eave over
        the wing, are out of the depth cameras' range from there, and nothing measured
        tells that they are missing (two_storey offline, 2026-12-19: 7 m of eave over
        the garage, neither photographed nor reported). The largest piece first, facing
        its middle: from above it if the drone may stand there, else from the nearest place
        it may. Roof not seen may stand as tall as any house, so a large piece is seen
        from its side first, and what is left of it from further in next (stand_by).
        What is still not seen when the survey ends, the report says (_roof_not_seen).
        """
        hm = self._heightmap(survey_only=True) if self._whole is not None else None
        if hm is None:
            return []
        s, r = self.survey, _long_axis(self._whole)
        alt = self._roof_altitude()
        res = 0.5
        at, known = roof_seen(self.outline.outline, hm, s.seen_fill, res)
        stood = [g[:2] for ring, _, g in self._faces.values() if ring == 'top']
        stood += [p[:2] for p in self._skipped_stations]

        def may_stand(p: Sequence[float]) -> bool:
            spot = (round(float(p[0]), 2), round(float(p[1]), 2))
            return (all(math.dist(spot, q) >= s.top_apart for q in stood)
                    and planner.free((*spot, alt)))
        out = []
        none = 0
        for piece in roof_to_see(at[~known], res, s.roof_told, s.top_reach):
            mid = piece.mean(axis=0)
            p = stand_by(piece, at, s.top_near, may_stand)
            if p is None:
                none += 1
                continue
            spot = (round(float(p[0]), 2), round(float(p[1]), 2))
            # Above its middle there is nothing to face: along the house, inwards.
            u, v = r.to_uv(spot)
            face = (mid if math.dist(p, mid) > 0.5
                    else r.to_ne(u + (10.0 if u <= 0.0 else -10.0), v))
            out.append((spot, (round(float(face[0]), 2), round(float(face[1]), 2))))
        if none and not out:
            self.log(f'[house] {(~known).sum() * res ** 2:.0f} m^2 of the roof inside the '
                     f'outline was not seen, and the drone may stand within {s.top_near:g} m '
                     'of none of it')
        return out

    @staticmethod
    def _over(hm: HeightMap, zones: Sequence) -> np.ndarray:
        """
        Return, on hm's grid, how high above its ground what is not a building was seen.

        From the zones of what was seen (_seen_zones): the rest and the bare
        crowns, each crown filled out to its outline; nan where there is none.
        """
        rows, cols = hm.top.shape
        n = hm.origin[0] + (np.arange(rows) + 0.5) * hm.res
        e = hm.origin[1] + (np.arange(cols) + 0.5) * hm.res
        out = np.full((rows, cols), np.nan)
        for z in zones:
            if getattr(z, 'name', '') not in (SEEN_OTHER, SEEN_BARE) or not z.cells:
                continue
            zi = np.floor((n - z.origin[0]) / z.res).astype(int)
            zj = np.floor((e - z.origin[1]) / z.res).astype(int)
            for (i, j), t in z.cells.items():
                r, c = np.nonzero(zi == i)[0], np.nonzero(zj == j)[0]
                if len(r) and len(c):
                    block = np.ix_(r, c)
                    out[block] = np.fmax(out[block], t - hm.ground_level)
        return out

    @staticmethod
    def _outside(r: Rectangle, p: Sequence[float]) -> float:
        """Return how far p is outside the rectangle r (0 inside)."""
        u, v = r.to_uv(p[:2])
        return math.hypot(max(abs(u) - r.length / 2, 0.0), max(abs(v) - r.width / 2, 0.0))

    def _roof_spot(self, planner: Planner, at: Tuple[float, float], face: Tuple[float, float],
                   alt: float, step: float = 0.5) -> Optional[Tuple[float, float]]:
        """
        Return where a roof station may stand: at, or up to roof_inward nearer the ridge.

        Away from face, free but for the building's part not seen yet
        (_free_but_unseen); None if nowhere. 屋顶站点能停的地方：原处，或者最多向
        屋脊方向（背离 face）挪 roof_inward；除了建筑没看到的部分以外须是空的。

        Where none of those is free, the same up to roof_shift to either side
        along the edge, the nearer first, still facing out. On the owner's scene
        in Gazebo (2026-12-12) a spruce's zone covered the way towards the ridge
        from the station meant for the front gap between the two wings; the
        station was dropped, and the gap's gutter was never seen from above.
        1.5 to 2 m along the edge the air was free.
        """
        dn, de = at[0] - face[0], at[1] - face[1]
        d = math.hypot(dn, de) or 1.0
        dn, de = dn / d, de / d                      # inwards; (-de, dn) along the edge
        inward = [k * step for k in range(int(self.survey.roof_inward / step) + 1)]
        aside = [s * k * step for k in range(1, int(self.survey.roof_shift / step) + 1)
                 for s in (1.0, -1.0)]
        # Straight in first, as far as roof_inward; then the free spot nearest the
        # station, aside and in: further in and aside, the edge leaves the view.
        spots = [(0.0, y) for y in inward] + sorted(
            ((x, y) for x in aside for y in inward), key=lambda q: math.hypot(*q))
        for x, y in spots:
            p = (round(at[0] + dn * y - de * x, 2), round(at[1] + de * y + dn * x, 2))
            if self._free_but_unseen(planner, (*p, alt)):
                return p
        return None

    def _free_but_unseen(self, planner: Planner, p: Sequence[float]) -> bool:
        """Return whether p is free on planner but for the building's part not seen yet."""
        self._still_wanted()
        if planner.free(tuple(p)):
            return True
        lim = planner.limits
        seen = dataclasses.replace(lim, no_fly=tuple(
            z for z in lim.no_fly if getattr(z, 'name', '') != UNSEEN_HOUSE))
        return Planner(seen, home=self.start).free(tuple(p))

    def _station_near(self, planner: Planner, at: Tuple[float, float], alt: float,
                      offset: float, step: float = 0.5
                      ) -> Optional[Tuple[Tuple[float, float], Tuple[float, float]]]:
        """
        Return the free spot nearest a station in a no-fly zone, and the point to face.

        Within station_shift of it, no further out than the ring and at most
        station_inward nearer the outline, never over the building, and not past
        the ring's ends (a townhouse window's stop at its party walls,
        _ring_end_offsets); it faces the nearest point of the outline, as a ring
        station does. Free on planner,
        which keeps station_clear more from what is not a building (_wider).
        None if there is no such spot.
        """
        s, r, full = self.survey, self.rect, self.full_rect
        keep_off = self.world.limits.margin + 1.0
        u0, v0 = r.to_uv(at)
        lo, hi = self._ring_end_offsets(offset)
        k = int(s.station_shift / step)
        best = None
        for i in range(-k, k + 1):
            for j in range(-k, k + 1):
                d = math.hypot(i, j) * step
                if d > s.station_shift or (best is not None and d >= best[0]):
                    continue
                u, v = u0 + i * step, v0 + j * step
                if not -r.length / 2 - lo - 1e-6 <= u <= r.length / 2 + hi + 1e-6:
                    continue
                out = max(abs(u) - r.length / 2, abs(v) - r.width / 2)
                if not offset - s.station_inward - 1e-6 <= out <= offset + 1e-6:
                    continue
                n, e = r.to_ne(u, v)
                fu, fv = full.to_uv((n, e))
                if abs(fu) < full.length / 2 + keep_off and abs(fv) < full.width / 2 + keep_off:
                    continue
                if not planner.free((n, e, alt)):
                    continue
                face = r.to_ne(max(-r.length / 2, min(r.length / 2, u)),
                               max(-r.width / 2, min(r.width / 2, v)))
                best = (d, (n, e), face)
        return None if best is None else (best[1], best[2])

    def _wider(self, planner: Planner) -> Planner:
        """
        Return planner with station_clear more margin round what is not a building.

        A bare crown keeps it already (SurveyConfig.bare_clear).
        """
        lim, extra = planner.limits, self.survey.station_clear
        zones = tuple(HeightField(z.origin, z.res, z.cells, z.name, margin_of(z, lim) + extra)
                      if getattr(z, 'name', '') == SEEN_OTHER else z for z in lim.no_fly)
        return Planner(dataclasses.replace(lim, no_fly=zones), home=planner.home)

    def _to_station(self, pose, here: Tuple[float, float, float], planner: Planner,
                    limits: Limits, goal: Sequence[float],
                    face: Sequence[float], d: float, a0: float, label: Optional[str],
                    note: Optional[str]):
        """
        Fly to a station d round from angle a0, scan there and decide again; None if no way.

        label and note None: the next station of the ring. 去 d 弧度以外的站点扫描，再
        决定；没有路线时返回 None。label、note 为 None 时是这一圈的下一个站点。
        """
        route = planner.path(here, goal)               # here: _plan_start
        if route is None:
            return None
        # Bring a checked way home from the new station: it replaces the
        # rest of the plan, and is what the drone flies if a later
        # decision fails. 附带从新站点安全回家的路线；后续判断失败时就按它返航。
        home = route_home(planner, goal, self.start)
        if home is None:
            return None
        self.progress += d
        if label is None:
            self.stations += 1
            label = f'{self.ring} ring station {self.stations}'
            self._faces[label] = (self.ring, (float(face[0]), float(face[1])), tuple(goal))
            note = (f'{self.ring} ring: station {self.stations}, '
                    f'{math.degrees(self.progress):.0f} deg round')
        goal = tuple(goal)
        face = (round(face[0], 2), round(face[1], 2))
        if self.survey.seen_free_only:
            self._station_from = (self.progress - d, a0)
            self._queue = [Stop(goal, face, (Scan(label), Decide(SURVEY_STEP)), label)]
            self._queue_kind = 'station'
            return self._run_queue(pose, limits, note)
        cur = tuple(round(float(v), 2) for v in pose[:3])
        skills = [GoTo(*p) for p in self._back_out(cur, planner)] if here != cur else []
        skills += [GoTo(*p) for p in route[:-1]]
        skills += [GoTo(*goal, look_at=face), Scan(label), Decide(SURVEY_STEP)]
        skills += [GoTo(*p) for p in home] + [ReturnHome()]
        self.decide_note = note
        return skills, limits, note

    def _roof_look(self, here: Sequence[float], goal: Sequence[float], hm: HeightMap,
                   planner: Planner
                   ) -> Optional[Tuple[Tuple[float, float, float], Tuple[float, float]]]:
        """
        Return where to look across the roof from, and the point to face, before going over it.

        A station on the far side of a row is reached over the roof. Where the
        way there crosses part of the building never seen, and never looked
        over (with a 10 m depth range a row's ridge is out of range from either
        side), the planner takes it as tall as the map allows and goes far up
        or round. So look first from above the seen roof, the margin and a
        metre short of that part, the margin and half a metre above the
        building's top (further back if the planner keeps it further off):
        from there the camera sees the roof rise to the ridge ahead, and over
        the ridge the space above the far side. None if the way crosses no
        such part, the drone is that near it already, or it has looked from
        there before. 到另一侧的站点要越过屋顶。路线经过建筑上从没看到、也没有从上方看过
        的部分时（10 米量程下联排的屋脊从两侧都在量程以外），规划器按地图允许的最高高度
        对待，会飞得很高或绕远。所以先在已看到的屋面上方看一眼：离那部分余量加 1 米（规划器
        要求更远时再往回退），高出建筑最高点余量加 0.5 米。从那里能看到前方屋面一直升到屋脊，
        以及屋脊另一侧上方的空间。路线不经过这样的部分、已经离得这么近、或者已经从那里看过时
        返回 None。
        """
        dn, de = goal[0] - here[0], goal[1] - here[1]
        dist = math.hypot(dn, de)
        if dist < 1.0 or self.full_rect is None:
            return None
        lim = self.world.limits
        r = _long_axis(self.full_rect)
        seen = _dilate_mask(np.isfinite(hm.top),
                            max(1, int(round(self.survey.seen_fill / hm.res))))
        rows, cols = seen.shape
        step = 0.25
        for k in range(int(dist / step) + 1):
            s = k * step
            n, e = here[0] + dn * s / dist, here[1] + de * s / dist
            u, v = r.to_uv((n, e))
            if abs(u) > r.length / 2 + 1.0 or abs(v) > r.width / 2 + 1.0:
                continue                         # not over the building
            i, j = hm.cell(n, e)
            if 0 <= i < rows and 0 <= j < cols and seen[i, j]:
                continue
            if not self._looked_over(n, e):
                break
        else:
            return None
        alt = round(min(self.building_top + lim.margin + 0.5, lim.max_altitude), 2)

        def at(s: float) -> Tuple[float, float, float]:
            return (round(here[0] + dn * s / dist, 2), round(here[1] + de * s / dist, 2), alt)
        s -= lim.margin + 1.0
        while s >= 1.0 and _in_margin(planner, at(s)):
            s -= step
        if s < 1.0:
            # As near already, and above the roof: look from here. On close_neighbours the
            # roof ring stood at the back corner, the far side of the roof behind the
            # ridge never seen, and neither looked nor went on. 已经这么近、又在屋顶上方：
            # 就在这里看。close_neighbours 中屋顶圈停在后角，屋脊另一侧的屋面从没看到，
            # 既没有看一眼，也没有往前走。
            if abs(here[2] - alt) > 0.3 or _in_margin(planner, here):
                return None
            s = 0.0
        look = at(s)
        if any(math.dist(look[:2], p[:2]) < 2.0 for p in self._roof_looks):
            return None
        return look, (round(goal[0], 2), round(goal[1], 2))

    def _looked_over(self, north: float, east: float) -> bool:
        """
        Return whether rays crossed the column at (north, east) above the building's top.

        Between the top and the margin above it, where the drone would go over.
        Rays through a window, crossing the rooms below, do not count.
        射线是否在建筑最高点以上、到其上方余量的高度之间穿过这一列（飞机越过时的高度）；
        透过窗户在下面房间里穿过的射线不算。
        """
        v = self._update_voxels()
        z = np.arange(self.building_top, self.building_top + self.world.limits.margin, v.res)
        pts = np.column_stack([np.full(z.size, north), np.full(z.size, east), z])
        return bool((v.states(pts) == FREE).any())

    def _after_survey(self, pose):
        hm = self._heightmap(survey_only=True)
        if hm is None:
            return None, None, 'no depth scans'
        aligned = self._lined_up() if self.register else list(self.depth.clouds)
        np.save(os.path.join(self.out_dir, 'survey_points.npy'),
                np.vstack(aligned).astype(np.float32))
        reg = self.alignment if self.register else None
        with open(os.path.join(self.out_dir, 'registration.json'), 'w', encoding='utf-8') as f:
            json.dump({'labels': list(getattr(self.depth, 'labels', [])),
                       'headings_deg': reg.headings if reg else [],
                       'shifts': reg.shifts if reg else [],
                       'matched': reg.matched if reg else []}, f, indent=1)
        # Every scan on its own, as converted (before lining up), with the pose it
        # was converted with: sim/scan_replay.py measures the eaves again from
        # these. 每次扫描单独保存（对齐之前），连同转换时用的位姿，
        # sim/scan_replay.py 用它们重新测量屋檐。
        np.savez_compressed(
            os.path.join(self.out_dir, 'scans.npz'),
            **{f'scan{k:02d}': c.astype(np.float32) for k, c in enumerate(self.depth.clouds)},
            poses=np.array(getattr(self.depth, 'poses', []) or [[0.0] * 6]),
            labels=np.array(getattr(self.depth, 'labels', [])))
        self._measure_outline(hm)
        target = self._target(hm)
        if target is None:
            self.decide_note = 'the building was lost after the survey'
            return None, None, self.decide_note
        # Where the ground beside a wall was not seen (often, with a 10 m depth
        # range), the voxel map shows the roof ends there: the space outside the
        # eave is seen free from the roof's height down to below it, the rays that
        # hit the wall crossing under it. Only from the roof's height: rays through
        # the windows cross the rooms under the roof too (FreeSpace, the lowest ray
        # crossing, bent a Gazebo row_end eave by 1 m that way), and under a roof
        # never seen they are the highest free voxels. In Gazebo at 10 m the space
        # outside every eave was seen free from above the roof down (2026-11-29).
        # 墙根旁的地面没看到时（10 米量程下常见），体素地图说明屋面在那里结束：屋檐外侧从
        # 屋面的高度一直到屋檐下方都确认为空，打到墙上的射线从屋檐下方穿过。只从屋面的高度
        # 算起：透过窗户的射线也会从屋顶下方的房间穿过（FreeSpace 取最低的空射线，Gazebo 中
        # 曾因此把 row_end 的一段屋檐拉歪 1 米），没看到的屋顶下面，最高的空体素就是它们。
        # Gazebo 10 米时，每条屋檐外侧从屋面以上到屋檐以下都确认为空（2026-11-29）。
        voxels = self._update_voxels()
        edges = edge_cells(hm, target.cells, clear_below=voxels.open_down_from)
        eaves = eave_lines(hm, edges, building=target.cells)
        if self.is_row:
            # Outside the survey window the row was only glimpsed past the target
            # unit: fragments seen from there are not reliable eaves.
            # 测绘窗口外的部分只是斜着瞥见，拼出的零碎屋檐不可靠，直接裁掉。
            eaves = clip_to_window(eaves, self.rect, margin=1.0)
        self.eaves = eaves
        g = hm.ground_level
        self.log(f'[house] {len(eaves)} eave(s): '
                 + ', '.join(f'{e.name} ({e.length:.1f} m at {e.height - g:.1f} m)'
                             for e in eaves))
        with open(os.path.join(self.out_dir, 'eaves.json'), 'w', encoding='utf-8') as f:
            json.dump({'ground_level': g, 'eaves': [asdict(e) for e in eaves]}, f, indent=2)
        unit_rect = self._unit_rect() if self.is_row else None
        if self.is_row and unit_rect is None:
            return self._refuse('no unit boundaries to keep the inspection to the target home')
        walls: List[Tuple[float, float]] = []
        if unit_rect is not None:
            walls = self._party_walls()
            eaves = self._unit_eaves(eaves, unit_rect, walls)
        names = matching_gutters(eaves, self.request.sides)
        chosen = [e for e in eaves if names is None or e.name in names]
        if not chosen:
            self.decide_note = (f'no gutter faces {", ".join(self.request.sides)}; found '
                                + ', '.join(e.name for e in eaves))
            return None, None, self.decide_note
        # What is in the way comes from every scan, not only those that measure
        # the house: on tree_front the scans after takeoff and on the way saw
        # most of a bare tree's crown, the survey scans little of it, and the
        # photo legs passed 0.4 m from branches seen. And from the frames in
        # flight (_seen_in_flight). What hides a gutter is
        # judged on the survey's map alone: scans taken before the pose settled
        # can show a roof a metre out, and a viewpoint is given up only for
        # what clearly hides the gutter (OBSTACLE_AVOIDANCE.md, L1).
        seen = self._seen_zones(HeightMap.from_points(merge(aligned), res=0.2,
                                                      ground_level=hm.ground_level))
        sight = surfaces_from_heightmap(hm)
        # A side view, past a crown, is judged on the survey's points themselves
        # (PointSight); where an eave runs into a taller part of the house, on
        # the house alone: on tree_corner a spruce past the corner took the
        # south eave's last photo 1.2 m round it.
        points = PointSight(merge(self._survey_clouds(aligned) or aligned))
        house = surfaces_from_heightmap(hm, keep=target.cells, name='the house')
        s = self.survey
        others = [b.cells for b in self._by_lot(
                      hm, buildings(hm, self.start, min_height=s.min_building_height,
                                    min_area=s.min_building_area, unseen_gap=s.unseen_gap,
                                    open_from=voxels.open_down_from), s.min_building_area)
                  if not (b.cells & target.cells).any()]
        if not self.is_row:
            # Where the roof runs on past an eave's measured end, so may its gutter:
            # photographed as far, or set aside segment by segment (lengthened).
            # So it may where a crown stands over its line, hiding it, within the
            # house's outline as measured (heightmap.runs_on).
            # In a row the eaves end at the party walls on purpose.
            # And where the placed site prior has the house, the roof not seen there
            # goes on as it has it, and under the prior's crowns as under those seen
            # (_prior_on).
            apart = np.any(others, axis=0) if others else None
            # Not where the air on its line was seen free at its height: the height
            # map cannot tell a cell seen through from one not seen (runs_on).

            def free(points):
                return voxels.states(points) == FREE
            seen_on = {e.name: e for e in lengthened(hm, eaves, apart, free=free)}
            prior_house, prior_rest, house_in = self._prior_on(hm)
            over = self._over(hm, seen)
            if prior_rest is not None:
                over = np.fmax(over, prior_rest)
            longer = seen_on if self.full_rect is None else {e.name: e for e in lengthened(
                hm, eaves, apart, over=over,
                within=lambda p: self._outside(self.full_rect, p) <= 0.0,
                house=prior_house, house_in=house_in, free=free,
                farthest=10.0 if prior_house is None else max(10.0, self.full_rect.length))}
            for e in chosen:
                f, g = longer[e.name], seen_on[e.name]
                ends = []
                for p, q, r in ((e.start, f.start, g.start), (e.end, f.end, g.end)):
                    if p == q:
                        continue
                    side = compass(math.degrees(math.atan2(q[1] - p[1], q[0] - p[0])))
                    hid = math.dist(p, q) - math.dist(p, r)
                    why = ('hidden under what stands over it' if prior_house is None else
                           'hidden under what stands over it, or not seen where the site '
                           'prior has the house')
                    ends.append(f'{math.dist(p, q):.1f} m past its {side} end'
                                + (f' ({hid:.1f} m of it {why})' if hid > 0.05 else ''))
                if ends:
                    self.log(f'[house] {e.name}: the roof runs on ' + ' and '.join(ends)
                             + ', beyond where the eave was measured; photographed as far')
            chosen = [longer[e.name] for e in chosen]
        # The rest of the roof's lower edge, where a gutter may hang that was not
        # measured as an eave (heightmap.eave_pieces): its straight pieces are short
        # eaves, photographed as the others or set aside; what is left goes in the
        # report as not inspected. Not for a unit of a row (past its party walls it
        # is the neighbours'), nor when only some sides were asked for. Only where
        # the air over the edge was seen free: under an overhang, the wall's top.
        rest: list = []
        if names is None and not self.is_row:
            measured = list(self.eaves) + chosen
            short = short_eaves(hm, edges, eave_pieces(hm, edges, measured, target.cells,
                                                       clear_below=voxels.open_down_from),
                                measured, target.cells, clear_below=voxels.open_down_from)
            rest = eave_pieces(hm, edges, measured + short, target.cells,
                               clear_below=voxels.open_down_from)
            if short:
                self.log(f"[house] {len(short)} short eave(s) in what is left of the roof's "
                         'lower edge: ' + ', '.join(
                             f'{e.name} ({e.length:.1f} m at {e.height - hm.ground_level:.1f} m)'
                             for e in short))
                self.eaves = list(self.eaves) + short
                with open(os.path.join(self.out_dir, 'eaves.json'), 'w', encoding='utf-8') as f:
                    json.dump({'ground_level': hm.ground_level,
                               'eaves': [asdict(e) for e in self.eaves]}, f, indent=2)
                chosen = chosen + short
        if self._whole is not None and not self.is_row:
            chosen = self._along_the_outline(hm, chosen, rest, voxels)
        # What has not been seen is still an obstacle while photographing: a
        # townhouse row's far ends were only glimpsed from afar, and a way round
        # them through unseen space ran along their walls.
        # 拍照阶段没看到的空间同样是障碍：联排的两端只在远处看过，
        # 穿过未知空间绕行的航线曾贴着它们的墙飞。
        zones = seen + (self._unknown_cells(hm, seen[0].res, seen),)
        flight = self._seen_in_flight(zones, hm.ground_level)
        limits = self._limits(zones + flight)
        # The other buildings, for what a side view must not show: what the
        # survey's map holds of them, and what the frames in flight saw of
        # buildings away from the house (tree_corner's neighbour's front).
        # 别的建筑，侧面视角的照片里不能有：测绘地图里的，加上飞行中看到的、不挨着房屋的建筑。
        apart = [_cell_points(surfaces_from_heightmap(hm, keep=np.any(others, axis=0)))
                 ] if others else []
        near_house = house.inflated(1.0)
        apart += [[p for p in _cell_points(z) if not near_house.contains(*p)]
                  for z in flight if z.name == SEEN_BUILDINGS]
        apart_pts = _edges(np.array([p for ps in apart for p in ps]).reshape(-1, 3))
        apart_pts = np.vstack([apart_pts, self._against(apart_pts, seen, near_house)])
        cfg = self.cfg
        if unit_rect is not None:
            # _unit_eaves has done the ends: past a party wall is the neighbour's.
            # 两端已由 _unit_eaves 处理：共用墙另一侧是邻居家。
            cfg = dataclasses.replace(cfg, end_margin=0.0, wall_margin=0.0, under_margin=0.0)
        planner = Planner(limits, home=self.start)
        here, cur = self._plan_start(pose, planner), tuple(round(float(v), 2) for v in pose[:3])

        def seen_free(p: Tuple[float, float, float]) -> bool:
            # Nothing unseen within the house margin of a side viewpoint.
            return voxels.first_blocked(p, p, limits.margin) is None

        # From above with the gimbal camera where the vehicle has one, but not for a
        # townhouse unit: where its home ends is read on the wall below the gutter,
        # which a photo from above does not show. 有云台相机时从上方拍；联排单元除外：
        # 户界要从水槽下方的墙面读出，从上方拍的照片看不到墙。
        gimbal = self.has_gimbal() and unit_rect is None
        self.gimbal_used = self.has_gimbal()
        self.log('[house] photographing the gutters ' + (
            'from above with the gimbal camera' if gimbal else
            'from the side (no gimbal camera, or a townhouse unit): partly inspected only'))
        view = {'points': points, 'building': [house], 'seen_free': seen_free,
                'others': apart_pts, 'gimbal': gimbal}
        skills, targets, skipped = plan_inspection(chosen, [sight], here, self.start, limits, cfg,
                                                   trees=self._trees_seen(limits), **view)
        if unit_rect is None:
            bearings = {e.name: e.side_bearing_deg for e in chosen}
            whole = dataclasses.replace(cfg, end_margin=0.0, wall_margin=0.0, under_margin=0.0)
            self._plan_photos = lambda t, cur, lim: plan_inspection(
                [Eave(t.gutter, t.start, t.end, t.height, bearings[t.gutter])], [sight], cur,
                self.start, lim, whole, trees=self._trees_seen(lim), **view)
        skills.append(ReturnHome())          # ends at home already: replaces the rest
        if here != cur and not self.survey.seen_free_only:
            # Out of the margin first; seen_free_only, _run_queue does so.
            # 先退出余量；只飞已确认空间时由 _run_queue 退出。
            skills = [GoTo(*p) for p in self._back_out(cur, planner)] + skills
        if unit_rect is not None:
            self._mark_home(targets, walls)
        pieces = self._eave_pieces(hm, rest, target.cells)
        if names is None and not self.is_row:
            pieces += self._outline_stretches(hm, list(self.eaves) + chosen, rest)
            pieces += self._roof_not_seen(hm)
        self.targets, self.skipped = targets, skipped + pieces
        for sk in skipped:
            self.log(f'[house] skipping {sk.label}: {sk.reason}')
        for sk in pieces:
            self.log(f'[house] not inspected, {sk.label}: {sk.reason}')
        self.decide_note = (f'{len(targets)} gutter segment(s) to photograph'
                            + (f', {len(skipped)} skipped' if skipped else '')
                            + (f'; {len(pieces)} stretch(es) of edge not measured, not inspected'
                               if pieces else ''))
        if self.survey.seen_free_only:
            self._queue, self._queue_kind = stops_of(skills), 'inspect'
            return self._run_queue(pose, limits, self.decide_note)
        return skills, limits, self.decide_note

    def _trees_seen(self, limits: Limits, same: float = 0.5) -> np.ndarray:
        """
        Return the points of the voxel map within `same` of the trees' zones in limits.

        What the frames in flight saw of them, for what hides a gutter from the side:
        the scans miss branches that stand apart. In Gazebo (20261220-102811) two of
        tree_corner's spruce stood before a piece of the south gutter that the scans
        said would show whole; half of it did. The frames flown during the survey had
        seen them.
        """
        pts = self.voxels.occupied() if self.voxels is not None else np.empty((0, 3))
        held = np.zeros(len(pts), bool)
        for z in limits.no_fly:
            if isinstance(z, HeightField) and z.name in (SEEN_OTHER, SEEN_BARE):
                held |= self._gaps(z, pts, same) <= same
        return pts[held]

    def _eave_pieces(self, hm: HeightMap, pieces: Sequence[EdgePiece],
                     building: np.ndarray) -> List[Skipped]:
        """
        Return pieces of the roof's lower edge that no eave covers, as not inspected.

        heightmap.eave_pieces, less the short eaves found in them: what is too
        short or broken to plan a photo of (a corner's back, 1.8 m wide, its cells
        turning with it). The report says where they are, so that nobody takes the
        rest of the house for inspected. Each is placed by the side of the house it
        lies on (from the middle of the building's roof) and its height above the
        ground.
        """
        if not pieces:
            return []
        mid = np.mean([hm.center((int(i), int(j))) for i, j in np.argwhere(building)], axis=0)
        out = []
        for k, p in enumerate(pieces, 1):
            at = np.mean(p.points, axis=0)
            side = compass(math.degrees(math.atan2(at[1] - mid[1], at[0] - mid[0])))
            up = p.height - hm.ground_level
            why = (f"{p.length:.1f} m of the roof's lower edge, {up:.1f} m up, on the {side} "
                   'side of the house: too short or broken to measure as an eave and plan a '
                   'photo of; a gutter may hang there')
            out.append(Skipped(f'eave piece {k} of {len(pieces)}', EAVE_PIECES, k, p.start,
                               p.end, why, len(pieces), p.height, points=p.points))
        return out

    def _along_the_outline(self, hm: HeightMap, chosen: Sequence, pieces: Sequence[EdgePiece],
                           voxels: VoxelMap) -> list:
        """Return the eaves to photograph, carried on as far as the outline has them (run_on)."""
        from .outline import run_on, unmeasured
        told = [q for p in pieces for q in p.points]
        longer = run_on(chosen, unmeasured(self.outline, hm, list(self.eaves) + list(chosen),
                                           told, min_length=0.5),
                        lambda points: voxels.states(points) == FREE)
        for e, f in zip(chosen, longer):
            if f.length > e.length + 0.05:
                self.log(f'[house] {e.name}: carried on from {e.length:.1f} m to '
                         f"{f.length:.1f} m, as the home's outline from above has it")
        return longer

    def _roof_not_seen(self, hm: HeightMap, res: float = 0.5) -> List[Skipped]:
        """
        Return the pieces of roof inside the outline marked from above that no scan saw.

        An eave may run there, one not on the outline at that: the main roof's over a
        wing's. The top ring goes to see such roof (_top_stations), and may not get to:
        no place to stand, a station skipped, the survey's limit of stations. Whatever
        the reason, the roof was not seen and the report says where, cell by cell, so
        that nobody takes the gutters under it for inspected (two_storey,
        20261221-193848: 6.9 m of the east gutter neither photographed nor reported).
        A piece under roof_told in all is left: a hole between two scans. What lies
        within roof_rim of a piece is told with it (roof_not_seen).
        """
        if self._whole is None:
            return []
        return roof_not_seen(self.outline.outline, hm, self.survey.seen_fill,
                             self.survey.roof_told, self.survey.roof_rim, res)

    def _outline_stretches(self, hm: HeightMap, eaves: Sequence, pieces: Sequence[EdgePiece]
                           ) -> List[Skipped]:
        """
        Return the stretches of the outline marked from above that nothing accounts for.

        outline.unmeasured: along which no eave was measured or carried on, no gable was
        seen and no piece of edge is reported. On tree_corner in Gazebo (2026-12-19) the
        west eave was measured over 5 to 6 of its 10.7 m, the rest under a spruce, and
        the report said nothing of it: what the depth never saw, only the picture from
        above told of. Not inspected, then, and the report says where.
        """
        if self._whole is None:
            return []
        from .outline import outward, unmeasured
        left = unmeasured(self.outline, hm, eaves, [q for p in pieces for q in p.points])
        out = []
        for k, (a, b, height) in enumerate(left, 1):
            dn, de = outward(a, b)
            side = compass(math.degrees(math.atan2(de, dn)))
            up = height - hm.ground_level
            why = (f"{math.dist(a, b):.1f} m of the home's outline as marked from above, about "
                   f'{up:.1f} m up, facing {side}: no eave was measured there; a gutter may '
                   'hang there')
            out.append(Skipped(f'outline stretch {k} of {len(left)}', OUTLINE_STRETCHES, k,
                               a, b, why, len(left), height))
        return out

    @staticmethod
    def _against(edge: np.ndarray, zones: Sequence, house: HeightField,
                 reach: float = 3.0) -> np.ndarray:
        """
        Return where a crown stands near another building, at that building's eave height.

        A crown by a building may hide some of it, its roof's edge too: on
        tree_corner in Gazebo the spruce, trimmed to the neighbour, hid the
        neighbour's front corner, 2.6 m from the nearest part of it seen, and a
        side view of the west gutter from before the neighbour held their gutter,
        nearer than ours, in the part judged. The middle of each crown cell within
        reach (the tree margin) of an edge point, away from the house, at the
        lowest of the edge points within reach of it: a roof's lowest edge is its
        eave, and of neighbours of two heights the nearer is the one hidden.
        树冠旁边的建筑可能有一部分被它挡住，包括屋面边缘：Gazebo 中 tree_corner 的云杉修剪到贴着
        邻居，挡住了邻居的前角（离看到的最近部分 2.6 米），从邻居前方拍西檐的侧面照片判断区域里
        有邻居的水槽，比我们的更近。离边缘点 reach（树的余量）以内、不挨着房屋的树冠格子，取它
        reach 以内边缘点的最低高度：屋面最低的边就是屋檐；两栋高度不同的邻居，被挡住的是近的那栋。
        """
        if not len(edge):
            return edge
        cells = np.array([p for z in zones if getattr(z, 'name', '') in (SEEN_OTHER, SEEN_BARE)
                          for p in _cell_points(z)]).reshape(-1, 3)
        if not len(cells):
            return cells
        d = np.hypot(cells[:, None, 0] - edge[None, :, 0], cells[:, None, 1] - edge[None, :, 1])
        near = d <= reach
        low = np.where(near, edge[None, :, 2], np.inf).min(axis=1)
        out = [(n, e, float(h)) for (n, e, _), h in zip(cells, low)
               if np.isfinite(h) and not house.contains(n, e, h)]
        return np.array(out).reshape(-1, 3)

    def _party_walls(self) -> List[Tuple[float, float]]:
        """
        Return where the party walls were read, as points on the front.

        One for an end unit (its other end is the row's end), two otherwise.
        Points, not positions along the fitted outline: carried to the back
        along the outline, they landed 1.8 m off in Gazebo (outline 4 deg off).
        返回读出的共用墙位置（正面上的点）。端户只有一面共用墙。用点而不是外接矩形长轴上的
        位置：沿外接矩形搬到背面时，Gazebo 中偏了 1.8 米（矩形方向偏 4 度）。
        """
        r = _long_axis(self.full_rect)
        lo, hi = self._unit_range(r)
        a, b = sorted(self.house.unit, key=lambda p: r.to_uv(p)[0])
        walls = []
        if lo > -r.length / 2 + 1e-6:
            walls.append(tuple(a))
        if hi < r.length / 2 - 1e-6:
            walls.append(tuple(b))
        return walls

    def _home_point(self) -> Tuple[float, float]:
        if self.look is not None:
            return self.look
        return tuple(np.mean(np.array(self.house.unit, float), axis=0))

    def _along_row(self, p, q) -> bool:
        r = _long_axis(self.full_rect)
        length = math.dist(p, q)
        return length > 1e-6 and abs(r.to_uv(q)[0] - r.to_uv(p)[0]) >= 0.5 * length

    def _span(self, p, q, walls):
        """
        Return (a, d, t_home, lower, upper) for the line p -> q.

        Walls and the home's point are carried onto the line square to it (each
        eave's own direction, measured, not the outline's); lower/upper are the
        walls on either side of the home, in metres from p (+-inf: the row's end).
        把共用墙和目标户的参考点垂直投影到这条线上（用屋檐自己的方向，而不是外接矩形的）。
        """
        a = np.array(p, float)
        d = np.array(q, float) - a
        d /= np.linalg.norm(d)
        t_home = float((np.array(self._home_point(), float) - a) @ d)
        tws = [float((np.array(w, float) - a) @ d) for w in walls]
        lower = max([x for x in tws if x < t_home], default=-math.inf)
        upper = min([x for x in tws if x > t_home], default=math.inf)
        return a, d, t_home, lower, upper

    def _unit_eaves(self, eaves, unit_rect: Rectangle, walls):
        """
        Keep the target home's part of each eave, and party_wall_margin past a party wall.

        Ends at the row's end (an end unit's corner) get end_margin instead, as
        every eave end does on a detached house; side gutters across the row are
        kept whole if they are at the home's end. The part past a party wall is
        photographed so the boundary shows; it is judged only if a photo shows
        the boundary there. 保留每条屋檐属于目标户的部分，共用墙外多留 party_wall_margin
        （好让分界出现在照片里，只有照片显示分界在那里时才判断）；整排尽头（端户转角）
        与独立屋一样外延 end_margin；横跨联排的侧面水槽在目标户一端时整条保留。
        """
        m, extra = self.survey.party_wall_margin, self.cfg.end_margin
        across, out = [], []

        def eave(e, a, d, lo, hi):
            p, q = a + d * lo, a + d * hi
            return Eave(e.name, (round(float(p[0]), 3), round(float(p[1]), 3)),
                        (round(float(q[0]), 3), round(float(q[1]), 3)), e.height,
                        e.side_bearing_deg)
        for e in eaves:
            if e.length < 1e-6:
                continue
            if not self._along_row(e.start, e.end):
                across.append(e)
                continue
            a, d, _, lower, upper = self._span(e.start, e.end, walls)
            if min(upper, e.length) - max(lower, 0.0) < 0.3:
                continue                      # not along the target home at all
            lo = max(lower - m, 0.0) if lower > -math.inf else -extra
            hi = min(upper + m, e.length) if upper < math.inf else e.length + extra
            out.append(eave(e, a, d, lo, hi))
        for e in clip_to_window(across, unit_rect, margin=m, across_margin=1.0):
            a = np.array(e.start, float)
            d = (np.array(e.end, float) - a) / e.length
            out.append(eave(e, a, d, -extra, e.length + extra))
        return out

    def _mark_home(self, targets, walls) -> None:
        """
        Tell each photo along the row where the home is and which part is surely its.

        home: the point of the gutter's line square to where the overview photo
        looked (inside the home). claim: the part of the segment between the
        party walls as read (or up to the row's end). 告诉每张沿联排方向的照片：
        目标户在哪里（总览照片正对处），以及按读数确定属于目标户的那一部分。
        """
        for t in targets.values():
            if not self._along_row(t.start, t.end):
                continue                      # across the row: all of it is the home's
            a, d, t_home, lower, upper = self._span(t.start, t.end, walls)
            length = math.dist(t.start, t.end)

            def at(s, a=a, d=d):
                p = a + d * s
                return (round(float(p[0]), 3), round(float(p[1]), 3))
            t.home = at(t_home)
            t.walls = (lower > -math.inf, upper < math.inf)
            ca, cb = max(0.0, lower), min(length, upper)
            t.claim = (at(ca), at(ca)) if cb <= ca else (at(ca), at(cb))
