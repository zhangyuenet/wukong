# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The site prior from an airborne lidar's classified point cloud (docs/PLAN.md M4, step 6).

    python3 -m wukong_mission.lidar_prior TILE.laz [TILE.laz ...] --at LAT,LON --out DIR

reads the points round the takeoff point (latitude and longitude, WGS 84, as a
satellite fix gives them) from tiles of one survey (LAS or LAZ, COPC or not, on a UTM
grid, as Ontario's Classified Point Cloud is), and writes the site prior
(wukong_mission.prior) to DIR: prior.npz, its height grids, and prior.yaml, the map's
`prior:` section. What is fetched for the owner's address stays in private/ (PLAN.md
section 10).

The grids are those of the prior: 0.5 m cells in the local frame, north and east of the
takeoff point, heights above its ground; in each cell the highest point of its layer,
as the prior keeps a lidar's surface:
  - buildings: the points classified as buildings (ASPRS class 6);
  - trees and the rest: every other point standing 0.5 m or more above the ground
    under it, but noise and water. In Ontario's tiles trees are left unclassified with
    cars, fences and wires, so they cannot be told apart, and need not be: all of them
    are kept away from with the trees' margin. The lawn's returns, unclassified too, lie
    lower.
A cloud with no building points is refused: its houses could not be told from its trees,
and the house to inspect would become a tree (the 2018 leaves-off survey of the owner's
town is so).

The grid of a UTM zone is not the local frame: its north is turned from true north by
the meridian convergence (about a degree in southern Ontario, close to a metre over
50 m), and its metres are scaled (by up to 0.04 percent). Each point is carried into the
local frame by the grid's own north and east at the takeoff point, worked out from the
projection. The survey's datum, NAD83(CSRS), and WGS 84 differ by about a metre in
southern Ontario (PROJ's transformation EPSG:1946, itself good to a metre only, its plate
motion left out); it is not corrected, and is counted in the prior's position_error, with
the satellite fix's error.
"""

import argparse
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import math
import os
import re
import sys
from typing import List, Optional, Sequence, Tuple

import numpy as np
from wukong_mission.prior import save_heights, SitePrior, spec_of

RES = 0.5                   # m, the prior's cells
GROUND = 2                  # ASPRS classes
BUILDING = 6
IGNORED = (7, 9, 18)        # low noise, water, high noise
# Lower above the ground under it is not standing: the lawn's unclassified returns. The
# prior's zones start higher still (prior.MIN_HEIGHT).
STANDING = 0.5              # m
# The takeoff point's ground: the ground points within this of it.
TAKEOFF_GROUND = 1.5        # m
MIN_GROUND_POINTS = 5
# How far off the whole prior may lie: the takeoff point's satellite fix (SitePrior's
# 2.5 m) and the datum's metre (module docstring).
POSITION_ERROR = 3.5        # m
# Tiles of one survey: their points' dates lie within this of each other.
SURVEY_DAYS = 90

# GRS80, the ellipsoid of NAD83(CSRS); WGS 84's differs by 0.1 mm at most here.
A = 6378137.0
F = 1 / 298.257222101
K0 = 0.9996                 # UTM's scale on its central meridian
FALSE_EASTING = 500000.0
FALSE_NORTHING_SOUTH = 10000000.0


# -- the grid of a UTM zone ---------------------------------------------------------------

def utm(lat: np.ndarray, lon: np.ndarray, zone: int, south: bool = False
        ) -> Tuple[np.ndarray, np.ndarray]:
    """
    Return (easting, northing) in metres of (lat, lon) in degrees on a UTM zone's grid.

    The transverse Mercator projection by Krueger's series to the fourth order of n
    (Karney 2011, eq. 7 to 11 and 35), good to well under a millimetre within a zone.
    """
    n = F / (2 - F)
    a_rect = A / (1 + n) * (1 + n ** 2 / 4 + n ** 4 / 64)
    alpha = (n / 2 - 2 * n ** 2 / 3 + 5 * n ** 3 / 16 + 41 * n ** 4 / 180,
             13 * n ** 2 / 48 - 3 * n ** 3 / 5 + 557 * n ** 4 / 1440,
             61 * n ** 3 / 240 - 103 * n ** 4 / 140,
             49561 * n ** 4 / 161280)
    phi = np.radians(np.asarray(lat, dtype=float))
    dlam = np.radians(np.asarray(lon, dtype=float) - (6 * zone - 183))
    c = 2 * math.sqrt(n) / (1 + n)
    t = np.sinh(np.arctanh(np.sin(phi)) - c * np.arctanh(c * np.sin(phi)))
    xi1 = np.arctan2(t, np.cos(dlam))
    eta1 = np.arctanh(np.sin(dlam) / np.sqrt(1 + t ** 2))
    xi, eta = xi1.copy(), eta1.copy()
    for j, a in enumerate(alpha, start=1):
        xi = xi + a * np.sin(2 * j * xi1) * np.cosh(2 * j * eta1)
        eta = eta + a * np.cos(2 * j * xi1) * np.sinh(2 * j * eta1)
    easting = FALSE_EASTING + K0 * a_rect * eta
    northing = K0 * a_rect * xi + (FALSE_NORTHING_SOUTH if south else 0.0)
    return easting, northing


@dataclass(frozen=True)
class LocalFrame:
    """
    The takeoff point's local frame on a UTM grid.

    origin is the takeoff point's (easting, northing); north and east are the grid's
    (easting, northing) metres of one metre true north and true east of it: turned by
    the meridian convergence, scaled by the projection's scale.
    """

    origin: Tuple[float, float]
    north: Tuple[float, float]
    east: Tuple[float, float]

    @property
    def convergence_deg(self) -> float:
        """Return the angle from true north to the grid's north, clockwise, in degrees."""
        return -math.degrees(math.atan2(self.north[0], self.north[1]))

    @property
    def scale(self) -> float:
        return math.hypot(*self.north)

    def to_local(self, easting: np.ndarray, northing: np.ndarray
                 ) -> Tuple[np.ndarray, np.ndarray]:
        """Return (north, east) in metres from the takeoff point of grid points."""
        de = np.asarray(easting, dtype=float) - self.origin[0]
        dn = np.asarray(northing, dtype=float) - self.origin[1]
        (ne, nn), (ee, en) = self.north, self.east
        det = ne * en - ee * nn
        return (de * en - dn * ee) / det, (dn * ne - de * nn) / det

    def to_grid(self, north: np.ndarray, east: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Return (easting, northing) of points (north, east) of the takeoff point."""
        north, east = np.asarray(north, dtype=float), np.asarray(east, dtype=float)
        return (self.origin[0] + north * self.north[0] + east * self.east[0],
                self.origin[1] + north * self.north[1] + east * self.east[1])


def local_frame(lat: float, lon: float, zone: int, south: bool = False) -> LocalFrame:
    """Return the local frame at (lat, lon), in degrees, on a UTM zone's grid."""
    e2 = F * (2 - F)
    phi = math.radians(lat)
    w = math.sqrt(1 - e2 * math.sin(phi) ** 2)
    meridian = A * (1 - e2) / w ** 3                # m of a radian of latitude
    parallel = A / w * math.cos(phi)                # m of a radian of longitude
    d = 1e-6                                        # rad: 6 m, central differences

    def step(dlat: float, dlon: float) -> Tuple[float, float]:
        la = np.array([lat + math.degrees(dlat), lat - math.degrees(dlat)])
        lo = np.array([lon + math.degrees(dlon), lon - math.degrees(dlon)])
        e, n = utm(la, lo, zone, south)
        return float(e[0] - e[1]), float(n[0] - n[1])

    e0, n0 = utm(np.array([lat]), np.array([lon]), zone, south)
    de, dn = step(d, 0.0)
    north = (de / (2 * d * meridian), dn / (2 * d * meridian))
    de, dn = step(0.0, d)
    east = (de / (2 * d * parallel), dn / (2 * d * parallel))
    return LocalFrame((float(e0[0]), float(n0[0])), north, east)


def utm_zone(wkt: str) -> Tuple[int, bool]:
    """Return the UTM zone and whether it is southern from a point cloud's WKT."""
    m = re.search(r'UTM zone (\d{1,2})\s*([NS])', wkt)
    if not m:
        raise ValueError('only points on a UTM grid are read; the file says: '
                         + (wkt[:120] or 'no coordinate system'))
    return int(m.group(1)), m.group(2) == 'S'


# -- the survey's date --------------------------------------------------------------------

GPS_EPOCH = datetime(1980, 1, 6, tzinfo=timezone.utc)
ADJUSTED = 1e9              # s: LAS's adjusted standard GPS time is GPS time less this
LEAP_SECONDS = 18           # GPS time less UTC since 2017


def survey_date(gps_time: np.ndarray, adjusted: bool) -> str:
    """
    Return the date (UTC) the points were taken, from their GPS times; '' if unknown.

    LAS 1.4 keeps adjusted standard GPS time when its global encoding says so; the
    older GPS week time does not give a date. Ontario's tile names carry a date too, but
    it is not the points': a tile of the owner's town named for a day in May was flown a
    month earlier, before the leaves came out.
    """
    if not adjusted or not len(gps_time):
        return ''
    t = float(np.median(gps_time)) + ADJUSTED - LEAP_SECONDS
    return (GPS_EPOCH + timedelta(seconds=t)).date().isoformat()


# -- reading the points -------------------------------------------------------------------

@dataclass
class Points:
    """Points of a cloud in the local frame: north, east, height (the file's), class."""

    north: np.ndarray
    east: np.ndarray
    z: np.ndarray
    cls: np.ndarray
    date: str = ''


def read_points(paths: Sequence[str], lat: float, lon: float, radius: float,
                chunk: int = 2_000_000) -> Points:
    """
    Read the points within radius metres of (lat, lon), each way, from tiles of one survey.

    A COPC file is queried for the square's bounds; any other LAS or LAZ file is read
    through in chunks. Withheld points are left out.
    """
    import laspy                    # only here: the rest of the package does without it

    parts: List[Points] = []
    zone = None
    dates = []
    for path in paths:
        with laspy.open(path) as f:
            header = f.header
            wkt = ''
            for vlr in list(header.vlrs) + list(getattr(header, 'evlrs', None) or []):
                if getattr(vlr, 'record_id', None) == 2112:
                    wkt = vlr.string
            this = utm_zone(wkt)
            if zone is not None and this != zone:
                raise ValueError(f'{path}: UTM zone {this}, not {zone} as the other tiles')
            zone = this
            frame = local_frame(lat, lon, *zone)
            corners = frame.to_grid(np.array([-1, -1, 1, 1]) * radius,
                                    np.array([-1, 1, -1, 1]) * radius)
            lo = (corners[0].min() - 1.0, corners[1].min() - 1.0)
            hi = (corners[0].max() + 1.0, corners[1].max() + 1.0)
            adjusted = bool(int(header.global_encoding.gps_time_type))
            copc = any(getattr(v, 'user_id', '') == 'copc' for v in header.vlrs)
        if copc:
            with laspy.CopcReader.open(path) as r:
                found = [r.query(laspy.copc.Bounds(mins=np.array(lo), maxs=np.array(hi)))]
        else:
            found = []
            with laspy.open(path) as f:
                for p in f.chunk_iterator(chunk):
                    x, y = np.asarray(p.x), np.asarray(p.y)
                    keep = (x >= lo[0]) & (x <= hi[0]) & (y >= lo[1]) & (y <= hi[1])
                    if keep.any():
                        found.append(p[keep])
        for p in found:
            if not len(p):
                continue
            keep = ~np.asarray(p.withheld, dtype=bool)
            north, east = frame.to_local(np.asarray(p.x)[keep], np.asarray(p.y)[keep])
            inside = (np.abs(north) <= radius) & (np.abs(east) <= radius)
            gps = np.asarray(p.gps_time)[keep][inside]
            parts.append(Points(north[inside], east[inside], np.asarray(p.z)[keep][inside],
                                np.asarray(p.classification)[keep][inside]))
            date = survey_date(gps, adjusted)
            if date:
                dates.append(date)
    if not parts:
        return Points(*(np.zeros(0),) * 4)
    days = sorted(datetime.fromisoformat(d) for d in dates)
    if days and (days[-1] - days[0]).days > SURVEY_DAYS:
        raise ValueError(f'the tiles are of different surveys ({days[0].date()} and '
                         f'{days[-1].date()}): read one survey at a time')
    return Points(np.concatenate([p.north for p in parts]),
                  np.concatenate([p.east for p in parts]),
                  np.concatenate([p.z for p in parts]),
                  np.concatenate([p.cls for p in parts]),
                  max(set(dates), key=dates.count) if dates else '')


# -- the prior's grids --------------------------------------------------------------------

def _cells(points: Points, origin: Tuple[float, float], shape: Tuple[int, int],
           res: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    i = np.floor((points.north - origin[0]) / res).astype(int)
    j = np.floor((points.east - origin[1]) / res).astype(int)
    ok = (i >= 0) & (i < shape[0]) & (j >= 0) & (j < shape[1])
    return i, j, ok


def _highest(z: np.ndarray, i: np.ndarray, j: np.ndarray, shape: Tuple[int, int]
             ) -> np.ndarray:
    grid = np.full(shape, -np.inf)
    np.maximum.at(grid, (i, j), z)
    return np.where(np.isfinite(grid), grid, np.nan)


def fill_gaps(grid: np.ndarray) -> np.ndarray:
    """Return grid with its nan cells filled, ring by ring, by the mean of their neighbours."""
    out = np.array(grid, dtype=float)
    rows, cols = out.shape
    for _ in range(rows + cols):
        gap = np.isnan(out)
        if not gap.any() or gap.all():
            break
        val = np.pad(np.where(gap, 0.0, out), 1)
        known = np.pad((~gap).astype(float), 1)
        total = sum(val[a:a + rows, b:b + cols] for a in range(3) for b in range(3))
        count = sum(known[a:a + rows, b:b + cols] for a in range(3) for b in range(3))
        new = gap & (count > 0)
        out[new] = total[new] / count[new]
    return out


def ground_heights(points: Points, origin: Tuple[float, float], shape: Tuple[int, int],
                   res: float = RES) -> np.ndarray:
    """
    Return the ground's height under each cell: its ground points' mean, gaps filled.

    Under a roof, or under trees that let no pulse through, there are no ground points:
    the cells round them are carried in (fill_gaps).
    """
    i, j, ok = _cells(points, origin, shape, res)
    g = ok & (points.cls == GROUND)
    total = np.zeros(shape)
    count = np.zeros(shape)
    np.add.at(total, (i[g], j[g]), points.z[g])
    np.add.at(count, (i[g], j[g]), 1.0)
    with np.errstate(invalid='ignore', divide='ignore'):
        grid = np.where(count > 0, total / count, np.nan)
    if not np.isfinite(grid).any():
        raise ValueError('no ground points round the takeoff point')
    return fill_gaps(grid)


def takeoff_ground(points: Points, reach: float = TAKEOFF_GROUND,
                   min_points: int = MIN_GROUND_POINTS) -> float:
    """Return the ground's height at the takeoff point: its ground points' median nearby."""
    g = points.cls == GROUND
    d = np.hypot(points.north[g], points.east[g])
    near = d <= reach
    if near.sum() < min_points:
        nearest = f'{float(d.min()):.1f} m' if len(d) else 'none'
        raise ValueError(f'{int(near.sum())} ground points within {reach:g} m of the takeoff '
                         f'point (nearest {nearest}): is it on a roof, under a tree, or '
                         'off the tiles?')
    return float(np.median(points.z[g][near]))


def heights(points: Points, radius: float, res: float = RES
            ) -> Tuple[Tuple[float, float], np.ndarray, np.ndarray]:
    """
    Return the prior's grids: origin (north, east), buildings, and trees and the rest.

    radius metres of the takeoff point each way; heights above the takeoff point's
    ground, nan where nothing of the layer stands.
    """
    if not np.any(points.cls == BUILDING):
        raise ValueError('no points classified as buildings: houses could not be told '
                         'from trees')
    cells = int(math.ceil(2 * radius / res))
    shape = (cells, cells)
    origin = (-cells * res / 2, -cells * res / 2)
    ground = ground_heights(points, origin, shape, res)
    z0 = takeoff_ground(points)
    i, j, ok = _cells(points, origin, shape, res)
    b = ok & (points.cls == BUILDING)
    buildings = _highest(points.z[b] - z0, i[b], j[b], shape)
    kind = points.cls
    rest = ok & (kind != BUILDING) & (kind != GROUND) & ~np.isin(kind, IGNORED)
    rest &= points.z - ground[np.clip(i, 0, cells - 1), np.clip(j, 0, cells - 1)] >= STANDING
    other = _highest(points.z[rest] - z0, i[rest], j[rest], shape)
    return origin, buildings, other


def site_prior(points: Points, radius: float, source: str,
               position_error: float = POSITION_ERROR, res: float = RES) -> SitePrior:
    """Return the site prior of points read round the takeoff point (read_points)."""
    origin, buildings, other = heights(points, radius, res)
    return SitePrior(origin=origin, res=res, buildings=buildings, other=other, source=source,
                     date=points.date, position_error=position_error)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('tiles', nargs='+', help='LAS or LAZ tiles of one survey')
    ap.add_argument('--at', required=True,
                    help='the takeoff point: LAT,LON in degrees (WGS 84)')
    ap.add_argument('--out', required=True, help='directory for prior.npz and prior.yaml')
    ap.add_argument('--radius', type=float, default=40.0,
                    help='metres round the takeoff point, each way (default 40)')
    ap.add_argument('--position-error', type=float, default=POSITION_ERROR,
                    help=f'how far off the prior may lie, m (default {POSITION_ERROR:g})')
    ap.add_argument('--source', default='',
                    help="what the data is and its attribution (default: the tiles' names)")
    args = ap.parse_args(argv)
    try:
        lat, lon = (float(v) for v in args.at.split(','))
    except ValueError:
        ap.error(f'--at must be LAT,LON, got {args.at!r}')
    source = args.source or ('airborne lidar: '
                             + ', '.join(os.path.basename(t) for t in args.tiles))
    try:
        points = read_points(args.tiles, lat, lon, args.radius)
        prior = site_prior(points, args.radius, source, args.position_error)
    except ValueError as e:
        print(f'lidar_prior: {e}', file=sys.stderr)
        return 1
    import yaml

    os.makedirs(args.out, exist_ok=True)
    save_heights(os.path.join(args.out, 'prior.npz'), prior.origin, prior.res,
                 prior.buildings, prior.other)
    with open(os.path.join(args.out, 'prior.yaml'), 'w') as f:
        yaml.safe_dump({'prior': spec_of(prior, 'prior.npz')}, f, sort_keys=False)
    print(f'{len(points.z)} points; {prior.describe()}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
