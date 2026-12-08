# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""The site prior from an airborne lidar's classified point cloud."""

import math
import os

import numpy as np
import pytest
from wukong_mission.lidar_prior import (heights, local_frame, main, Points, site_prior,
                                        survey_date, takeoff_ground, utm, utm_zone)
from wukong_mission.prior import load_prior

# Reference values from PROJ 9.8 (pyproj 3.8), NAD83(CSRS) / UTM and WGS 84 / UTM.
CASES = [
    # lat, lon, zone, south, easting, northing, convergence (deg), scale
    (43.6532, -79.3832, 17, False, 630378.9953, 4834625.7008, 1.11622, 0.99980909),
    (45.4215, -75.6972, 18, False, 445454.3720, 5030011.8343, -0.49662, 0.99963658),
    (-33.9249, 18.4241, 34, True, 261881.5985, 6243182.3545, 1.438301, 1.00029903),
]
TAKEOFF = (43.6532, -79.3832)
WKT = ('PROJCS["NAD83(CSRS) / UTM zone 17N",GEOGCS["NAD83(CSRS)",DATUM['
       '"NAD83_Canadian_Spatial_Reference_System",SPHEROID["GRS 1980",6378137,298.257222101]],'
       'PRIMEM["Greenwich",0],UNIT["degree",0.0174532925199433]],PROJECTION['
       '"Transverse_Mercator"],PARAMETER["central_meridian",-81],PARAMETER['
       '"scale_factor",0.9996],PARAMETER["false_easting",500000],UNIT["metre",1],'
       'AUTHORITY["EPSG","2958"]]')
# 2023-04-11 05:26:49 UTC in LAS's adjusted standard GPS time
APRIL = 365226427.0


@pytest.mark.parametrize('lat,lon,zone,south,easting,northing,conv,scale', CASES)
def test_utm_and_local_frame_agree_with_proj(lat, lon, zone, south, easting, northing,
                                             conv, scale):
    e, n = utm(np.array([lat]), np.array([lon]), zone, south)
    assert abs(e[0] - easting) < 1e-3 and abs(n[0] - northing) < 1e-3
    frame = local_frame(lat, lon, zone, south)
    assert frame.convergence_deg == pytest.approx(conv, abs=1e-5)
    assert frame.scale == pytest.approx(scale, abs=1e-7)


def test_local_frame_carries_a_point_true_north_and_east():
    """A point 50 m from the takeoff point, bearing 30 deg (PROJ's geodesic), lands there."""
    frame = local_frame(*TAKEOFF, 17)
    e, n = utm(np.array([43.65358973077491]), np.array([-79.38289010073689]), 17)
    north, east = frame.to_local(e, n)
    assert north[0] == pytest.approx(50 * math.cos(math.radians(30)), abs=2e-3)
    assert east[0] == pytest.approx(50 * math.sin(math.radians(30)), abs=2e-3)
    back = frame.to_grid(north, east)
    assert back[0][0] == pytest.approx(e[0], abs=1e-6)
    assert back[1][0] == pytest.approx(n[0], abs=1e-6)


def test_utm_zone_from_wkt():
    assert utm_zone(WKT) == (17, False)
    assert utm_zone('PROJCS["WGS 84 / UTM zone 34S"]') == (34, True)
    with pytest.raises(ValueError):
        utm_zone('GEOGCS["WGS 84"]')


def test_survey_date_from_adjusted_gps_time():
    assert survey_date(np.array([APRIL - 100, APRIL, APRIL + 100]), True) == '2023-04-11'
    assert survey_date(np.array([APRIL]), False) == ''          # GPS week time: no date
    assert survey_date(np.zeros(0), True) == ''


def _site(rng=np.random.default_rng(3), spacing=0.25):
    """
    Points of a site in the local frame: what the prior should make of each.

    Ground sloping up 2 cm a metre to the north, 120 m at the takeoff point; a house
    10 x 8 m round (15, 0), its flat roof 6 m over its ground; a tree 3 m round
    (-10, 10), 8 m over its ground; the lawn's unclassified returns 0.1 m over it; noise,
    water and a withheld return high over the open ground.
    """
    g = np.arange(-20, 20, spacing) + spacing / 2
    n, e = (a.ravel() for a in np.meshgrid(g, g, indexing='ij'))
    ground = 120 + 0.02 * n
    house = (np.abs(n - 15) <= 5) & (np.abs(e) <= 4)
    tree = np.hypot(n + 10, e - 10) <= 3
    parts = [(n[~house], e[~house], ground[~house], 2),
             (n[house], e[house], ground[house] + 6, 6),
             (n[tree], e[tree], ground[tree] + 8, 1),
             (n[~house & ~tree], e[~house & ~tree], ground[~house & ~tree] + 0.1, 1),
             (np.array([-15.0]), np.array([-15.0]), np.array([170.0]), 7),
             (np.array([-15.0]), np.array([-14.0]), np.array([190.0]), 18),
             (np.array([-14.0]), np.array([-15.0]), np.array([121.0]), 9)]
    pts = Points(*(np.concatenate([p[k] if k < 3 else np.full(len(p[0]), p[3])
                                   for p in parts]) for k in range(4)))
    pts.north = pts.north + rng.uniform(-0.05, 0.05, len(pts.north))
    pts.east = pts.east + rng.uniform(-0.05, 0.05, len(pts.east))
    return pts


def test_heights_in_two_layers_above_the_takeoff_ground():
    origin, buildings, other = heights(_site(), radius=20)
    assert origin == (-20.0, -20.0) and buildings.shape == (80, 80)
    cn = origin[0] + (np.arange(80) + 0.5) * 0.5
    ce = origin[1] + (np.arange(80) + 0.5) * 0.5
    n, e = np.meshgrid(cn, ce, indexing='ij')
    inside = (np.abs(n - 15) < 4.8) & (np.abs(e) < 3.8)
    assert np.isfinite(buildings[inside]).all()
    assert not np.isfinite(buildings[(np.abs(n - 15) > 5.3) | (np.abs(e) > 4.3)]).any()
    # the roof 6 m over its ground, which lies 0.3 m over the takeoff point's
    assert np.nanmax(buildings) == pytest.approx(6.0 + 0.02 * 20, abs=0.02)
    crown = np.hypot(n + 10, e - 10) < 2.7
    assert np.isfinite(other[crown]).all()
    assert np.nanmax(other) == pytest.approx(8.0 - 0.02 * 7, abs=0.03)
    # the lawn lies lower than standing; noise and water are left out
    lawn = np.hypot(n + 10, e - 10) > 3.3
    assert not np.isfinite(other[lawn]).any()


def test_a_cloud_without_buildings_is_refused():
    pts = _site()
    pts.cls = np.where(pts.cls == 6, 1, pts.cls)
    with pytest.raises(ValueError, match='buildings'):
        heights(pts, radius=20)


def test_the_takeoff_point_must_be_on_the_ground():
    pts = _site()
    assert takeoff_ground(pts) == pytest.approx(120.0, abs=0.01)
    on_roof = Points(pts.north - 15, pts.east, pts.z, pts.cls)       # takeoff on the house
    with pytest.raises(ValueError, match='ground points within'):
        takeoff_ground(on_roof)


def test_site_prior_says_its_date_and_error():
    pts = _site()
    pts.date = '2023-04-11'
    prior = site_prior(pts, 20, 'test lidar', position_error=3.5)
    assert prior.date == '2023-04-11' and prior.position_error == 3.5
    assert 'positions within 3.5 m' in prior.describe()


def _write(path, pts, frame, gps_time, withheld_high=True):
    laspy = pytest.importorskip('laspy')
    from laspy.vlrs.known import WktCoordinateSystemVlr

    e, n = frame.to_grid(pts.north, pts.east)
    z = pts.z
    cls = pts.cls
    withheld = np.zeros(len(z), dtype=bool)
    if withheld_high:                       # a withheld return, high over open ground
        e, n = np.append(e, e[0]), np.append(n, n[0])
        z, cls = np.append(z, 200.0), np.append(cls, 1)
        withheld = np.append(withheld, True)
    header = laspy.LasHeader(point_format=6, version='1.4')
    header.scales = np.array([0.001, 0.001, 0.001])
    header.offsets = np.array([np.floor(e.min()), np.floor(n.min()), 0.0])
    header.global_encoding.gps_time_type = laspy.header.GpsTimeType.STANDARD
    header.global_encoding.wkt = True
    header.vlrs.append(WktCoordinateSystemVlr(WKT))
    las = laspy.LasData(header)
    las.x, las.y, las.z = e, n, z
    las.classification = cls.astype(np.uint8)
    las.withheld = withheld.astype(np.uint8)
    las.gps_time = np.full(len(z), gps_time)
    las.write(path)


@pytest.mark.parametrize('suffix', ['.las', '.laz'])
def test_main_writes_the_prior_from_tiles(tmp_path, suffix):
    if suffix == '.laz':
        laspy = pytest.importorskip('laspy')
        if not laspy.LazBackend.detect_available():
            pytest.skip('no LAZ backend')
    pts = _site()
    frame = local_frame(*TAKEOFF, 17)
    # two tiles, split north and south of the takeoff point
    south = pts.north < 0
    for name, part in (('a', south), ('b', ~south)):
        _write(str(tmp_path / f'{name}{suffix}'),
               Points(pts.north[part], pts.east[part], pts.z[part], pts.cls[part]), frame,
               APRIL)
    out = tmp_path / 'site'
    tiles = [str(tmp_path / f'a{suffix}'), str(tmp_path / f'b{suffix}')]
    assert main(tiles + ['--at', f'{TAKEOFF[0]},{TAKEOFF[1]}', '--out', str(out),
                         '--radius', '20']) == 0
    import yaml

    with open(out / 'prior.yaml') as f:
        spec = yaml.safe_load(f)['prior']
    assert spec['date'] == '2023-04-11' and spec['position_error'] == 3.5
    assert spec['source'].startswith('airborne lidar: a' + suffix)
    prior = load_prior(spec, str(out))
    expect = heights(pts, radius=20)
    assert prior.origin == expect[0]
    # the same heights as from the points themselves, to the file's millimetre
    np.testing.assert_allclose(prior.buildings, expect[1], atol=2e-3)
    np.testing.assert_allclose(prior.other, expect[2], atol=2e-3)
    assert np.nanmax(prior.other) < 10          # the withheld return left out


def test_main_refuses_tiles_of_two_surveys(tmp_path, capsys):
    pytest.importorskip('laspy')
    pts = _site()
    frame = local_frame(*TAKEOFF, 17)
    _write(str(tmp_path / 'a.las'), pts, frame, APRIL)
    _write(str(tmp_path / 'b.las'), pts, frame, APRIL - 5 * 365 * 86400.0)
    assert main([str(tmp_path / 'a.las'), str(tmp_path / 'b.las'), '--at',
                 f'{TAKEOFF[0]},{TAKEOFF[1]}', '--out', str(tmp_path / 'o')]) == 1
    assert 'different surveys' in capsys.readouterr().err
    assert not os.path.exists(tmp_path / 'o')
