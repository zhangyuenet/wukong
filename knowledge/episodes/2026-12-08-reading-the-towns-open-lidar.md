---
id: 2026-12-08-reading-the-towns-open-lidar
date: 2026-12-08
kind: fix
topic: open-site-data
skills: []
conditions:
  data: real (Ontario's Classified Point Cloud, Open Government Licence - Ontario), two
    surveys of the owner's town, read offline; the tiles and all made of them stay in
    private/
  platform: none (before takeoff)
  sensor: airborne lidar, LAS 1.4 point format 6, COPC, NAD83(CSRS) / UTM, about 30 and
    17 points per square metre
  scene: a suburban street, houses with close neighbours on both long sides, woods
    behind the back yards
  phase: making the site prior before takeoff (wukong_mission/lidar_prior.py)
sources:
  commits: []
  runs: []
  cases: []
---

# Reading the town's open lidar

## What happened

The plan had the owner's town covered by two surveys, one "flown in May 2023", from the
date in its tiles' names, and one in spring 2018, leaves off. Read for the site prior,
neither was quite that:
- the 2023 points' own GPS times put them a month before the date in the tile's name,
  at night, before the leaves came out;
- the 2023 survey classifies ground, buildings and noise, but leaves every tree
  unclassified, with cars, fences, wires and the lawn's own returns;
- the 2018 survey classifies only ground and noise: its houses and trees are one class;
- the house's latitude and longitude, from the owner, lay on its roof: no ground point
  within 2 m.

## Why

The date in a tile's name is not the points' (perhaps the block's or the delivery's);
LAS 1.4 keeps each point's adjusted standard GPS time, which gives the day. What is
classified is each survey's own specification, and the two differ; the files say which
classes they hold. An address's coordinates are the building's, not a place to take off
from.

## What changed

- `lidar_prior` takes the date from the points' GPS times, not from the file name.
- Buildings are the points classified as buildings; trees and the rest are every other
  point standing 0.5 m or more over the ground under it (ground cells' mean, carried in
  under roofs from round them), but noise and water. The lawn's unclassified returns lie
  lower. Next to the owner's house's walls only low things (shrubs, fences, 0.8 to 2.7 m)
  and the spruce at its front corner, over the eave, are left so: no rule was needed to
  keep its gutters clear of tree margins.
- A cloud with no buildings classified is refused: its house would become a tree, with a
  tree's margin, and the prior could not be placed by buildings. The 2018 survey is so.
- The prior is made round a takeoff point given apart from the house, and refused when
  fewer than 5 ground points lie within 1.5 m of it ("is it on a roof?").
- The UTM grid is turned into the local frame by its own north and east at the takeoff
  point, from the projection (about a degree from true north in southern Ontario, close
  to a metre over 50 m), checked against PROJ to 0.1 mm. The datum's difference from the
  satellite fix's, about a metre there, is not corrected (PROJ's own transformation is
  good to a metre only) but counted: position_error 3.5 m, 2.5 m for the fix.

## Evidence

- In 120 m round the house: 2023, about 418,000 points, classes 1, 2, 6, 7, 18; 2018,
  about 237,000, classes 1, 2, 7, 18.
- Unclassified points 0.5 m or more over the ground within a metre of the house's
  building cells: median 0.6 to 1.1 m over the ground; the high ones are the spruce's
  branches, up to 2.6 m over the roof cells they overhang.
- Ground: its height varies by 1.8 m over 100 m, so heights above the takeoff point's
  ground and above the ground under them differ little on this site.

## Lesson

Read a survey's dates from its points, and its classes from what it holds, not from its
name or its program: open lidar of the same place can differ in season and in what is
classified, and a prior that cannot tell a house from a tree must not pretend to.
