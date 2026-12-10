---
id: 2026-12-09-a-long-side-on-a-narrow-lot
date: 2026-12-09
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py) on the public scenes and the owner's
    private scene (never committed), its site prior from the town's lidar; Gazebo on
    two_storey, tree_front and the owner's scene
  platform: ideal vehicle, sensor class A+D; X500 quadcopter, PX4 SITL, Gazebo
  sensor: forward and down-looking depth cameras, 10 m range, no noise; a gimbal camera
    1920 x 1080, 69 deg wide
  scene: the owner's house, 13 m wide with its overhangs on a 15 m lot, its long gutters
    0.7 and 1.1 m from the lot's lines, the neighbours' houses 2.7 to 3.4 m from them, a
    chimney on each neighbour's roof
  phase: planning the photos from above
sources:
  commits: []
  runs: [log/eval_m2/20261209-212420, log/eval_m2/20261209-220132/owner_home,
    log/sensor_check/20261209-220808-above7.7]
  cases: []
---

# A long side on a narrow lot

## What happened

Offline, the owner's scene photographed 3 of the house's segments and skipped 8 for want
of a safe viewpoint: the middle three of the south-east long gutter, all three of the
north-west one as measured, and two of a pavilion's gutter at the back. 8.75 m of the
first and 10.5 m of the second went unphotographed.

## Why

A photo from above stood 0.7 to 2 m out from the gutter and 2.7 to 4.7 m above its lip.
Replayed to the decision that planned the photos, every one of those was closed:

- North-west: the lot's line is 0.72 m past the gutter, and the gutter as measured lay
  0.2 m further out than it is. Every viewpoint 0.7 m out or more was off the lot.
- South-east: the neighbour's gable end, 2.7 m away and rising to 8 m, kept the
  buildings' margin of the site prior, 2 m and the prior's error, 1.6 m; and a chimney on
  that roof, 3 to 4.6 m from the viewpoints, kept the trees' margin, 3 m and the error.
  In Ontario's lidar a chimney is left unclassified, as trees, cars and fences are, so
  the prior counts it with the trees. Its margin closed everything below 7.3 m above
  the lip. The north-west neighbour has one too.

Both sides were closed outside the gutter, but not above it, and not higher.

## What changed

- `pathplan.above_viewpoint`: where none of the viewpoints 0.7 to 2 m out and 2.7 to
  4.7 m up is free, the first of those 0.2 and 0.45 m out as well, and up to 7.7 m
  above the lip, lowest first (`AboveConfig.near_outs`, `higher`). Where the usual ones
  are free nothing changes. Not straight above: which side of the gutter the viewpoint
  is on tells the photo's crop which way is out.
- `scripts/sim.sh` flies a scene generated elsewhere as it is, when no public scenario
  has its name: the owner's, whose site prior `sim/scenario.py` would remove.
- The sensor check looks from where it is told (`--view-out`, `--view-above`), to try
  one photo from such a viewpoint.

## Evidence

- Replayed, the owner's flight gets a viewpoint for 7 of the 8: the north-west gutter's
  three 0.2 m out and 6.7 m up, the south-east's three 0.2 m out and 7.7 m up, one of
  the pavilion's 6.2 m up. The other stays under the back yard's crowns.
- Unit test: with the lot's line 0.5 m past the gutter, a viewpoint 0.2 m out, the
  camera 88 deg down; with something tall 2.5 m out, the lowest free one above 4.7 m;
  without the new ones, none.
- Offline, all 16 scenes: the verdicts are those of main. The owner's scene photographs
  10 segments and skips 1; its south-east long gutter is photographed whole, and of the
  north-west one 3.1 m is missed instead of 10.5, the part whose roof was never seen.
  Six public scenes take 2 to 4 more photos from above, of low gutters beside the
  taller block (garage, porch), which were photographed from the side; tree_front's one
  skipped segment is photographed.
- Gazebo (`log/eval_m2/20261209-212420`): two_storey and tree_front pass, 26 of 26
  each. A low gutter photographed from 0.2 m out and 5.2 m up shows its whole bottom
  (bottom shown 1.0) and was judged clean, rightly; one 1.45 m out and 5.75 m up shows
  0.81 of it. Above views went up to 5.8 m there, all judged rightly.
- Gazebo, the sensor check (`log/sensor_check/20261209-220808-above7.7`): debris below
  basic_below_lip's lip photographed from 0.2 m out and 7.7 m up, 89 deg down. The
  gutter is a strip about 20 pixels across, the debris in it plain, and the model
  judged it to need cleaning, with high confidence.
- The owner's scene in Gazebo has not yet reached its photos: once the virtual machine
  paused whole, once a late scan's answer failed the node (the episode of the same
  day), and once (`log/eval_m2/20261209-220132`) the survey's way home from the back
  corner was refused, within 4.5 m of what was taken for a bare crown, and it landed
  with none.

## Lesson

A gutter that faces a close neighbour across a narrow lot has no room outside it, but
the space straight above it is over the drone's own lot, and what closes it there is
margins, which height clears. Looking almost straight down shows the whole channel's
bottom, more than a view from outside does.

The height it costs is set by the site prior's margins, grown by how far off the prior
may be; a chimney among the trees costs most. It is a viewpoint, not a margin, as a prior
is meant to cost. From 7.7 m a pixel is 5.5 mm: the simulated debris, blocks most of a
metre long, is plain there; a few leaves would not be, and real debris is not yet
tried.
