---
id: 2026-12-03-eave-behind-a-conifer
date: 2026-12-03
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation (Gazebo runs and their decisions replayed, offline raycast runs)
  platform: X500 quadcopter, PX4 SITL
  sensor: forward-looking depth camera, level, 10 m depth range, every 4th pixel; a level
    photo camera, 69 deg wide, 1920 pixels; 2 m kept from buildings, 3 m from trees
  scene: tree_corner (a two-storey hipped house; a narrow conifer against the front wall
    near the west corner, 1.1 m above the eave; a spruce twice the ridge's height in
    front of the corner, before the 3.5 m gap to a neighbour)
  phase: measuring the eaves after the survey, choosing photo viewpoints
sources:
  commits: []
  runs: [log/eval_m2/20261201-231247/tree_corner, log/eval_m2/20261202-002615/tree_corner,
    log/eval_m2/20261202-120732/tree_corner, log/eval_m2/20261202-152746/tree_corner,
    log/eval_m2/20261202-235457/tree_corner, log/eval_m2/20261203-003824,
    log/eval_m2/20261203-013311/tree_corner, log/eval_m2/20261203-023730/tree_corner,
    log/eval_m2/20261203-030739]
  cases: []
---

# The eave behind a conifer

## What happened

In every Gazebo flight of `tree_corner` the west end of the front (south) eave went
unphotographed, 1.4 to 3.5 m of it. A narrow conifer stands against the front wall there,
rising above the eave, and a spruce stands in front of the corner.

## Why

Three things, in different flights:

- **The eave stopped at the conifer.** An eave is traced where the roof ends in a drop.
  In front of the conifer there is no drop: the crown is higher than the roof's edge. In
  four of five flights the eave ended at the conifer or soon after, 1.8 to 3.8 m short of
  the corner. The existing rule that carries an eave's end to the corner where the next
  eave meets it reached only 1.5 m.
- **No viewpoint.** In the one flight that measured the eave whole, every viewpoint in
  front of its last segment lay in the spruce's 3 m margin. From further along the eave
  the spruce was in the way on the height map, which stands everything seen from the
  ground up to its top. The scene's branches, whorls with gaps between them, hid little
  of it from there.
- **The spruce taken for a taller wing.** An eave that runs into a taller part of the
  house is photographed 1.2 m further, up to the wall. The 16 m spruce just past the
  corner counted as one, and the last segment's middle moved onto the corner.

## What changed

- An eave's end is carried to its corner from up to 4 m away when, all the way, the roof
  goes on at the eave's height just inside (gaps in the data up to 1 m allowed) and
  nothing of the building stands just outside (`heightmap._hidden`). A wing of the house
  standing out there stops it.
- When no front viewpoint works, viewpoints 2 to 6 m along the eave are tried, and the
  one that sees most of seven points along the segment is taken if it sees three of them
  (`pathplan.side_viewpoint`). Whether a point is hidden is judged on the survey's points
  themselves: a ray is blocked only by a 0.25 m voxel holding one (`PointSight`). Space
  with no point, unknown space too, is transparent.
- A side viewpoint must have been seen free out to the house margin. A Gazebo flight
  with side views took one in front of the neighbour, whose front no scan had
  looked at: unseen, it was no no-fly zone and hid nothing from the prediction. The drone
  came 1.8 m from it (true poses). The survey's high ring comes as near the neighbour's
  unseen front at times, on main too (1.8 m in `20261202-152746`).
- A point along the segment counts as seen only if the line to it keeps the house margin
  from every other building. Side views also reached the gutter facing the neighbour
  across the 3.5 m gap, looking along the gap from in front of the houses and from
  behind them. The neighbour's gutter, 2.3 m across, lay close to the line, fell inside
  the judged part of the photo and was judged as ours, twice (`INTRUDED`); one view from
  behind reported a clean gutter dirty. That gutter is left for a viewpoint designed for
  it.
- Only the house itself can be a taller wing.

## Evidence

- Unit tests: a crown in front of an eave near its corner, the eave carried there; a wing
  standing out instead, not; 0.6 m of roof unseen on the way carried over, 1.4 m not. A
  crown's margin over every front viewpoint, the segment photographed from further along;
  with branches seen all along in front, given up. Rays between two whorls pass on the
  points and are blocked on the height map. A 12 m crown past the corner is no taller wing.
- All five Gazebo flights of `tree_corner`, measured again: the front eave reaches its
  corner in each (it stopped 1.8 to 3.8 m short in four).
- Every recorded house flight makes the same decisions but one, whose false eave (from a
  scan the alignment turned 10 degrees) now gets one photo from the side; offline the
  six house scenes at both depth ranges fly exactly as before. Gazebo: two_storey 26 of
  26.
- Offline, `tree_corner` photographs the whole south eave (1.27 m missed before); its
  gutter facing the neighbour is skipped, as before.
- Gazebo at 10 m with Claude judging: the south eave's west end photographed in four of
  eight flights at the stages of the change (none of five before), judged right in
  three. In the last (`20261203-030739`) every south segment is right, 23 of 26 in all;
  what is left is the gutter facing the neighbour. In the others: a gap in the roof
  data (allowed for since), a prediction of 3 of 7 points where the scene shows 6 (the
  threshold is 3 of 7 since), or the eave not measured there at all. `tree_front`
  missed nothing for the first time (`20261203-003824`, 25 of 25), the east part of its
  front gutter, behind a bare tree, seen from the side.

## Lesson

A 2.5D height map is the right model of a roof and the wrong one of a crown. Asked
whether something hides a view, it closes every gap under a branch. The points
themselves answer that question better, with unknown space left transparent. Keep the
height map for what may be flown through, where unknown must count as solid.

Unknown space may be transparent to the prediction only near what has been looked at.
A viewpoint moved out to where nobody looked can have a whole building beside it that
neither the planner nor the prediction knows of. Ask that the space round a new kind of
viewpoint was seen, before trusting what is predicted from it. And what a photo shows
is not only what is predicted to be in view: a line of sight that passes close to
another building brings that building's gutter into the picture, to be judged as ours.

An eave is where the roof ends, not where something stops being seen in front of it.
Where the outside is taken by something that is not the building, and the roof goes on
behind it, the edge goes on too, up to the corner that the next eave fixes.
