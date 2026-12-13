# Obstacle avoidance: the record of steps 1 to 3

This is an archive; it is not added to. Until 2026-12-12
[OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md) kept, in section 8, item 1 and in section 9,
steps 1 to 3, an entry for each change: what was built, the flights and replays that
checked it, and what was tried and dropped. Those entries are here word for word. The
design document now keeps the rules they led to and where each step stands.

Section numbers, layers (L0 to L5) and decision numbers in these entries refer to
OBSTACLE_AVOIDANCE.md; "section 9, step 3" and "the entry above" refer to this file.
Changes since 2026-12-04 are described in their pull requests and, where they taught
something, in knowledge episodes ([KNOWLEDGE.md](KNOWLEDGE.md)); the project's own log until
2026-12-12 is [PLAN_LOG.md](PLAN_LOG.md).

## Section 8, item 1: the 10 m range on M2 and M3 (2026-11-25 to 2026-11-30)

1. **Impact of the 10 m range on M2 and M3** (tried offline on 2026-11-25):
   - The look-around above the takeoff point cannot see a house 12 m away: changed to move
     forward 3 m at a time in the direction the nose pointed before takeoff (the operator
     puts the drone down facing the house) and look again; if something is seen in the
     corridor ahead, do not move forward.
   - With the camera level and the drone at 6 m high, the ground cannot be seen: changed to
     use the ground at the takeoff point when the ground is not seen.
   - The ground outside the foot of the wall is not seen, the outside of the roof surface's
     edge is "not seen" rather than "lower", and the eave cannot be recognized: use rays
     that hit the wall and pass low outside the eave as evidence (`clear_below` in
     `edge_cells`, used only to recognize eaves, not to clear routes). From 2026-11-28 the
     voxel map is used: the column outside the eave must be confirmed free from above all
     the way down to below the eave. Looking only at the lowest free cell is not enough:
     the depth camera can see in through windows and doors, and in Gazebo rays through a
     window cross the room under the roof 0.2 m above the floor; taking evidence that way
     (as `FreeSpace` also does) pulls the eave off by 1 m; the 1.4 m shortfall at the hip
     corner of row_end in the 11-25 run may also have this cause (not rechecked). It has
     also been used all along with the 18.5 m range (replaying 58 Gazebo runs, the results
     were the same as without it). Changed 2026-11-29 after code review: "from above" used
     to count from the highest free voxel in the column (`VoxelMap.open_down_to`, deleted);
     when the roof was not seen and there were only rays through windows, the highest free
     voxel was in the room, and the roof surface seen next to it was wrongly judged to end
     there; now it counts down from the height of the roof surface next to it
     (`VoxelMap.open_down_from`, the same as for merging a townhouse row).
   - **Townhouse rows at 10 m** (2026-11-28): from the front only the front slope is seen,
     from the back only the back slope; the strip along the ridge is more than 10 m away
     from both sides, so the row is split into a front piece and a back piece. The "target
     building" was only the piece near the takeoff point: its highest point too low
     (row_middle 6.8 m, actually 8.5 m), its outline only up to the ridge, and the stations
     on the back fell inside the house. Changed (section 9, step 3, the 2026-11-28 evening
     entry): pieces separated only by cells not seen count as one building; before
     crossing the roof, first take a look from above the roof surface already seen. Now
     the roof can be seen in full and the back stations are outside the house, but **the
     far eave is still not measured accurately**: at 10 m the high ring is 8 m from the
     outline and 1.1 m above the highest point, and can see only 29° down; the outline is
     also short because the strip outside the eave is not seen, so the far eave is often
     outside the field of view. It should be seen from below by the low ring, and the far
     low ring has to descend 5–6 m on a slope behind the house: the forward camera, after
     hovering and turning to descend, cannot see close below the body, so the stretch was
     often judged "seen but still not confirmed free" and skipped. As a result the north
     eave of row_middle was measured 0.5 m too high and 1.3 m too far in, and the photos
     missed it. The 11 m eave at the east end of row_end was once seen for only 3.6 m, for
     another reason (fixed): the four stations at the east end (two in the high ring, two
     in the low ring) all fell inside "house not seen", and the planner had no route. A
     row is treated as possibly extending 15 m beyond the part seen (`row_extension`), and
     so is an end unit; at 10 m the ground beyond the east end is not seen, so those cells
     always counted as house. Now the row no longer extends at the end where the target
     unit is the end of the whole row; see section 9, step 3, the second 2026-11-28
     evening entry. Why the far low ring could not descend was found on 2026-11-29: it was
     not that the camera could not see below the body, but that the space swept on a slope
     is about 1.3 m lower than the route: with a 10 m range, a 20° slope can descend only
     about 3 m before stopping (section 4, L2 "Swept space on a slope is lower"); turning
     from a hover and descending directly, it cannot descend at all. Changed (section 9,
     step 3, the 2026-11-29 entry): the slope is made gentler for the range (18.1° at
     10 m), a slope not yet confirmed free is preceded by 3.5 m of level flight, and a
     stretch that is too steep has more ways to gain horizontal distance. Offline at 10 m
     all six scenarios pass, the row_middle north eave 12.5 m, 5.4 m high (true 5.4 m);
     Gazebo at 10 m row_middle 8/8, row_end 12/12. Detached houses in Gazebo at 10 m
     (2026-11-29): basic, clean, rotated pass, two_storey did not: scan alignment turned a
     scan with few wall points about 8° the wrong way, adding a false eave. Fixed on
     2026-11-30 together with a second cause of false eaves at 10 m (section 9, step 3,
     the 2026-11-30 entry): in Gazebo at 10 m all six scenarios now pass (five in
     `20261130-175102`, two_storey twice in `-184737` and `-185856`). The owner then made
     10 m the default (`geometry.DEPTH_RANGE`, 2026-11-30); `WUKONG_DEPTH_RANGE=18.5`
     (`mission_check.py --depth-range 18.5`, `DEPTH_RANGE=18.5 ./scripts/eval_m2.sh`)
     runs the old range. The first round at the default failed both townhouse rows
     (section 9, step 3, the 2026-11-30 (2) entry): **rows at 10 m are not yet reliable**,
     each passed 4 of the last 5 Gazebo runs.

## Section 9, steps 1 to 3 (2026-11-25 to 2026-12-03)

1. Try the 10 m range (section 8, item 1, 2026-11-25): the preparation that does not depend
   on the range is done (when the house is not seen, move forward and look again, and the
   space each step sweeps must be confirmed free in the voxel map; when the ground is not
   seen, use the ground at the takeoff point); the problem it exposed is that M3's scan
   depends on a long range, so the switch is postponed to step 3.
2. Acceptance first: tree scenes, the minimum distance and completion rate checks in
   `evaluate.py`, and for each scenario a list of the gutters expected to be photographed
   and expected to be skipped. This way both risk-taking and over-conservatism are
   measured from the start.
   - Done (2026-12-01; `sim/trees.py`): trees in the scene generator (YAML `trees:`):
     spruce (whorls of drooping branches, down to the ground), columnar conifer (dense,
     against a wall), deciduous (bare branches forking down to 3 cm twigs) and a street
     light, every part a box; branches can be trimmed back to a building's outline.
     `sim/raycast.py` hits tree boxes with a slab test (as triangles they would make every
     render several times slower; a test shows both give the same depth) and leaves them
     out of `load_triangles`, so the six house scenes render exactly as before. Each tree
     scene states in advance which target segments can be photographed
     (`trees.expectation`, written into truth.json at generation): from a viewpoint 2 m from
     every building and 3 m from every tree's envelope (an upright cylinder round the trunk
     holding every branch: under a crown is crown, L1), with the drone's camera limits and
     shifts up to 3 m along the eave, at least 80% of the segment's lip in view, branches
     hiding what they hide but their gaps not. `evaluate.py`: a "skip" segment need not be
     photographed, but the report must say it was not inspected (`UNEXPLAINED` otherwise);
     a "photo" segment missed counts as before; with true poses, `TOO CLOSE` when the flight
     came within 3 m of a branch and `UNDER A CROWN` inside an envelope. `mission_check.py`
     checks every leg the same way. Scenes: `tree_corner` (two_storey's house; a neighbour
     3.5 m away wall to wall; a spruce twice the ridge's height in front of the gap,
     trimmed to both houses; a narrow conifer against the front wall) and `tree_front`
     (the same house; a bare deciduous tree 9 m in front of the garage, a street light 12
     m in front). Expected skips: tree_corner the west gutter's middle (between the
     houses), tree_front the garage's front gutter (behind the crown).
     **Baseline, flight logic unchanged.** Offline at 10 m: tree_corner: the spruce's
     whorls became eaves at 9.4 m, the spruce joined house and neighbour into one
     building whose gutters were photographed, and the front and east gutters were missed
     whole; tree_front: four legs 2.9 m from the pole (the drone keeps 2 m from whatever it
     sees), the east gutter mostly missed. Gazebo at 10 m with Claude judging
     (`log/eval_m2/20261201-142710`, KEEP): tree_corner was judged a townhouse end unit
     (the neighbour 3.5 m away, the spruce between), its window left no eave, no photo;
     tree_front's way home along the low ring came within 2 m of the pole, the step was
     rejected and the drone flew home, no photo, after coming 2.7 m from a branch and 2.6
     m from the pole. Both flights replay the same (43 and 30 decisions). Failure modes to
     work on: a crown joined to the house (and to the neighbour); the house type judged
     from a photo with a neighbour this close; a 3 m margin for what is not the house; the
     report saying why a segment cannot be photographed.
   - Done (2026-12-01): a crown is no part of the house. A building used to be any
     connected region of cells over 2.5 m, bridging gaps of 0.5 m and unseen cells of 4 m,
     and a crown is such a region. Now a building is made of roofs
     (`heightmap.roof_cells`): surfaces within 0.2 m of a plane over 1 m windows, sloping
     at most 1.5, with at least 0.4 m^2 left 0.4 m in from their edge (measured in Gazebo:
     roofs slope 0.2 to 0.65 and lie within 0.1 m of the plane; conifers slope 2 to 7 and
     lie 0.4 to 1.3 m off; a bare tree's branches make flat patches of 3 m^2 at most,
     under 0.1 m^2 inset). Cells well seen but on no such surface are rough; a thick rough
     region, with 0.6 m round it, is a crown and joins nothing. What stands against a roof
     (within 0.6 m, at most 0.5 m above it) belongs to that roof but joins it to nothing
     else, and a building must hold a roof. Unseen cells are crossed only up a roof's
     slope, within 30 degrees: what is out of view on a deep roof is its ridge, and down
     from an eave is the gap to the neighbour. Two details came from recorded flights. A
     window mostly off a roof fits its few cells closely whatever the slope: at an eave
     the gutter and the last of the roof looked level, so the way up was any way. A cell's
     slope is therefore that of the window holding it with the most cells seen. And branch
     tops by a gutter fit a plane with it as well as a roof does, so outside a roof's core
     a cell is roof only on the core's plane carried out to it.
     The baseline flight's scans now make a target of 19.2 x 13.0 m with its top at 7.8 m
     (house, spruce and neighbour were one building 32.8 x 15.6 m with its top at 16.1 m).
     Offline at 10 m, tree_corner surveys the house alone: 7 eaves, all its own, where it
     photographed three of the neighbour's gutters before. It still misses 1.3 m of the
     south gutter at the spruce, and 3.3 m of the west gutter beyond what the scene
     expects skipped: every viewpoint of the west gutter is rejected. tree_front is as
     before: its front stations are blocked by the tree and the pole, and dropped. The
     six house scenes fly offline exactly as before at both depth ranges, and the recorded
     row flights replay the same (101 of 103 decisions; two notes differ by 1 degree).
     Over the 131 kept Gazebo runs the eaves after the survey are the same, but for
     tree_corner's baseline with one false eave fewer. The outline on the way differs by
     more than 0.5 m in 136 of 3731 partial maps: 41 are tree_corner's; the other 95, in
     rows and two_storey, are all but one smaller for a while: a piece of roof seen apart
     from the rest, across unseen cells that are not up a roof's slope, waits until more
     of it is seen. No building is lost. A segmentation takes about 0.1 s (0.05 s before).
     Gazebo at 10 m with Claude judging (`log/eval_m2/20261201-202024` and `-210917`,
     KEEP): clean 10/10, row_end 11/11, basic 8/8, rotated 10/10; row_middle and
     two_storey did not finish a flight in three tries each. Nine of fifteen flights that
     evening were cut short by `lost vehicle state`, the simulation stalling (DEV_SETUP.md):
     the truth-pose recorder, a separate process, stopped with it, and batches on
     2026-11-28 lost three and two flights the same way. Replaying a whole flight's
     decisions, the segmentation never kept another thread waiting more than 40 ms. Both
     tree scenes were judged detached this time and now fail on what comes next.
     tree_corner's high ring, planned round the 4 m of the house seen so far, went over
     the neighbour's roof on the west side (the neighbour is as tall as the house) and
     found no way on from there: four stations, no photo. tree_front's high ring ended
     past the deciduous tree, with no way through space seen free to the low ring, a
     viewpoint or home: twelve stations, no photo. Next: stations and paths that another
     building or a tree blocks.
   - Done (2026-12-01): plans start outside the margin. Both tree flights above stopped
     for one cause, found by replaying them. A scan showed something within the 2 m
     margin of where the drone hovered (tree_corner: halfway to a station over the
     neighbour's eave, its roof just beside and below; tree_front: the deciduous tree's
     branches by high ring station 12). The
     queued way on backs out along the trail first, as it should; but the next station,
     and the photos, were planned from where the drone hovered, and the planner refuses
     every way that starts inside a margin. So one thing seen late made every station,
     every viewpoint and the way home unreachable. Now every plan made in that decision
     starts where the way back out leaves the margin (`HouseTask._plan_start`), and the
     flight backs out first. Replayed, both flights go on (to high ring station 5, to low
     ring station 13); the other 19 recorded flights, the whole manual tree_corner flight
     among them, replay the same; offline, the twelve house runs and both tree scenes fly
     exactly as before. Gazebo at 10 m with Claude judging (`log/eval_m2/20261201-231247`,
     KEEP): row_middle 7/7; tree_corner skipped two stations over the neighbour and went
     on, 26 stations and 22 photos, 23 of 25 right, nothing of the neighbour's, never
     within 3 m of a branch; it misses the south eave's west end behind the conifer and
     the west gutter's south end (no viewpoint found), and the report does not say why
     the middle of the west gutter was not inspected (UNEXPLAINED). tree_front: 23
     stations and 21 photos, 23 of 28 right, the east half of the south gutter without a
     viewpoint; and on the way home a level leg straight to above the takeoff point
     crossed the bare deciduous tree's crown, 1.5 m from a branch (TOO CLOSE, UNDER A
     CROWN): its twigs are too thin for the depth camera, the rays between them counted
     the space free. That flight makes the same decisions without this change: the
     danger was there, behind the stop. two_storey 25/25, with 3.3 m of the east gutter
     missed where it meets the garage: the same decisions without this change, the same
     eaves with the segmentation before the crown change; the eave line was fitted 0.9 m
     askew there this time. Flown again, two_storey 28/28 (`20261202-000122`, KEEP). With
     row_middle 7/7 above, the two house scenes the crown change still owed have passed in
     Gazebo. Review (Codex): the angle a station is counted round from must stay where the
     drone is, not move to where it backs out to: backing out retraces the way round, and
     counting it again could end a ring early. Replayed, the stopped tree_front flight now
     takes high ring station 13 at 356 deg before going lower, where it went lower at
     once. Flown again (`20261202-002615`, KEEP): tree_corner 23 of 25 as before;
     tree_front 25 of 26, the whole south gutter photographed, but its photo legs came
     1.4 m from the bare tree's branches and under its crown. Next, by the user's order: eaves behind a crown against the
     wall; a viewpoint for the west gutter's south end; the 3 m margin for trees and
     never under a crown, which the bare tree now shows is a safety matter.
   - Done (2026-12-02, moved ahead for safety with the user's agreement): 3 m from trees
     and never under a crown. Replayed, the tree_front photo legs above were planned
     2.7 to 3.2 m from what the planner had, but 0.4 to 0.8 m from branches seen: the
     photo plan took its obstacles from the map the eaves are measured on, which holds
     only the scans looking at the house. The scans after takeoff and along the way had
     seen most of the crown (from the survey scans alone it reached 0.3 to 2.7 m from the
     trunk on its south and west sides; from every scan about 5 m, as it is). Now:
     (1) the photo route is planned against every scan; whether something hides a gutter
     is still judged on the survey's map, since scans taken before the pose settled
     showed clean's east roof again 1.2 m beyond its eave and moved two viewpoints;
     (2) what was seen is two no-fly zones, the buildings told by their roofs (a piece of
     roof of any size: one 8 m^2 piece of two_storey's back roof, not yet joined to the
     rest, turned a ring station away when it kept the tree margin) keeping 2 m and the
     rest 3 m (L1, margins by type; a zone may carry its own margin); (3) a group of the
     rest reaching 2.5 m or more is filled to its convex outline and up to its top
     (`heightmap.crowns`), as an upright cylinder would be, but not over a building: one
     60 degree side of the deciduous crown was seen only near the trunk; lower groups, a
     fence or a bush, are kept as seen, so a fence round a garden does not fill the
     garden; (4) a way home along the trail that a thing seen later puts within its
     margin goes round that leg, to a later point of the trail or above the takeoff
     point, if class A may fly the way round (`HouseTask._rejoin`). Without (4) the first
     Gazebo flight (`log/eval_m2/20261202-103510`, KEEP) stopped: the survey went down a
     slope 2.8 m from the street light's lamp, seen only later, the way home then failed
     the check, every plan with it was refused, and the drone landed where it was;
     replayed, the way round keeps 4.0 m from the lamp. The six house scenes fly offline
     as before (the same photos and skips, distances within a metre); the recorded house
     flights replay with the same survey, the photo routes differing only in legs between
     viewpoints (or a viewpoint 0.5 m along the eave). Offline, tree_front no longer
     comes within 3 m of the pole (main: thirteen legs at 2.8 to 3.0 m); one high ring
     station still comes 2.8 m from twigs on the tree's far side, never seen from the
     ring. Gazebo at 10 m with Claude judging (`log/eval_m2/20261202-120732`, KEEP):
     tree_front flew through, for the first time never within 3 m of a branch or the pole
     nor under the crown; but with the tree's zone about 8 m round the trunk and the
     pole's 3 m round it, every ring station in front of the house was refused, the south
     roof was seen only from the scans after takeoff, which do not measure eaves, and
     10.5 m of the south gutter and the porch gutter were not found (20 of 20 reported
     right). tree_corner 23 of 27, never within 3 m, missing what it missed before (the
     south eave's west end behind the conifer, the west gutter's south end). In the first
     batch tree_corner had one scan turned 10 degrees by the alignment (its east eave came
     out 2.8 m long) and two_storey measured 8.4 m of its south eave; replayed with the
     code before this change, the same scans give the same eaves. The house scenes pass
     (`20261202-122925`, KEEP, and `-131352`): basic 8/8, clean 10/10, rotated 10/10,
     row_end 11/11, two_storey 26/26, row_middle 8/8 (flown again after a simulator
     stall). Next: survey stations
     in front of a tree (between the tree and the pole, lower or higher), then eaves
     behind a crown against the wall and a viewpoint for the west gutter's south end.
   - Done (2026-12-02): a flat patch of branches is crown, not roof. Probing the stations
     in front of tree_front's house showed 2.5 m^2 of the bare crown, 5.2 m up, taken for
     a building: a piece of roof of any size counts as one, so it kept 2 m and was cut
     out of the crown's filling. In the middle of the crown its neighbours' 3 m covered
     it; at the crown's edge it would have left 2 m. Now a piece of roof lying mostly
     within a crown's outline is the crown's. Every recorded flight replays as before, and
     both tree scenes fly offline as before.
   - Done (2026-12-02): stations moved out of a margin. With the tree margin, every ring
     station in front of tree_front's house fell in the tree's zone or the pole's, though
     about 3.8 m of the low ring lay free between them: the stations, 9 m apart, did not
     fall in it. A station in a no-fly zone now moves to the nearest free spot within
     4.5 m (half the spacing), no further out than its ring and at most 3 m nearer the
     outline, facing the outline (`HouseTask._station_near`). A moved station stands at
     the edge of a margin, and past a tree's edge may be twigs never seen: offline, the
     high ring's south-east corner moved to 6.8 m from the bare tree's trunk, beside the
     side of the crown the ring had never seen, and came 1.8 m from its twigs. So a moved
     station keeps 1.5 m more from what is not a building (`station_clear`); buildings are
     seen whole. Tried and dropped: a crown filled as a circle round its top out to the
     farthest branch seen, so that its unseen side would count. The circle grew suddenly
     as more was seen, took in where the drone was, and both tree scenes stopped offline.
     The house scenes fly offline and replay exactly as before (no station of theirs is
     in a zone). Offline, tree_front now finds the whole south eave and the porch and
     misses 2.3 m of the south gutter (all of it but 2.6 m before); one unmoved high
     ring station still comes 2.8 m from twigs never seen. Gazebo at 10 m with Claude
     judging (`log/eval_m2/20261202-152746`, KEEP): tree_front 22 of 22 right, never
     within 3 m; the south eave measured 7.6 m long (2.4 m before), 5.2 m of the south
     gutter (its east part, towards the tree) and 1.5 m of the porch gutter not
     photographed. The low ring's station between the tree and the pole was not flown:
     the high ring had ended in front, and the low ring's first station must be 15
     degrees on. tree_corner 22 of 27, never within 3 m, missing what it missed before.
   - Done (2026-12-03): eaves behind a crown against the wall. In every Gazebo flight of
     tree_corner 1.4 to 3.5 m of the south eave's west end went unphotographed, behind a
     narrow conifer against the wall that rises above the eave, with the spruce in front
     of the corner. Three causes. The eave stopped at the conifer, where the roof's edge
     shows no drop, 1.8 to 3.8 m short of its corner in four of five flights: an end is
     now carried to the corner the next eave fixes, from up to 4 m, when the roof goes on
     at the eave's height just inside (gaps in the data up to 1 m) and nothing of the
     building stands just outside (`heightmap._hidden`). With the eave measured whole, no
     viewpoint: those in front lay in the spruce's margin, and from further along the
     height map closed the gaps between the spruce's whorls: now the ladder's side view
     (L1 above). And the spruce past the corner counted as a taller wing, moving the last
     photo 1.2 m round the corner: only the house itself counts now. The first side views
     also reached the west gutter, across the 3.5 m gap from the neighbour: one stood in
     front of the neighbour's never-seen front, 1.8 m from it (true poses), and from in
     front of the houses the neighbour's gutter, close to the line of sight, was judged
     as ours twice (`INTRUDED`); from behind, one clean segment was reported dirty. So a
     side viewpoint must be seen free to the house margin and its lines of sight keep the
     margin from other buildings; the west gutter is left to a viewpoint of its own.
     Tried and dropped: unknown voxels hiding outside crowns (it changed nothing: those
     lines of sight crossed space seen free). Every recorded house flight makes the same
     decisions; offline the six house scenes at both depth ranges fly exactly as before.
     Offline, tree_corner photographs the whole south eave (main: 1.27 m missed), the west
     gutter as on main; tree_front nothing missed (main: 2.3 m of the south gutter), as
     before one high ring station 2.8 m from twigs never seen. Gazebo at 10 m with Claude
     judging: tree_front (`log/eval_m2/20261203-003824`, KEEP) 25 of 25 right, nothing
     missed for the first time, the side view finding the south gutter's east part
     behind the bare tree (only the garage's front gutter, never measured, unexplained as
     on main). Its earlier flight with this branch (`20261202-235457`) came 2.7 m from a
     branch at high ring station 11, in the survey, which this change does not touch.
     tree_corner with the final code (`20261203-030739`, KEEP): the south eave measured
     whole and all its segments right, 23 of 26, never within 3 m of a branch; left
     the west gutter facing the neighbour and the report's silence on its middle. Over
     eight flights at the stages of this change the south eave's west end was
     photographed in four (none of five before), judged right in three; in the others
     a 0.6 m gap in the roof data stopped the eave (allowed for since), the prediction
     gave the best side view 3 of 7 points where the scene shows 6 (`20261203-023730`,
     KEEP; the threshold was half, now 3 of 7), or the eave was not measured there (the
     survey skipped five stations once; scans badly misaligned once, with a replay
     competing for the processor). Once a view past the branches was judged dirty
     where the gutter is clean. Same code: two_storey 26 of 26; of all recorded house
     flights only one changes, one whose scan turned 10 degrees made a false eave: one
     segment of it is now photographed from the side. As on main, the drone came 1.6 to
     1.9 m from a building at times, in tree_corner's high ring over the neighbour's
     unseen front and beside tree_front's garage: margins kept from what was seen.
   - Done (2026-12-03): a bare crown keeps 1.5 m more while surveying. In a Gazebo flight
     of tree_front (`log/eval_m2/20261202-235457`, KEEP) high ring station 11 lay 3.3 m
     from what had been seen of the bare tree, outside the margin, and hovered 2.7 m from
     twigs 2 cm thick, too thin for the depth camera; the same station came 3.3 to 3.6 m
     from them in three other flights. Only a station moved out of a margin kept 1.5 m
     more from a tree. Now a crown is bare when under 40% of its outline's cells hold a
     point (`heightmap.bare_crowns`; in Gazebo tree_front's deciduous crown held points in
     22 to 27% all through the flight, tree_corner's spruce in 87 to 94%, its conifer in
     78 to 100%), and while surveying a bare crown keeps 4.5 m (`SurveyConfig.bare_clear`)
     at stations and on the ways between them (L1, margins by type). The photos keep 3 m:
     planned against every scan once the crown has been seen from all round, their
     viewpoints and legs kept 4.9 m or more from the tree in the four tree_front flights
     with the tree margin, replayed. Tried and dropped: every station keeping 1.5 m more
     from whatever is not a building. On tree_corner the station in front of the gap
     between the spruce and the neighbour moved next to the station before it and was
     passed over; the high ring skipped four stations and, offline, the south eave's west
     end went unphotographed again. A dense crown is seen whole. Replayed, the stopped
     station moves 2 m west, 4.5 m from the twigs; the 25 recorded house flights and all
     13 of tree_corner make the same decisions; offline the six house scenes at both depth
     ranges and tree_corner fly exactly as before. Gazebo at 10 m with Claude judging:
     tree_front (`log/eval_m2/20261203-110350`, KEEP) passed for the first time, 25 of 25
     right, nothing missed or unexplained, never nearer than 4.4 m to the bare tree;
     flown again (`20261203-113051`, KEEP) 25 of 25 right, 4.7 m at the nearest, the
     garage's front gutter unexplained as on main. tree_corner (`20261203-110350`) failed
     on what main does, its decisions the same with main's code: the east eave measured
     3.0 m where the garage roof meets the wall, the south eave short at its east end,
     the west gutter. Not fixed, next by the user's order: a crown's side the camera never
     faced. Offline, tree_front flies south along the bare crown's east side with the
     crown to its right, outside the camera's 73 degrees, and a way check on the way to
     a station comes 2.8 m from branches (2.5 m with this change, its ring a little
     different): a move must have its 1.5 m swept cylinder seen free, not the 3 m round
     it.
   - Done (2026-12-03): what the frames in flight see of a bare crown is in the way too
     (L2). The side of the crown in the bullet above had been seen: flying south along
     it, the camera faced along it, and the frames taken in flight put its branches in the
     voxel map, 2.4 m from the way check. The no-fly zones were made of the scans alone,
     which faced the house there; the nearest was 5.4 m away. In the Gazebo flight that
     passed (`20261203-110350`) the frames in flight held 77 voxels of that side no zone
     held. Now what the voxel map holds of a bare crown, and no zone does, keeps the
     crown's margin (`HouseTask._seen_in_flight`; there 48 columns keeping 4.5 m). Tried
     and dropped, both on tree_corner, whose neighbour's front roof, 3.5 m from the house,
     is seen only in flight: everything seen only in flight, each voxel with the margin of
     the zone nearest it within that margin, or 3 m. Most of that roof kept 3 m, and in
     three Gazebo flights the high ring skipped three or four stations by it, once
     measuring the house's outline 25 degrees off and its south eave 3.6 m of 13
     (`20261203-151421`, KEEP). Then each voxel taking the zone nearest it along what was
     seen, buildings 2 m: the ring went round the neighbour's far side, the drone found
     itself in the margin of more of it seen there, its way out along its trail came
     within 2 m of the neighbour's corner, every plan was refused, and it landed
     (a Gazebo flight whose log the clean-up took before it was marked). On main the drone came 1.6 and 1.7 m from that roof in two
     flights (true poses): left as it is, for the survey to pass that neighbour first
     (next, with the west gutter). Unit tests: a branch of a bare crown seen only in a
     frame in flight, which the way to a photo passed 2.77 m from, is passed more than 3 m
     off; of a roof edge seen in flight between a bare crown and a roof, the crown's end
     keeps 4.5 m, the roof's end nothing new, nor a dense crown's side, a post or the
     ground. Replayed, 40 of the 50 recorded flights make the same decisions with the same
     waypoints: all 25 house flights, all 13 of tree_corner, 2 of tree_front. Offline the
     six house scenes at both depth ranges and tree_corner make exactly the same
     decisions; tree_front keeps 3 m from every branch (main: four legs at 2.5 m) and
     photographs the garage's front gutter main left unexplained, but its new ring shows a
     false 2.4 m piece of the east eave at its corner: a piece turned 12 degrees, measured
     against the eave from its own direction, is not merged (a fault on main too, seen in
     a recorded row_end flight). Gazebo at 10 m with Claude judging, tree_front only (the
     other scenes make the same decisions): `20261203-173747` (KEEP) passed, 26 of 26
     right, never nearer than 4.2 m to the tree. `20261203-175001` (KEEP), 24 of 24 right,
     failed: the bare crown's west branches, 10.5 to 11 m up and seen only in flight,
     counted down to the ground with 4.5 m and closed the way to the low ring's last
     station, in front of the house; main's way there kept 7 m from the tree (replayed).
     The south eave's east 4.3 m went unmeasured, the garage's front gutter unexplained.
     `20261203-172647` (KEEP) landed where it was: the low ring had gone round the tree's
     south-east side, and the way home along the trail came within 4.5 m of the crown
     seen since, no other way seen free. main's code makes the same 42 decisions and
     fails the same way: the 4.5 m kept from a bare crown while surveying (the bullet
     above) can turn the trail home into a way that fails the check. Open: both, and the
     eave merge.
   - Done (2026-12-03): past a close neighbour (L1, L2). In two Gazebo flights of
     tree_corner with main's code (`20261203-030739`, `20261203-110350`, KEEP) the way to
     high ring station 4 went over the neighbour's front roof and stopped there for a way
     check, 1.6 and 1.7 m from it by the true poses, about 30 poses each within 2 m. That
     roof was seen only by the frames in flight: replayed to the decision before, the
     voxel map held 448 columns of it no zone held, the nearest 1.56 m from the way
     check. Now what the frames in flight see of a building more than 1 m outside the
     house's outline keeps 2 m (L2), and from within a margin, where the way back along
     the trail would come nearer what was seen since, the drone moves straight out (L1):
     with the neighbour taken in, the ring goes round its far side, where the first try
     of the bullet above was hemmed in and landed. The gutter facing the neighbour: a
     side view keeps another building's roof edge, or a crown within the tree margin of
     one, out of the part of the photo judged, rather than its lines of sight 2 m from
     other buildings (L1, viewpoint ladder). The eave merge: the shorter piece is measured
     from the longer one's line, and the joined line weights the pieces' directions by
     length squared and their places by length, facing the way it runs; the line along
     the first piece with a bearing mixed by length had skewed a later join by up to 4
     degrees. Measured again from the scans of the 175 kept Gazebo runs, 71 runs' eaves
     change: 44 missed become 39, 26 extra 12, the worst offsets 3.2 m smaller in all,
     larger by 0.11 to 0.26 m in three.
     The first Gazebo flight took 3 s per decision at the median (main 0.8 to 1.5 s): the
     zones seen in flight were worked out on top of the last ones at every move, and the
     planner inflated new 0.25 m zones each time; the vehicle's state went stale 13 times
     and PX4 left offboard mode in the low ring (`20261203-213647`, KEEP, never within
     2.9 m of the neighbour). Now they are worked out from the scans' zones, and a zone
     unchanged since the last decision is the same object, its inflation kept.
     Replayed: 18 of the 55 recorded flights make the same decisions; every tree_corner
     flight changes at the high ring station by the neighbour; the house flights change
     only in the photo plan (the eave merge), basic, clean and rotated not at all.
     Offline: the six house scenes at both depth ranges make the same decisions (row_middle
     flies 4 m more for photos); tree_front passes (main fails on the false eave at its east
     corner); tree_corner keeps 2 m from every building and photographs 23 sections (main
     22): the west gutter's north end now, from behind the neighbour; for its south end
     every view from before the neighbour holds the neighbour's gutter in the part judged
     once the altitude is 0.45 m off, and it is left unphotographed, as on main.
     Gazebo at 10 m with Claude judging, after the speed-up: in four tree_corner flights
     the drone never came within 2.27 m of the neighbour by the true poses, nor within
     3.89 m of a tree, and judged 21 of 21, 26 of 26, 23 of 24 and 21 of 22 right; the
     west gutter's north end was photographed in all four (`20261203-220943`, `-230117`,
     `-235016`, `20261204-000232`, KEEP). In `20261203-230117` the south end was
     photographed from before the neighbour, the spruce having hidden the neighbour's
     front corner, and the neighbour's gutter was in the part judged (`INTRUDED`): hence
     the crown rule; replayed with it that view is given up, and the last two flights left
     the south end unphotographed. In three of the four the east eave above the garage
     roof was measured 3.6 m, 3.0 m or not at all, the high ring passing 17 m east rather
     than 20 m (main: 4 of its last 11 flights). tree_front passed (26 of 26, never within
     3.99 m of the pole or the tree), as did two_storey, row_middle and row_end, the house
     scenes whose photo plans the eave merge changes. Twice the vehicle state went stale
     while flying, not deciding, and a tree_front and a row_end flight landed early
     (`20261203-220943`).
     Open: the west gutter's south end (the scene expects a photo there: its check does
     not ask what else the photo holds); the ring round the neighbour's far side, a long
     way and a narrow one; the trail home within 4.5 m of a bare crown seen since (next).
3. Class A observation on arrival and the 3D grid (L0, L2): evidence of confirmed free,
   occupied wins, transforming with the pose at imaging time; the scan changes to explore
   step by step only through space already confirmed free (for example crossing over the
   roof to see the back of a townhouse row). Once it can reach the back of the house,
   switch to 10 m and rerun the six M2 and M3 scenarios as a regression.
   - Done (2026-11-25): the voxel map `wukong_perception/voxels.py`; cutting the part of a
     route that is confirmed free, flying nose forward, returning the way it came:
     `wukong_mission/explore.py`.
   - Done (2026-11-25), off by default (`SurveyConfig.seen_free_only`): M3's scan and
     photos fly only in space confirmed free. The route to each station or viewpoint is
     still planned on the optimistic map, and the part whose swept space is already
     confirmed free is cut off; if the whole route can be reached, fly it in one go;
     otherwise fly the confirmed part first, turn towards the rest of the route, scan once
     and decide again; if it still cannot go on after looking, skip it (recording the
     reason). Climbs and descents: straight up and down in the open column above the
     takeoff point; elsewhere at a slope of no more than 20° (`explore.sloped`: back up
     before climbing, overshoot when descending and fly back, borrow horizontal distance
     from the neighbouring leg, or climb or descend in another direction); when none of
     these works, first go back along the route home to above the takeoff point and climb
     or descend there. Take the route home when it is all confirmed free, otherwise return
     the way it came. Class A decisions are not checked against the building's cells not
     seen (those only guide planning; the voxel map decides whether it can fly). Offline
     (`mission_check.py --seen-free`, one depth frame per metre along the route): at 18.5 m
     all three M3 scenarios pass, with no station or photo skipped and 10–40% more flight
     distance; at 10 m no route comes too close to the real house, but the coverage is not
     enough: the eaves on the back of the townhouse rows are not found or not photographed
     in full; that is the next step. Before turning it on, the `DepthCamera` in Gazebo must
     take frames in flight, with the full pose at imaging time (before, it took frames only
     while hovering, so the climbs could not be seen; see the 2026-11-26 entry below).
   - Done (2026-11-25): M2's three scenarios now follow M3's flow (the approximate position
     from the map replaces "the nearest building"), so when the switch is turned on and the
     range switched to 10 m, all six scenarios go through the same checks.
   - Done (2026-11-26): mapping while flying. The `DepthCamera` in Gazebo takes a frame
     every 1 m moved or 15° turned and adds it to the voxel map, transformed with the full
     pose at imaging time (`wukong_flight/pose_history.py`: PX4's position and attitude
     samples interpolated in time). Clocks: Gazebo timestamps images with the simulation
     clock, which in SITL is PX4's own clock; the timestamps PX4 sends over uXRCE-DDS have
     already been converted to the companion computer's clock with the offset in
     `timesync_status` (the real drone's camera also uses this clock). When the simulation
     runs slower than real time, this offset resets about every 10 s (the timestamps jump
     by about 10 s), and for a few seconds afterwards each update changes it by tens of
     milliseconds more; frames imaged across an offset change are not used, about 15%. On
     arrival an image is 8–48 ms (simulation time) earlier than the latest pose sample.
     Compared with the scene's true geometry, the median error of the hit points in frames
     taken in flight is 0.05–0.08 m, the same when tilted by more than 10°, and the same as
     for hovering scans; the larger deviations that remain come from PX4's own altitude
     estimate (in one place 0.3–0.45 m too high). Scans now also use the pose at imaging
     time, so "still" only means not moving: in Gazebo a hovering x500 bobs up and down at
     about 0.1 m/s, and its heading settles 0.5–1° from the target; with the old thresholds
     (0.1 m/s, 1°), after turning at each station class A often waited more than ten
     seconds, and twice it waited the full 30 s, timed out and landed on the spot. Now the
     thresholds are 0.15 m/s and 2°, and if they are not reached within 10 s, it scans
     anyway. The time to add a frame to the voxel map dropped from about 0.29 s to 0.06 s
     (results identical cell by cell). Gazebo regression (`seen_free_only` on, 18.5 m,
     Claude judging, `log/eval_m2/20261126-232209`): basic 9/9, clean 10/10, rotated
     12/12, row_middle 6/6, two_storey 26/26 pass; row_end coverage is complete, but an
     extra 2.6 m diagonal eave was recognized at the hip corner and a photo without a
     gutter was taken (11/12), and the eave height was 0.3 m too low throughout, suspected
     scan drift (the first item of M3's open issues); in this run row_end also had 2 scans
     that used the pose at request time (see the 2026-11-27 entry below), and the existing
     records cannot tell how much comes from drift, from this fallback and from eave
     extraction. None of the six scenarios timed out, and no station or photo was skipped;
     8 scans waited the full 10 s and then scanned anyway, 13 scans still had no pose at
     imaging time after waiting the full 1 s and used the pose at request time; 2–17% of
     the frames in flight were not used because of offset changes. In an earlier offline
     run, the east eave of two_storey also broke into two pieces because of drift, missing
     0.65 m. The switch is still off by default.
   - Done (2026-11-27): mapping while flying, fixed after review. (1) Which clock the image
     timestamps use is given explicitly by `run_task --depth-clock` (`px4` for Gazebo,
     `companion` for a real camera), no longer guessed by which clock is closer: when the
     two clocks are close (e.g. 200 ms apart), a wrong guess raises no error, and at 3 m/s
     the position is off by 0.6 m. (2) PX4 estimator resets: the pose is not interpolated
     across a reset; position resets are followed the way PX4's own flight tasks do it
     (`pose_history.FrameShift`: received positions minus the translations of all resets
     so far, sent setpoints plus them), so the start, the plan and the voxel map stay
     aligned after a reset; if the counter jumps by more than one between two messages
     (the translation of one reset was not seen), brake and land on the spot. (3) A scan
     that cannot get the pose at imaging time uses the pose at request time, and is used
     only for the house shape, not as evidence of "free" (it enters the voxel map with
     `free=False`, adding only hit points; it does not enter `FreeSpace` either); the wait
     is raised from 1 s to 3 s, because for a few seconds after PX4 resets the clock offset
     no pose is available. (4) The voxel map takes frames with `take_frames()`; frames
     taken are not kept, at most 1024 frames wait (about 60 MB), and ray end points are
     stored as float32. Gazebo regression (`seen_free_only` on, 18.5 m, Claude judging,
     `log/eval_m2/20261127-105603`): basic 8/8, rotated 12/12, row_end 13/13, row_middle
     6/6 pass. two_storey 28/29: the upper storey's south eave was recognized as diagonal
     and the east eave broke into three pieces, the lower storey's south eave and the
     garage's south gutter were offset from each other, one photo missed its gutter, and
     3 m on the garage's south side (including a section with leaves) was not
     photographed; this is the known eave recognition problem (suspected scan drift), and
     this time every scan used the pose at imaging time. clean: from photos of the gable
     wall with no doors or windows, the classifier twice judged "detached house, one
     storey" but with low confidence (medium in the 11-26 run); when uncertain, the
     mission does not inspect and returns home directly; when the house type was judged
     from the scene truth instead (`OFFLINE=1`, `log/eval_m2/20261127-114651`), both 12 m
     eaves were found and all 10 sections photographed. None of the six scenarios timed
     out, and no station or photo was skipped; no scan needed the pose at request time (13
     last time). In 5 scenarios an attitude (heading) reset happened in flight; each time
     1–5 frames were not used because of it, rather than interpolating across the reset; no
     position reset happened. In one photo round of two_storey there was no decision in
     between and about 400 frames were taken: with a limit of 256, 142 frames were dropped
     (all after the last decision, so they would not have been used anyway), so the limit
     was changed to 1024.
   - Done (2026-11-27): `seen_free_only` is now on by default; `run_task --fly-unseen`
     (`FLY_UNSEEN=1 ./scripts/eval_m2.sh`, `mission_check.py --fly-unseen`) plans the M3
     way, for comparison only; `mission_check.py` always takes one depth frame per metre
     along the route. When the house type judgement has low confidence, it inspects anyway
     and notes this in the report (twice the plain gable of clean was not inspected
     because of this).
   - Done (2026-11-27): the source of "scan drift" was found and handled. With
     `sim/scan_replay.py`, the scans Gazebo saved (`scans.npz`) were fitted one by one to
     the scene's true mesh: the position error is only about 0.1 m (height 0.1–0.35 m),
     but the heading error differs from scan to scan, about -6° right after takeoff and
     about ±2.5° afterwards (3° at 15 m is 0.8 m); after correcting only the heading and a
     very small translation, the median distance from the points to the true surfaces
     drops to a few millimetres. Aligned with the true pose, the eaves of the 2026-11-27
     two_storey run are all correct (before: 1 missed, 3 extra). The old registration
     (`register.py`) assumed the heading error was much smaller than the position error
     and only translated, so it was worse than not aligning at all. Now
     `register.align_scans` rotates each survey scan about the drone's position at that
     time, allowing only a very small translation (the position is trusted, so what it
     finds is each scan's own error, not just the differences between scans), and aligns
     it to the walls, roofs and ground of the other scans; the first round uses only the
     coarse planes, later rounds add the finest level. Compared with the true errors, the
     RMS heading residual after alignment is 0.3–0.4° (before: 1.4–2.4°); 30 scans take
     about 5 s, computed only once, when the survey ends and the eaves are measured.
     (2026-12-07: with the down camera a survey lines up about 46 scans, and making the
     other scans' planes afresh for each took 9 s offline, over 30 s once in Gazebo with
     the rest of the decision; the planes are now kept as sums over all the scans, one
     scan's taken away, 1.5 s for the same; knowledge episode of that date.)
     Remeasuring the eaves on 38 Gazebo runs that saved the ground truth
     (`scan_replay.py`): without alignment 15 eaves missed and 38 extra, with the old
     translation-only registration 22 and 54, with the new registration 1 and 2; without
     drift the correction is no more than 0.1°, and the results are exactly the same as
     without alignment. The two that remain: once, the south end of two_storey's east eave
     extended 1 m too far, and the east end of the south eave snapped to it and was pulled
     diagonal (not when aligned with the true pose); once, row_end got an extra 3.6 m
     short parallel eave on the east side. Offline `mission_check.py --heading-drift 4`
     (4° off at the start, then wandering within ±4°): clean without alignment missed
     8.1 m and 4.3 m, with alignment it passes; two_storey without alignment had 5 eaves
     not recognized, with alignment the photos cover everything, with an extra 3.3 m
     diagonal eave at the southwest corner (two extra photos); with `--heading-drift 3` all
     six scenarios pass, and without drift all pass too. Gazebo regression (the new
     defaults, 18.5 m, Claude judging, `log/eval_m2/20261127-155439`): clean 10/10,
     rotated 10/10, row_end 11/11, row_middle 6/6, two_storey 26/26 pass, with no extra or
     missed eaves, and the heading corrections of the scans between -3.5 and +3.0°; basic
     8/8 judged correctly, but the debris in the last 0.3 m of the south gutter was not in
     the judgement region: when this photo was taken, PX4's heading was off by about
     3–4°, at 4.4 m from the gutter, which is about 0.3 m. Registration corrects only the
     eave positions, not the heading at the moment of later photos. This time clean's
     house type judgement had medium confidence, so the relaxed threshold was not needed.
     None of the six scenarios timed out, and no station or photo was skipped. The voxel
     map still uses unaligned frames; see section 8, item 10.
   - 2026-11-28, how to climb and descend (in Gazebo row_middle the low ring flew 173 m for
     6 stations, the high ring 78 m for 7 stations; the extra was mostly detours for the
     20° slope). First, two places were found that did not follow class A's rules
     (section 3, section 7, item 8): when the route home was all confirmed free, it was
     used directly, without checking the slope (when the planner had to cross the roof, it
     climbed straight up on the spot; on return in Gazebo it climbed 4.7 m straight up
     behind the townhouse row), and was not flown nose forward; when no gentle slope was
     found, it fell back to the original planned route, assuming that its vertical parts
     would never be confirmed free, but once they had been seen from the side they were
     flown as they were (offline, two_storey had a 45° climb). Now the route home likewise
     climbs or descends straight up and down only above the takeoff point, and elsewhere at
     no more than 20°, nose forward; a stretch that is too steep is not flown even if it is
     confirmed free, and no way check is made towards it (a look will not make it gentler);
     instead the drone climbs or descends through the open column, or skips. Among the
     possible ways (a gentle slope, or first climbing or descending in the open column), the
     one with the least cost is taken: the cost is the length, plus, when it is not all
     confirmed free, one way check counted as 20 m (about 8 s in Gazebo). When there is not
     enough horizontal distance for a gentle slope nearby, going back to above the takeoff
     point to climb or descend and then flying over may be shorter; this counts only when
     that route really climbs or descends in the open column (otherwise, starting from the
     takeoff point, it might also go around the whole row at the same height: a long way,
     and all through space not seen). `mission_check.py` prints the number of way checks
     and the number of legs steeper than 20° outside the open column. Offline (18.5 m, all
     six scenarios pass, none has a leg steeper than 20°): flight distance basic 298, clean
     291, rotated 322, row_end 336, row_middle 350, two_storey 461 m; before the change
     298, 291, 323, 341, 352, 396 m. two_storey's extra 65 m is one photo: from the
     viewpoint of the lower eave (3.5 m high) to the viewpoint of the upper eave (6.6 m
     high) is only 3.1 m horizontally, next to the house, with no room for a gentle slope;
     before, it climbed steeply as planned, now it first goes back to above the takeoff
     point. The cost of the slope rule (`mission_check.py --steep-seen-free`, only for
     measuring: when the swept space is already confirmed free there is no slope limit,
     straight vertical climbs and descents included): 295, 291, 322, 325, 285, 360 m; for
     detached houses almost no difference, for townhouse rows and two-storey houses 3–22%
     shorter (row_middle 350→285 m, two_storey 461→360 m). Decided to keep the rule: in
     steep climbs and descents the camera cannot see where the drone is going, and it can
     only rely on the "free" seen earlier from the side, while the frames the voxel map uses
     still carry a few degrees of heading error (section 8, item 10); the saving is only
     about 1 minute per townhouse row mission. Gazebo (18.5 m,
     log/eval_m2/20261128-091707, KEEP): all six scenarios pass, with no leg steeper than
     20° outside the open column; the run before the change, 20261127-155439, had two
     (row_middle 31° on the way home, two_storey 44° while photographing). Flight distance
     (true trajectory) basic 362, clean 344, rotated 371, row_end 354, row_middle 399,
     two_storey 534 m; before the change 354, 351, 374, 357, 399, 459 m. two_storey's extra
     75 m (the mission 0.8 min longer) comes, as offline, from that photo: first back to
     above the takeoff point, then fly at a slope of about 12° to the upper eave's
     viewpoint. When a way check faces open space, nothing within the range is hit and the
     log says "scan … failed", but the space seen has already been recorded in the voxel
     map (the same before the change). To shorten flights later, do it within the rule: in
     the survey, finish scanning the high and low rings on one side before crossing the
     roof; group the photos by eave height.
   - 2026-11-28, started trying the 10 m range (`mission_check.py --depth-range 10`). At
     first only basic passed; fixed one by one:
     (1) False "steeper than 20°" reports: a slope planned at the limit, cut where it is
     confirmed free and rounded to centimetres, came out a few millimetres over; now an
     excess within 1 cm does not count (`explore.SLOPE_TOLERANCE`).
     (2) Each leg in the plan passes the check on its own: a straightened leg on the way
     home along the way it came, or the last leg cut where it is confirmed free, has
     different sample points from those used when the planner checks the whole route, so it
     may touch a corner's margin and be rejected by `check_plan`; now a leg is straightened
     only when the straightened leg passes the check, and the cut point is pulled back when
     it does not pass (`_checked_part`).
     (3) When given an approximate position and unable to get closer outside the circle,
     seeing 8 m² counts as finding the house (at 10 m, rotated saw only a corner of the
     roof, 17.5 m², less than 20 m²).
     (4) The high ring's height and its distance from the outline are computed from the
     range and the camera's field of view (`HouseTask._high_ring`): near eaves up to 3 m
     below the highest point must be in the field of view (with 2° to spare) and within the
     range minus 1 m. At 18.5 m unchanged (2.5 m, 10 m); at 10 m 1.1 m, 8 m.
     (5) The evidence for "lower" outside the eave now uses the voxel map: free all the way
     down from above (section 8, item 1).
     (6) When something is seen only up close and the drone is already inside its margin,
     first back out along the way it came (L1).
     (7) Straightening on the way home along the way it came: if a straight flight is
     confirmed free, not too steep, and free on the planner, fly straight (`_corners_cut`);
     at 10 m the survey creeps forward bit by bit, the way back is very long, and the skills
     for the way home once exceeded the limit of 200 per plan.
     Offline at 10 m: basic 275, clean 276, rotated 273, two_storey 447 m, all pass (at
     18.5 m 298, 291, 322, 461 m: the high ring is closer); townhouse rows not yet
     (section 8, item 1). At 18.5 m offline all six scenarios pass, distances unchanged
     (row_end 336→338 m). Gazebo (18.5 m, Claude judging, `log/eval_m2/20261128-155419`):
     clean, rotated, row_end, row_middle pass, flight distance within 7 m of before the
     change, no backing out; basic's simulation did not start (uXRCE-DDS failed to create
     topics); in two_storey, section 1 on the garage's north side is right next to the main
     building, and the viewpoint went into the main building's margin (the eave line 0.1 m
     off compared with the previous run; in replay unrelated to the change); both were
     rerun (`20261128-163629`) and passed (8/8, 26/26). In two intermediate regressions on
     the same day, row_end failed twice: the townhouse row's unit boundary judgement took
     the top edge of a blue window on the wall for a change in wall colour. This happens
     when the photo point is low and more wall shows, and it is unrelated to the changes
     here (in replay the eave height was the same as without the evidence); excluding
     windows in the prompt would also exclude the boundary of the siding under a grey
     horizontal band (one real boundary was missed 5 times out of 6), so it was not
     changed.
   - 2026-11-28 evening, townhouse rows at 10 m (section 8, item 1), the approach the user
     chose:
     (A) Pieces separated only by cells not seen, and no more than 4 m apart, count as one
     building (`unseen_gap` in `heightmap.buildings`, `SurveyConfig.unseen_gap`). Evidence:
     a cell not seen takes the height of the highest roof surface next to it; if its column
     is confirmed free all the way down from this height to more than 1 m below it, the
     roof surface ends before that cell, and the pieces are not merged
     (`VoxelMap.open_down_from`). `open_down_to` (down from the highest free voxel) cannot
     be used: under a roof not seen, rays through windows cross the room, and the highest
     free voxel is in the room. A gap where the ground is seen is not merged (unit test);
     when the ground is not seen and no ray passes low through the gap, two buildings 2 m
     apart are merged, and they are separated only after they have been seen from the side
     in flight.
     (B) When going to a station on the other side, if the route passes through cells within
     the building's bounding rectangle (grown by 1 m) that have neither been seen nor been
     crossed by any ray between the highest point and the margin above it, first take a
     look from above the roof surface already seen: the margin plus 1 m away from those
     cells (further back if the planner requires it), the margin plus 0.5 m above the
     highest point, facing that station (`HouseTask._roof_look`, scan label `roof look`).
     From there it can see the roof surface rising all the way to the ridge, and the space
     above the other side of the ridge; the planner then crosses the roof by the ridge it
     saw. In row_middle the first look saw the 8.5 m ridge, and the bounding rectangle grew
     from 3 m deep to 10.7 m.
     (C) `roof look` does not count as a survey scan (like a way check, it is used only to
     find buildings): it sees only the roof surface, and during alignment it was once
     turned by 9.3° (offline, where there is no heading error), adding a false eave 7.9 m
     high near the ridge.
     (D) When class A goes home along the way it came, it only goes as far as the first
     point in the open column above the takeoff point: after crossing the roof and coming
     back, the drone was already next to the takeoff point, but the route home crossed the
     roof once more along the history; one leg of it had been flown at the edge of the
     margin, the ridge was later measured 0.1 m higher, the plan was rejected, and the
     mission ended early.
     Tried changing the high ring's eave assumption from 3 m below the highest point to 4 m
     (at 10 m the high ring then drops to level with the highest point): row_middle passes,
     but two_storey (700 m, two eaves missed) and row_end got worse; not adopted.
     Offline (`mission_check.py`): at 18.5 m all six scenarios pass, distances unchanged;
     row_end triggers one `roof look`, 338→329 m. At 10 m basic 275, clean 276, rotated
     273, two_storey 447 m pass (the same as before the change); row_middle finds both the
     front and back eaves (before the change only the front), but the north one is
     measured 0.5 m too high and 1.3 m too far in, and the photos missed it; row_end finds
     the south and north eaves (before the change not the north one), the east end is
     still missed. Neither passes yet; for the reasons see section 8, item 1.
     Gazebo (18.5 m, Claude judging, `log/eval_m2/20261128-194401`): basic passes. row_end
     triggers one `roof look`: the previous station's scan did not get the pose at imaging
     time, so it recorded only hits and no free space, and the space behind the ridge
     counted as not seen from above; from above the ridge nothing within 18.5 m ahead was
     hit, the scan reported failure, and the free rays were recorded in the voxel map
     anyway. It judged 10/10 sections correctly, but the unit boundary judgement again took
     a window for a change in wall colour, and the west 4 m of unit 4's south side was not
     inspected (the known problem mentioned above). row_middle's north eave was 0.7 m too
     far in, and the photo caught the roof surface but not the gutter: replaying this run's
     scans (`sim/scan_replay.py`, without going through this change), it is still 0.59 m
     off after alignment, while in the previous round it was off by only 0.16 m; this comes
     from this round's heading error (-4.0..+3.3°) and the alignment. clean (the position
     estimate jumped 0.8 m before takeoff, so the plan's start was wrong), rotated and
     two_storey (PX4 stalled: 6 s and 1.1 s with no vehicle status) were environment
     problems. Rerun (`20261128-202943`): clean passes (10/10); rotated, two_storey and
     row_middle all landed again for lack of vehicle status; running rotated once more gave
     the same, so the runs were stopped. At that time the position messages were also
     0.5–0.7 s late (they should come at 100 Hz), and during the simulation the load on the
     6 cores was about 10; such warnings used to number 0–12 per round, these two rounds had
     24 and 34, the vast majority in flight, not while a decision was being computed
     (HouseTask runs only when deciding). So rotated and two_storey have not yet flown
     through in Gazebo with this change (offline both pass, distances unchanged); run them
     again when the machine is idle.
   - 2026-11-28 evening (2), end units: the cells not seen extend 15 m outward along the
     long axis of the townhouse row (`row_extension`); at the end where the target unit is
     the end of the whole row they no longer extend, and are only grown by 1 m, as for a
     detached house (`HouseTask._unknown_cells`; "is the end" uses `_unit_range`, the same
     evidence used when placing stations to judge where the whole row ends, which comes
     from the unit boundaries read during classification). The stations beyond this end
     were always placed, but they kept falling inside this range. If the classification is
     wrong and the row actually continues, the planner will plan there, but class A flies
     only through space confirmed free, and stops or skips when it sees the house. Offline:
     row_end at 10 m passes (376 m; before the change 592 m, with the east end missed),
     row_end at 18.5 m 284 m (329 m), row_middle unchanged. Gazebo (18.5 m, Claude judging,
     `log/eval_m2/20261128-220726`, load about 4): rotated 10/10, two_storey 26/26, row_end
     11/11, row_middle 6/6 all pass, and this round had not a single "no new vehicle
     status" warning. Flight distance by the true trajectory compared with the 11-28
     afternoon round: rotated 378→376, two_storey 537→541, row_end 352→339, row_middle
     396→398 m. With basic and clean, which passed earlier, all six scenarios have now flown
     through in Gazebo with the change in the previous entry.
   - 2026-11-29, the far low ring at 10 m (section 8, item 1). The stations of row_middle's
     far low ring descend at 20° along the back of the row and stop after 2–3 m: what
     blocks the way is a layer of voxels just below and slightly behind the drone,
     1.1–1.2 m lower, which is never confirmed free. The body is taken as a vertical
     cylinder, so the space swept on a slope is about 1.3 m lower than the route (0.75 m
     half height plus 1.5 m radius × tan 20°); this layer can be seen only from about 8.8 m
     or more back on the same slope, where the slant distance is already at the edge of
     10 m; along the way there is one frame per metre, and the frame that happens to be at
     that point is beyond the range.
     Simulated in open space (ground only, one frame per metre in flight, one scan at the
     hover point, 10 m): flying level 0/2 m first and then descending, it cannot descend at
     all; after 3 m of level flight, at 20° it stops after descending 3.1 m, at 19° after
     3.9 m, at 18° and 18.1° it descends 6.5 m in one go; at 18.5 m, 20° also needs 3 m of
     level flight first. Two other changes were measured and not adopted: changing "the
     half of the margin behind the drone is not checked" from the 3D direction to the
     horizontal direction gave exactly the same results in the six 10 m scenarios; lowering
     the slope to 15° everywhere (changed only in the measurement script) was worse, since
     row_middle's far stations had no room for a gentler slope. The changes (the rule is
     not relaxed, only made stricter):
     (A) The slope limit is computed from the effective range (`explore.seen_slope_deg`,
     `ExploreConfig.max_slope_deg`): from no further back on the same slope than the
     effective range minus 1 m, with the camera looking 28° down (29° minus the about 1°
     lost by sampling every other pixel), the bottom of the swept space must be visible;
     20° at 18.5 m, 18.1° at 10 m. All the `too_steep` checks and the statistics in
     `mission_check.py` now use it.
     (B) A climb or descent not yet confirmed free (slope over 5°, not in the open column)
     that does not have a straight flight of 3.5 m in the same direction just before it
     first flies level in a straight line in its direction for 3.5 m
     (`ExploreConfig.lead_in`; `lead_in`/`seen`/`before` of `explore.sloped`; `before` is
     the point where the drone was before it flew straight to the start,
     `HouseTask._came_from`). When there is no room for the level leg, it goes without one,
     as before (`HouseTask._sloped`).
     (C) Ways for a stretch that is too steep to gain horizontal distance
     (`explore._slope_options`): before, a climb could only back up first and a descent
     could only overshoot and come back, and climbing or descending in another direction
     was offered only for a vertical stretch; now both climbs and descents can back up
     first or overshoot, and a stretch without enough horizontal distance (not only a
     vertical one) can also climb or descend in another direction and then fly level back;
     the shortest is taken. row_middle crosses the ridge at 13.7 m and has to descend 9.2 m
     to above the back station: overshooting forward goes beyond the distance limit from
     the takeoff point (45 m), and backing up would enter the house, so now it descends
     along the row. The first version offered these ways only when a level start was
     needed, and in Gazebo (10 m, records deleted) the photo point of row_middle's north
     section 4 was skipped because of this: that descent was already confirmed free and
     needed no level start, so only the original two ways were left.
     Offline (`mission_check.py`), flight distance before → after the change: at 10 m
     row_middle fail 591 → pass 441 m (south and north eaves both 12.5 m, 5.4 m high, true
     5.4 m), row_end 376 → 342, two_storey 447 → 406, basic 275 → 276, clean 276 → 276,
     rotated 273 → 274; at 18.5 m row_middle 350 → 357, two_storey 461 → 405 (climbs and
     descents between the high and low roof surfaces now have a shorter way), the rest the
     same; none has a leg over the slope limit.
     Gazebo (Claude judging): 10 m (`log/eval_m2/20261129-104536`, KEEP) row_middle 8/8,
     row_end 12/12, the first time townhouse rows pass with a 10 m range; both row_middle
     eaves 12.5 m, 5.5 m high. 18.5 m (`log/eval_m2/20261129-110404`, KEEP) all six
     scenarios pass: basic 8/8, clean 10/10, rotated 10/10, two_storey 26/26, row_end
     11/11, row_middle 6/6. Flight distance by the true trajectory compared with the
     previous round: basic 369→353, clean 357→350, rotated 371→374, two_storey 534→477,
     row_end 334→349, row_middle 394→392 m; at 10 m row_middle 474, row_end 362 m. Outside
     the open column no leg is steeper than 21°; in the 10 m round, counted against 18.2°,
     3 legs were at 18–19°, which is the error from rounding waypoints to 0.1 m in the log
     (the steepest leg is 1.7 m horizontal with a 0.6 m descent; at 18.1° it should be
     0.56 m).
   - 2026-11-29 (2), detached houses in Gazebo at 10 m (Claude judging,
     `log/eval_m2/20261129-133955`, KEEP): basic 8/8, clean 10/10, rotated 10/10 pass;
     two_storey 27/31 fails. There is an extra false eave, 11.9 m, 5.7 m high (upper north
     gutter (2), overlapping the main south eave); the 4 sections assigned to it were
     skipped because there was no safe viewpoint, and because of this sections 2–4 of the
     main south eave were not inspected; the debris in the garage's south eave was not
     photographed either. The cause is in scan alignment (`register.align_scans`): the last
     station (low ring station 27, about 10 m southwest of the house, seeing only the porch
     and the ground, with very few wall points) should have been turned by -1.5°, but was
     turned by +8.2°. The coarse heading search chose correctly (near 0° the most points
     fall on the walls); the point-to-plane refinement afterwards pulled it off. Replaying
     this run's scans (`scan_replay.py`) and changing only the seed of the random sampling,
     in 2 of 6 replays some station was turned about 7° the wrong way; the two_storey of the
     18.5 m round (`20261129-110404`) was stable in all 6. At 10 m, 6 of the 13 high ring
     stations measured not a single point and 2 stations only about 50 points (more than
     10 m from the house), and only 19 scans took part in the alignment (29 at 18.5 m).
     Tried and not adopted (the code is in `git stash`): after refinement, if fewer points
     fall on the walls of the other scans than before, the move is not adopted. On the 12
     runs of the three 11-29 rounds (4 seeds each), turns more than 3° wrong dropped from 10
     to 4, extra eaves from 2 to 0, and the RMS heading error from 0.67° to 0.56°; but on
     the 33 runs from 11-27 to 11-28 (mostly 18.5 m, 2 seeds each) it was worse: the RMS
     rose from 0.34° to 0.41°, and extra eaves from 3 to 13 (8 of them in one row_end run,
     across its two seeds). On ideal synthetic scans this rule also turned the first
     station's 6° error back by only 5.2°: the neighbouring scans had already been aligned
     to its position at the time, so a more accurate refinement left slightly fewer points
     on the walls. The relaxed variants (let it pass within 1° of the heading adopted the
     first time, allow 20% fewer, compare with the uncorrected scans) were none of them
     better than no check on those 12 runs; a final round of refinement limited to 0.5° did
     not recover it on the synthetic scans either. Also, the survey scans in
     `scan_replay.py` now exclude `roof look` too, consistent with
     `HouseTask._survey_scans`.
   - 2026-11-29 (3), the four items of the code review (782d011 to 7a364a8), all changed:
     (1) A start inside the body of a no-fly zone (`check_plan`): before, when the start was
     inside the body, that leg was not checked at all, and the next leg was judged the same
     way, so a plan could fly further in first and then back out; the body in the height
     grid (`inflated(0)`) is at most one cell larger than what was seen, and 0.1 m from the
     wall counts as inside. Now every kind of no-fly zone has `depth()` (the distance to the
     nearest point outside the zone, sideways or upward): for a plan starting inside the
     body, no point on any leg is deeper than the plan's start (tolerance 2 cm, measured
     against the plan's start, so it does not accumulate leg by leg); for a start deeper
     than the margin no plan is accepted. The plan the review reproduced (0.1 m inside the
     wall, 2 m further in first, then back out) used to pass and is now rejected.
     (2) The voxel evidence outside the eave (`clear_below` in `edge_cells`): before, it
     counted down from the highest free voxel in the column (`open_down_to`); when the roof
     was not seen and below there were only rays through windows, the highest free voxel
     was in the room, and the roof surface seen would be judged to end there (unit test:
     with half the roof not seen, there used to be an extra false eave facing that half).
     Now it counts down from the height of the roof surface next to it (`open_down_from`,
     the same as for merging a townhouse row), and `open_down_to` is deleted. In case at
     10 m the outside of the eave is not seen at roof surface height: the voxel maps from
     the moment the eaves were recognized in Gazebo at 10 m (clean, two_storey, row_end,
     row_middle) were exported temporarily and compared; beyond 0.5 m outside the eave,
     everything from above the roof surface to below the eave is confirmed free, and the
     old and new algorithms recognized exactly the same eaves (two_storey's south porch
     eave relies on this evidence and is missed without it).
     (3) Level flight before a slope (`lead` in `explore.sloped`): before, when legs in the
     same direction were accumulated backwards, the slope was not considered, so a
     preceding climb also counted as level flight. Now, going backwards, it first skips the
     legs in the same direction with the same grade (climb per metre differing by no more
     than 0.02, `SAME_GRADE`): that is the same slope, and where the slope starts it
     likewise has to fly level first; then it accumulates the level legs before that.
     Climbs and descents with a different slope do not count as level flight.
     (4) When the effective range is too short for any slope to be seen (`seen_slope_deg`
     is 0, under 3.4 m), `_slope_options` divided by zero. Now it offers no ways, only level
     flight and climbing or descending in the open column; distances under 1 m also return
     0 (before, a negative distance gave 20°); `WUKONG_DEPTH_RANGE` must be positive
     (`geometry.depth_range_from`), otherwise there is an error at startup.
     Offline (`mission_check.py`): at 18.5 m the results and flight distances of the six
     scenarios are exactly the same as before the change; at 10 m all six scenarios pass,
     only row_middle 441 → 452 m (more level legs), and none has a leg over the slope
     limit.
     Gazebo (Claude judging): at 10 m basic 8/8, clean 10/10, rotated 10/10, row_end
     11/11, row_middle 8/8 pass, two_storey 24/28 fails (still the false eave from the scan
     alignment turning a scan the wrong way, see the previous entry); at 18.5 m all six
     scenarios pass: basic 8/8, clean 10/10, rotated 10/10, two_storey 26/26, row_end
     11/11, row_middle 6/6 (`log/eval_m2/20261129-194712`, KEEP). The 10 m records:
     `20261129-190137` (townhouse rows, including the voxel map from the moment the eaves
     were recognized, `mission/eave_debug.pkl.gz`) and `20261129-193022` (basic, rotated),
     both KEEP; the round with clean and two_storey and the round of (a) and (b) below were
     not given KEEP and have been deleted by the automatic cleanup. In all the runs not one
     plan was rejected by the check.
     Two other problems were found (fixed in the next entry): (a) at 10 m, clean once
     estimated the ground at 1.48 m: neither the look-around nor the high ring could see
     the ground; in the first look-around after takeoff it saw a cluster of horizontal
     points 8.5–9 m to the north and 1.4–1.5 m high, just over the "peak" threshold (92
     points, threshold 89; normally the ground peak has thousands of points), so the low
     ring flew at 6 m instead of 4.5 m, and not a single eave was recognized. (b) At 10 m,
     basic's overview photo was taken 3 m north of the takeoff point at 6 m high, with the
     camera level; the image shows only the south roof surface and no walls, and this time
     the model judged it not a house (earlier on 11-29 and afterwards it judged it a
     detached house, once each).
   - 2026-11-29 (4), the two 10 m problems found in the previous entry (the user asked for
     them to be fixed):
     (a) The ground peak must have at least 300 points (`min_points` of
     `heightmap.ground_height`; the scan takes one point every 4 pixels); before, it only
     had to be 4 times higher than the average. Using the scans of 93 Gazebo runs,
     recomputed at every moment in flight: the peaks taken as ground were all near the
     true ground (-0.15 to 0.35 m), with at least 426 points; at 10 m, before the low ring,
     there were often small peaks of 40–140 points, some just under the threshold (80 vs
     86); the time it went wrong it was 92 vs 89. With the new threshold, the ground
     estimates of these 93 runs are all unchanged.
     (b) The overview photo (`HouseTask._overview`): when the house is lower than the drone
     and the drone is not in the open column, first go back along the way it came into the
     column, then descend there and take the photo; if there is no such way, stay where it
     is and keep the altitude. At 10 m the discovery phase has to move forward 3–6 m to find
     the house, and the photo used to be taken at 6 m high; for a detached house only the
     roof surface can be seen from there. Houses higher than the drone (townhouse rows,
     two_storey) never needed a descent and are not affected; at 18.5 m the house is
     always found above the takeoff point, so they are not affected either.
     Offline: at 18.5 m the results and flight distances of the six scenarios are exactly
     the same as before the change; at 10 m all six scenarios pass, basic 276 → 285, clean
     276 → 286, rotated 274 → 327 m, the rest unchanged. The extra in rotated is in the
     survey: starting from the column, the ring's starting bearing changed by 3°, and the
     high and low rings each got one more station at the end (the high ring's last station
     at 362°); the eaves and photos are the same as before.
     Gazebo at 10 m (Claude judging): basic 8/8, clean 10/10, rotated 10/10 pass
     (`log/eval_m2/20261129-212155`, `-214334`, KEEP). basic and rotated found the house
     3 m north, went back to above the takeoff point and descended to 3.2 / 2.8 m for the
     overview; clean found it above the takeoff point and descended to 2.4 m. All three
     were judged detached houses with "medium" confidence (before, taken at 6 m high, it
     was "low" or judged wrong). basic, after first flying to the high ring, reported
     `lost vehicle state` (the flake recorded in DEV_SETUP.md) and was interrupted; flown
     again, it passed.
   - 2026-11-30, two_storey at 10 m, two changes (episodes
     `knowledge/episodes/2026-11-30-scan-alignment-robust-kernel.md` and
     `2026-11-30-eave-with-nothing-behind.md`):
     (1) Scan alignment (`register.align_one`): each point is weighted by its distance
     from its plane (Geman-McClure, `KERNEL` 0.15 m). Before, every point within the gate
     (0.5 m) counted fully. For a scan with few walls, the least-squares heading went
     where the points 0.3-0.5 m off their planes put it, not where the most points lie on
     walls: for the scan turned +8.2° on 11-29, the count of points on walls peaked at
     +2° and the refinement stopped at +5°. Replaying the scans of 13 runs at 10 m (6
     sampling seeds) and 77 at 18.5 m (2 seeds), against each scan fitted to the true
     world: at 10 m the worst heading error of scans that see walls fell from 7.2° to
     1.0° (rms 0.44° to 0.25°, turns more than 3° wrong from 2 to 0); at 18.5 m unchanged
     (worst 1.9° to 2.0°, rms 0.25° to 0.23°). Tried and not adopted: searching the
     heading again in every pass and refining within 1° of it; a prior on the heading
     (towards 0 or the neighbouring scans); freezing the heading of scans with few walls;
     kernels of 0.1 m (lost the far walls at 18.5 m) and 0.25 m, and one widening with
     distance. Gazebo at 10 m (Claude judging, `log/eval_m2/20261130-175102`, KEEP):
     basic 8/8, clean 10/10, rotated 10/10, row_end 11/11, row_middle 8/8 pass;
     two_storey 26/29 fails, for another reason:
     (2) An eave seen with nothing behind it (`heightmap.eave_lines`): the high ring saw
     nothing of the main roof, and the low ring saw the south eave from below as a strip
     0.3 m deep, with only the wall under it and the window recesses behind. The back of
     the strip dropped to them and came out as a second, 7.8 m eave facing into the house,
     0.1-0.2 m behind the real one; it stayed with the scans at their true poses. Now, of
     two eaves back to back (parallel, facing apart, within 0.5 m in height, less than 1 m
     apart, overlapping by half), the one facing into the building (towards the mean of
     its edge cells) is dropped when the other faces away. On the 90 earlier runs the
     rule never fires. Offline (`mission_check.py`): six pass at 18.5 m and at 10 m, the
     same distances as before. Gazebo at 10 m: two_storey 26/26 and 28/28
     (`log/eval_m2/20261130-184737`, `-185856`, KEEP); in the first, replaying shows the
     rule removed a 3.2 m inward-facing eave. Gazebo at 18.5 m with both changes
     (`log/eval_m2/20261130-191016`, KEEP): basic 8/8, clean 10/10, rotated 10/10,
     two_storey 26/26, row_end 11/11, row_middle 6/6 pass. Offline with both changes:
     the same six pass at both ranges, the same distances.
   - 2026-11-30 (2), 10 m made the default (the owner's decision; `WUKONG_DEPTH_RANGE=18.5`
     for the old range). Offline with no flag: the same six results and distances as
     with `--depth-range 10`. Gazebo, first round at the default (Claude judging,
     `log/eval_m2/20261130-202300`, KEEP): basic 8/8, clean 10/10, rotated 10/10,
     two_storey 26/26 pass; both rows fail, neither from the two changes above (they act
     only after the survey):
     (a) row_end: during the low ring, a survey step was rejected by the plan check, and
     the mission went on with the old plan, home. The new way home followed the trail
     back up the slope flown earlier from the high ring, (N 0.4, E -10.1, alt 9.5) down to
     (N 8.9, E 2.5, alt 4.5). That leg passed 3.1 m from the true house, but the corner of
     the end unit seen since then put the "surroundings (seen)" within the 2 m margin. A
     leg flown safely is not cleared again on the latest map; the way home has to be
     checked and routed again when the map changes.
     (b) row_middle: low ring stations 9-11 on the far side were skipped ("steeper than
     the camera sees ahead, with no room for a slope"), as on 11-28 before the slope
     changes; the north eave was measured from the high ring only, 6.1 m high, and its
     photos missed it (4/7).
     In the Gazebo runs at 10 m since the slope changes of 2026-11-29, row_end and
     row_middle each passed 3 of 4.
   - 2026-11-30 (3), the review of 65faaed:
     (1) In (a) the old plan, kept when the decision was rejected, flew the very leg the
     check had just rejected: it had been checked on an older map. Now `Mission`, when a
     decision with new limits is rejected, checks what is left of the old plan on those
     limits too. If it passes, the mission goes on with it, on the new limits. If not,
     neither plan is a way out: the drone hovers where it is (`Phase.HOLD`) for the safety
     pilot, as L5 asks when the way back is blocked, and after `handover_wait` (60 s) with
     nobody taking over it lands there, the last resort. `mission_check.py` applies the
     same rule. Unit tests: a leg both plans share and the latest map blocks is never
     flown; an old plan that still passes goes on.
     (2) `mission_check.py --depth-range=18.5` ran at the default range: the range was
     taken from `sys.argv` before the perception modules load, and only the spaced form
     counted. It is now parsed there with argparse, as `main()` parses it, and each
     scenario's line gives the range used. A test checks both forms and the default.
     (3) A test that the default range is 10 m and `WUKONG_DEPTH_RANGE=18.5` overrides it:
     a reading at 12 m is dropped by default and kept at 18.5 m.
     Offline, both ranges and both spellings: the same six results and distances.
     Gazebo at the default afterwards: row_end 13/13 (`log/eval_m2/20261130-220926`, KEEP);
     row_middle broke off there on the known `lost vehicle state` flake (DEV_SETUP.md),
     and passed 8/8 when flown again (`-222140`, KEEP), its far low ring flown this time.
     Not counting the flake, row_end and row_middle have each passed 4 of their last 5
     runs at 10 m.
   - 2026-11-30 (4), the way home on the latest map (`HouseTask._corners_cut`; episode
     `knowledge/episodes/2026-11-30-way-home-on-the-latest-map.md`): class A goes home
     back along its trail when the planned way is not all seen free. Legs cut short were
     checked on the latest map, but a leg of the trail itself was flown again unchecked,
     as flown once; on row_end (a) above it had come within the margin of a corner seen
     since. Now (1) from each point of the way back, it first tries to fly level to above
     the takeoff point, where the open column is the way down: seen free, clear on the
     planner's map, and level, so never too steep. On row_end that leg, from the low ring
     at (N 8.9, E 2.5, alt 4.5), passes 3.7 m from the true corner (whether it was seen
     free in that run cannot be told from what was saved).
     (2) A trail leg is kept only if it passes the plan check on its own, on the limits
     Mission checks against (`_flight_limits`, without the unseen cells of the building:
     a trail may pass over them); a leg starting within a margin may go out, as in the
     check. If it fails, the planned way home from there is taken if class A may fly it;
     if not, the leg stays and the check decides (the mission then holds for the pilot,
     entry (3)). A unit test: a trail back up a slope now too near a corner seen since
     goes level to the column instead. Offline: all twelve runs (six scenarios, two
     ranges) pass; distances are the same except row_middle at 10 m, 452 -> 435 m (the
     way home levels to the column sooner). Gazebo (Claude judging), no plan rejected and
     no hold in any run: at the default 10 m (`log/eval_m2/20261130-230746`, KEEP) basic
     8/8, clean 10/10, rotated 10/10, two_storey 26/26, row_middle 8/8 pass; row_end fails
     for another reason: the photo was judged a middle unit ("a dark-walled home to the
     right"), so the row was taken to go on past its east end, the stations there fell in
     the unseen extension, and the east gutter came out 3.3 m of 11 m (the unit reading,
     the next entry). At 18.5 m (`log/eval_m2/20261201-000439`, KEEP) all six pass. At 10 m
     row_end has now passed 4 and row_middle 5 of their last 6 runs.
   - 2026-12-01, the end unit from depth (`HouseTask._row_ends_seen`,
     `_end_unit_from_depth`; episode
     `knowledge/episodes/2026-12-01-end-unit-seen-from-depth.md`): in (4)'s round the
     end unit's side wall, in shadow, was taken for another home, and the unit's east end
     was read 1.4 m short. Of the 52 row judgements kept from Gazebo it is the only wrong
     one (1 of 26 on row_end, 0 of 26 on row_middle). But the drone, finding the house
     from east of its end, had looked past that end before the photo: offline, rays had
     crossed the strip 0.5-2 m past it 1.5-3 m above the ground. Now depth checks a
     "middle unit": the row ends at one end of the outline seen if over 60% of that strip,
     across the row, rays crossed lower than 2.5 m above the ground or the ground was seen
     (a ray under something seen standing, as through a gateway, does not count); a unit
     read to end within 3 m of such an end is the end unit (`SurveyConfig.end_strip`,
     `end_clear`, `end_seen_share`, `end_unit_gap`). Checked at the photo and at every
     survey step, only from middle to end; the report's notes say so. The ends are taken
     along the ruler (the line through the unit's ends), not along the outline's longer
     side: in Gazebo the part seen at the photo was 6.6 m deep and 5.8 m wide, so the
     longer side ran across the row (offline it came out the other way round). Unit tests
     for both shapes, for a unit 6.5 m from the end and for nothing seen past it (both
     stay middle units), for an end seen later, and for the gateway. `run_task
     --house-answer` (`HOUSE_ANSWER=... ./scripts/eval_m2.sh`) gives a recorded answer
     instead of asking, to fly again with a judgement met before; the one above is
     `sim/answers/row_end_judged_middle.json`. Offline with that answer (a middle unit,
     its east end 1.5 m short): before, the east gutter was not surveyed; now it is an end
     unit from the photo on, at 10 m and 18.5 m, and passes. In row_middle at most 20% of
     the strips past the ends were seen low, its unit's ends 4-14 m from them. All twelve
     runs: the same results and distances. Gazebo at 10 m with the recorded answer: the
     first version, along the longer side (`log/eval_m2/20261201-092324`, KEEP), turned it
     into an end unit only at a later survey step ("depth shows the row ending 1.4 m past
     it, at its east end"); the east gutter came out 11.4 m, 11/11 right, no problems.
     Along the ruler (`-095316`, KEEP): an end unit at the photo, before any station
     ("ending 1.3 m past it"); east gutter 11.5 m, 11/11, no problems. With Claude judging (`log/eval_m2/20261201-093232`, KEEP): row_end
     10/10 (judged an end unit), row_middle 8/8 (stays a middle unit). Each row has now
     passed 4 of its last 6 runs at 10 m; both row_end failures are fixed, row_middle's
     far low ring is still open, and one row_middle run was the flake.
   - 2026-12-01 (2), recording decisions to replay them (`wukong_mission.replay`,
     `wukong_perception.depth_record`, `sim/decision_replay.py`): row_middle's far low
     ring, skipped in `log/eval_m2/20261130-202300` ("steeper than the camera sees ahead,
     with no room for a slope" at N 9.8 and N 19.2, alt 13.5), was flown in the other 6
     Gazebo runs at 10 m, and offline in every run: at the defaults, and with heading
     drift 3 deg and position drift 0.1 m over six seeds. What stopped every slope there
     could not be told: the run kept the scans' hit points, not the rays that came back
     with nothing, so the voxel map of the moment cannot be rebuilt. Now every run records
     each decision's inputs: its label and pose, how many scans had come in, the
     house-type answer, and the depth pixels behind every frame (every 4th of a scan,
     every 8th in flight, as converted), with which frames the voxel map took at each
     decision. A new HouseTask given them in the same order makes the same decisions:
     offline, basic 36 of 36, row_middle 38 of 38, row_end 36 of 36 (`mission_check.py
     --record`; `sim/test_decision_replay.py` replays basic in every check); and from
     Gazebo, row_middle at 10 m (`log/eval_m2/20261201-114002`, KEEP): 32 of 32, the
     record 3.8 MB (659 frames). That flight flew its far low ring, and failed 7/8 for
     another reason: north gutter segment 1's close-up, taken 1.5 m past the party wall
     (`party_wall_margin`), showed unit 4's debris; the judge found the boundary at 84%
     of the crop, said only this home's side was judged, and still reported the debris
     on the other side. Still open.
     Offline, RayCastDepth now gives float32 ray ends as DepthCamera does, so that a
     record converts the same; of the twelve runs only row_middle at 10 m changed,
     435 -> 440 m (two more way checks). With no room for a slope, the log now says,
     for the climb or descent, each way tried (back off, overshoot, along a leg, or
     another heading) and what stopped it (`Planner.why_blocked`: which zone and where,
     the altitude limits or the distance from home). Next: fly row_middle until the far
     low ring is skipped again, and replay that decision.
   - 2026-12-01 (3), a close-up cut to the home's side (`GutterTask._inspect_one`,
     `gutter_task.CONTEXT`; episode `knowledge/episodes/2026-12-01-darkened-is-not-hidden.md`):
     in (2)'s Gazebo run, north gutter segment 1 ran 1.5 m past the party wall, the
     boundary was seen 84% across, and the crop judged was the whole segment with the
     neighbour's 84% darkened, their debris in it; the north side was in shade, so the
     darkened part was not much darker. Now the picture judged is cut to the judged
     columns with the usual context either side (8% of the segment's width, darkened),
     whether they were cut by a boundary seen or by the claim read from the overview; a
     segment judged whole is cropped as before. Unit tests: a boundary at 85% leaves a
     crop of the judged 15% and two strips (it was the whole segment before), and a
     whole segment's crop is unchanged. That close-up judged again with the boundary as
     found in flight: the new crop (246 px) 4 of 4 "no"; the old one also 4 of 4 "no",
     naming the block as outside the bright part, so the flight's "yes" was a rare slip
     that the new crop leaves no room for. Gazebo at 10 m with Claude judging
     (`log/eval_m2/20261201-121700`, KEEP): row_middle 8/8, row_end 11/11; six close-ups
     were cut at a boundary seen (judged 166-566 px, crops 122-148 px wider), all judged
     right. The far low ring was flown; both flights were recorded for replay (4.0 and
     3.5 MB). Each row has now passed 4 of its last 6 runs at 10 m.
   - 2026-12-01 (4), the far low ring left for when it recurs (owner's decision): seen once
     in 8 row_middle runs, and flying until it recurs (about 12 min and a set of Claude
     calls a run) costs more than it is worth now. When a scenario skips a survey station,
     `eval_m2.sh` now prints the skips and the `no slope from` lines, notes it in the
     summary, and writes the run's `KEEP` with the replay command, so the record survives
     `clean_logs.sh`. Tried on the logs: `log/eval_m2/20261130-202300/row_middle` (3 skips)
     is noted and kept, a clean run and a missing log are left alone. Of 160 scenario runs
     kept, 2 skipped a station.
   - Finding: the swept space is taken as a vertical cylinder (1.5 m horizontally, 0.75 m
     up and 0.75 m down). Taken as a 1.5 m sphere, the top of the sphere on a 20° climb
     only enters the view about 9.6 m ahead, and with a 10 m range it can hardly be
     confirmed. With a cylinder too, the top of a climb can only be seen from further back
     on the same line: scanning only at stations, from a hover only about 2 m can be
     confirmed. So **mapping while flying** is needed: depth frames along the way are added
     to the voxel map with the full pose at imaging time. The operator-confirmed open
     column above the takeoff point has a radius of at least about 3.5 m: the camera sees
     both sides of the 1.5 m body only about 2 m ahead.
