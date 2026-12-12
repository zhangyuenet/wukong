---
id: 2026-12-12-a-lower-eave-between-two-wings
date: 2026-12-12
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions, replayed; then flown), and
    offline (sim/mission_check.py) on the public scenes
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: depth scans, 10 m range, no noise, 0.2 m height-map cells
  scene: the owner's house (private); two wings side by side at the front, 2 m apart
    between their roofs, the cross gable's eave at the back of the gap 0.2 m below
    theirs; the same at the back of the house, 1.5 m deep
  phase: measuring the eaves (what is left of the roof's lower edge)
sources:
  commits: []
  runs: [log/eval_m2/20261212-120757/owner_home, log/eval_m2/20261212-130113/owner_home,
    log/eval_m2/20261212-131744/owner_home, log/eval_m2/20261212-155229/owner_home,
    log/eval_m2/20261212-164431/owner_home, log/eval_m2/20261212-165651/owner_home,
    log/eval_m2/20261212-170222/owner_home]
  cases: []
---

# A lower eave between two wings

## What happened

At the front of the owner's house two wings stand side by side. Between their roofs is
a gap 2 m wide and 2 m deep, and at its back runs the cross gable's eave, 6 m up, 0.2 m
below the wings' eaves. Its gutter has leaves in three piles. In every flight the
report gave it as "0.7 m (or 0.8 m) of the roof's lower edge, too short or broken to
measure as an eave": not inspected, and the leaves were never photographed.

## Why

The eave was seen. Its cells were there, at the right height, along the whole 2 m.
It came apart when they were sorted into lines.

Each edge cell carries the direction its roof slopes down, fitted as a plane over the
cells within 0.6 m. That is what tells an eave from a gable end, and it is also how the
cells are grouped: a line is cells facing the same way within 20 degrees. In a gap
2 m wide, every cell within 0.6 m of either wing took in that wing's roof, 0.2 m higher
and rising away from the gap. Those cells faced the wing's way. They went to the wing's
own short eave along the side of the gap, and lengthened it.

What was left in the middle was 0.7 m to 0.8 m of cells. Their directions turned through
100 degrees along it, so no three of them agreed. They made no line, and the piece was
reported as too short or broken to measure.

## What changed

`heightmap.short_eaves`: a piece's cell now faces the one side of the house's square its
roof drops on. Before the cells are grouped, each is tried along the four sides of the
square that the house's long eaves give. A cell is turned only where the roof drops on
exactly one side and rises behind it on the other, by 0.15 m or more within a metre.
Where that fails, the cell keeps its own direction.

The rise test is what keeps a level roof's end out. Turned by its drop alone, four cells
across the end of the porch canopy faced one way. That roof is level along its length,
and they made a 0.7 m gutter where none hangs.

A line that still runs more than 25 degrees off the house's square, after being squared
up, is left a piece. The first flight flown with the change needed that. There, the roof
by the gap's corner was not seen from above, and rays passing under its overhang had the
air there seen free. So the roof's edge stepped back from the eave along the grid's
cells, at 45 degrees to the house, each step facing the gap. Faced the same way as the
eave's own cells, the steps joined them in a line 41 degrees off. That line was
photographed where no gutter hangs and scored wrong twice. Main's code had left the same
cells a piece.

Which cells are eaves is still edge_cells' rule, frozen with the other hand rules. This
change only sorts the eave cells into lines.

## Evidence

- Replayed, the final height map of each of the three flights before the change
  (`20261212-120757`, `-130113`, `-131744`) gives a short eave
  1.9 m to 2.0 m long along the gap's back: within 0.07 m of the gutter's line and
  0.06 m to 0.13 m above it. Nothing of it is left over. The wing's eave along the side
  of the gap is measured as before, and so is the canopy's.
- The same gap at the back of the house, 1.5 m deep, gives the cross gable's eave there
  too (0.9 m to 1.5 m). The scene's truth has it hidden from every clear viewpoint;
  in flight it was photographed from above and judged right (below).
- Replayed decision by decision, `-131744` decides as flown until its last decision.
  There it plans 18 photos where it had 16, and leaves one piece where it had two.
- Offline (`sim/mission_check.py`), all 15 public scenes plan as on main, with and
  without the 25-degree rule.
- In Gazebo, four flights, no margin broken in any:
  - `20261212-155229`, before the 25-degree rule: 16 of 24 reported segments right.
    The front gap's eave came out 41 degrees off.
  - `-164431`: 15 of 18 right. Nothing in front of the front gap's eave was seen,
    below it or free, and two of its cells were all the edge there was.
  - `-165651`: held, then landed on the roof, at decision 12. A bare crown's margin
    closed every way; it replays the same on main's code.
  - `-170222`: 16 of 20 right, 12 problems, the fewest yet. The front gap's eave was
    measured, 1.24 m and 0.08 m from its line, photographed for the first time and
    judged in need of cleaning, one of its three piles found. On main's code, the
    same scans give no eave there.
  - In all three that measured eaves, the back gap's eave was photographed and judged
    right.
- New tests (`test_heightmap.py`):
  - two wings round a lower eave, 1.6 m apart: the eave between them is one short eave,
    from wing to wing, with nothing left;
  - a porch roof level along its length keeps its end cells as they are;
  - a cell by the wing, facing the wing's way by its roof, faces its drop;
  - cells stepping across the house at 45 degrees, all facing one way, make no line.

## Lesson

A direction fitted over an area is only as local as the area. Where two parts of a
house stand closer than the window, the fit describes their mix, not the part the cell
belongs to. A narrow corner is where that happens, and where short gutters hang. The
roof's drop is measured at the cell itself. Asked along the house's own square, it says
which way the water runs there. But a rule that lets more cells agree also lets more of
the wrong ones join. Check what the new lines are: an eave runs across the way its cells
face.
