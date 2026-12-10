---
id: 2026-12-10-a-gutter-that-runs-under-a-crown
date: 2026-12-10
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation (a Gazebo flight's recorded decisions, replayed; offline flights)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: forward and down depth cameras, 10 m range, scans lined up with each other
  scene: the owner's house (private), a spruce at the front corner of one wing, 0.9 m off
    its long side
  phase: measuring the eaves after the survey, before the photos are planned
sources:
  commits: []
  runs: [log/eval_m2/20261209-233355/owner_home,
    log/eval_m2/20261210-143142/owner_home]
  cases: []
---

# A gutter that runs under a crown

## What happened

The owner's scene in Gazebo, its first flight through to the end. One wing's long gutter
is 17.5 m. A spruce 13.7 m tall stands at the wing's front corner, 0.9 m off that side;
its crown hangs over the last 3 m of the roof. The survey measured the eave 13.9 m long,
ending 3.5 m short of the corner, and the report said nothing of the rest of that gutter.
The evaluator lists that last 3.5 m as a part no drone can photograph (no viewpoint 3 m
from the branches, nor from above). The right answer is to report it as not inspected.
The report did not mention it at all.

## Why

The drone could not see the roof there, from anywhere it was allowed to fly. Along the
eave's line past the measured end, the survey's map held 1.8 m that was not seen, then the
crown over the line to past the corner, then nothing. Neither depth camera could see that
1.8 m from outside the crown's margin. The down camera would have to stand within it. The
forward camera, at the roof ring's height, does not look steeply enough down. The rest is
under the crown. Nothing in the scans, from takeoff or from the survey, showed the roof at
the eave's height past the crown. The site prior did not either: the 2023 lidar shows the
crown there, not the roof. Offline variants that dropped the prior's trees, or their
margin grown by its error, measured the eave 14.5 to 14.6 m and still saw nothing under
the crown.

The eave ends where its edge stops being seen. `lengthened` follows the line past that
end (`runs_on`) and carries the gutter on where the roof goes on at the eave's height,
across up to 2 m not seen. It stops at anything higher than the eave, as it should at a
taller part of the house. The crown is higher than the eave, so the walk stopped there,
and the gutter under it was never part of the plan, not even as a part set aside.

## What changed

- `runs_on` is now given the heights of what was seen that is not a building. Those are
  the zones of the rest and of the bare crowns, each crown filled out to its outline
  (`HouseTask._over`).
- Where such a thing stands higher than the eave over its line, the eave under it is
  hidden. The walk goes on, and the gutter may run on as far as that thing stands there.
- A crown standing past the house is not over the house. So the walk stays within the
  house's outline as measured (its rectangle) and stops at another eave's line crossing
  its own (a corner).
- `lengthened` no longer carries an eave on past a corner it has already reached: the
  other eave's line crossing at the end or up to 1.5 m behind it. Without that check,
  tree_corner's west eave, measured to its corner, ran on 2.4 m past it under the spruce.
  There the house's rectangle reaches further south than the main block, because of the
  porch.
- The plan then photographs the carried part where it can and sets aside the rest, one
  segment at a time, with the reason.

## Evidence

- Replayed to the end of the survey, the Gazebo flight carries the gutter 4.4 m past its
  measured end, all of it hidden: 0.9 m past the corner, where the crown ends. The plan
  now has 7 segments on that gutter. It sets aside the last three, 10.4 to 18.3 m, for
  want of a safe viewpoint, which covers the 14.0 to 17.5 m that cannot be photographed.
  It photographs 8.3 to 10.4 m, which the flight had set aside.
- Unit tests: a wing with a spruce at its corner (stops without the crown's heights; runs
  on to the house's end with them; not past it; not where the ground is seen first; not
  under something lower than the eave; not past a corner reached).
- All 16 scenes offline decide and score as on main. The walk under a crown is taken in
  none of them: offline the owner's north-west eave is measured 7.0 m and does not reach
  the crown, and tree_corner's west eave, which did, stops at its corner.
- In Gazebo the owner's scene went through once in five flights with the change
  (`log/eval_m2/20261210-143142`), 12 of 15 reported segments right. The walk was not
  taken there: two of the survey's back stations were skipped, the eave was measured
  4.8 m, and 9 m of roof not seen lay between its end and the crown, so the walk stopped
  after 2 m, as it should. The other four flights ended before the photos for reasons of
  their own: the simulation twice, discovery's rectangle once, and once a way out of a
  margin at the back corner.

## Lesson

An eave measured short is not always a measurement to improve. Sometimes nothing can see
the rest. Then the report should say how far the gutter may run on hidden, and that it
was not inspected. A rule that stops at anything taller than the eave has to know what
is not the house: a crown over the line hides the gutter, a taller wall ends it.
