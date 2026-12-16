---
id: 2026-12-15-a-shadow-drawn-in-steps-taken-for-silt
date: 2026-12-15
kind: fix
topic: simulated-pictures
skills: []
conditions:
  data: simulation (Gazebo Harmonic, gz-sim 8 and gz-rendering 8.3 with its Ogre 1 engine,
    which is the one that draws on this virtual machine); the photos of kept flights,
    judged again; gimbal photos drawn again without PX4
  platform: X500 quadcopter with a gimbal camera (class A+D), PX4 SITL; the model
    claude-opus-5-5; one VMware virtual machine on a fanless Apple Silicon laptop
  sensor: the gimbal camera, 1920 x 1080, 69 degrees across, the crop of one gutter
    segment from above
  scene: the public scenes with a gutter in the house's own shade, PX4's default sun
    in the south, 51 degrees up (basic, basic_below_lip, two_storey,
    two_storey_below_lip, close_neighbours_prior, tree_corner)
  phase: judging each gutter segment from above
sources:
  commits: []
  runs: [log/eval_m2/20261215-000249/tree_corner, log/eval_m2/20261215-190621/tree_corner,
    log/eval_m2/20261215-192845, log/eval_m2/20261215-201128, log/eval_m2/20261215-211039,
    log/eval_m2/20261215-215811, log/eval_m2/20261215-224453]
  cases: []
---

# A shadow drawn in steps, taken for silt

## What happened

In 104 kept flights of the public scenes, the model judged 1528 photos from above of a
gutter segment: 450 segments with debris found, 1060 clean ones passed, and 18 clean
ones judged to need cleaning. Three were a window seen through a slot in the gutter's
end (2026-12-05, fixed then). Fourteen were the sun's shadow in a clean gutter, as
Gazebo draws it:

- **Steps** along the edge of the lip's shadow on the gutter's bottom: "a flat grey band
  with sharp ends", "a strip of dark silt".
- **Rows of grey specks** along the lip: "fine dark debris along the edge".
- **A jagged edge** of the box spruce's shadow across tree_corner's west gutter.

The eighteenth shows faint stripes in a sunlit gutter, which this episode does not
explain. Every scene with a gutter in shade had such errors, in one to five of its
flights; the scenes with none in shade had none.

## Why

Gazebo's Ogre 1 engine draws the sun's shadows from three shadow maps (parallel-split
shadow maps): the first 1024 texels square, the other two 512, split at about 9 m and
30 m from the camera. The first map holds everything nearer than 9 m, more than 12 m
across at its far end, so each of its texels is more than a centimetre. A shadow's edge
at a small angle to the map's texels is drawn in long steps; a surface nearly along the
light shadows itself in specks (shadow acne). PX4's default sun stands in the south, 51
degrees up, its light within a tenth of a degree of north: the east and west gutters run
along it, and the north ones lie in the house's shade. Both artefacts fall on the lip
and the gutter's bottom, where the model looks for silt.

A real camera shows neither. The model read what it was shown fairly: a grey band with
sharp ends in a gutter does look like silt. And it was not a slip: the 15 clean photos
it had judged dirty, judged once more, were judged dirty again 9 times.

## What changed

The size of the shadow maps is not in the world's SDF, nor in gz-sim; gz-rendering has
it only as `OgreRTShaderSystem::SetShadowTextureSize`. A small Gazebo system of ours,
`sim/plugins/shadow_texture_size.cc`, finds the Ogre 1 engine once Gazebo has loaded it,
looks that function up in it, and sets 2048 (the other two maps follow, at half).
Linking against gz-rendering instead would load a second copy of the engine's library
and set the size on a renderer nobody uses. Every generated world loads it
(`sim/scenario.py`, `SHADOW_SETTINGS`), and so does `sim/worlds/wukong_house.sdf`;
`scripts/sim.sh` builds it when it is missing or older than its source, and Gazebo
prints `[wukong] shadow texture size 2048`. The depth cameras' rays (`sim/raycast.py`)
and the question to the model are not changed.

Why 2048, not more. A photo of tree_corner's west gutter (`20261215-000249`, photo 30),
drawn again without PX4 from the drone's true pose, showed the specks at 1024 and was
judged dirty 3 times of 3; at 2048 and at 4096 it was judged clean 3 times of 3, at 2048
with "a few tiny faint specks" seen and set aside. 4096 was flown first, in 8 flights,
and cost twice:

- **Time.** With the drone's cameras drawing, the simulation ran at 0.59 of real time
  on the bench, against 0.99 at 1024 and 0.91 to 0.97 at 2048; in flight, tree_corner
  went from 0.97-0.99 of real time (7 flights) to 0.89-0.91 (3 flights).
- **A tree's shadow.** At 4096 the box spruce's shadow lay in the gutter with edges
  sharp to a few millimetres, and the model took it for "a large grey mass with jagged,
  irregular edges ... a pile of debris rather than the smooth edge of a shadow": the
  flight's photo (`20261215-190621`, photo 6), passed in flight, judged again 3 times of
  3, and 2 of 3 drawn again. Drawn
  again at 2048 and at 1024, the same view was judged clean 3 times of 3, "flat and
  textureless", "a cast shadow". A real shadow's edge is soft; at 2048 a little of that
  softness is left.

8192 makes Gazebo abort on this virtual machine (`GLTexture::_createSurfaceList`).
Not changed: the filter that softens the shadow's edge. A wider one (5 x 5 texels, in a
copy of the engine's shader) softened the last steps at 4096 but drew a wide grey band
at 1024.

## Evidence

- **The photos before.** From 55 kept flights at 1024, the 232 photos from above of the
  clean segments of the gutters where the lip's shadow had been taken for silt, judged
  once more: 10 judged dirty for the lip's shadow (4.3%), and one for a beige patch not
  explained. Of tree_corner's west gutter, beside the spruce, 2 of 32.
- **At 2048**, 12 flights of basic, basic_below_lip, close_neighbours_prior,
  two_storey_below_lip and tree_corner, each printing `[wukong] shadow texture size
  2048`. Of the same gutters, 48 photos, judged in flight and 3 times more each (150
  judgements: two photos, each covering two of the scene's segments, were judged for
  each): none judged dirty. Of the west gutter, 3 photos of one flight: none, in
  flight or in 9 judgements.
- **Debris.** No segment with debris that was photographed was judged clean. Two
  flights photographed nothing, as these scenes had before the change:
  `close_neighbours_prior` after a 25 s stall of the whole machine on the disk, PX4
  having left offboard mode; tree_corner after a survey step closed by a bare crown's
  margin. The second happened in 2 of the 3 tree_corner flights at 2048, and in none of
  the 13 before. The depth cameras' frames, drawn from one pose at 1024, 2048 and 4096,
  are the same to the pixel, and a replay makes the same decisions: its cause is in the
  depth, not in the shadows. It is not found yet.
- **Speed.** PX4's time ran at 0.97 to 1.00 of real time in 11 of the 12 flights at 2048
  (the twelfth, 0.53, is the stall), as at 1024 (0.97 to 0.99 for tree_corner, 0.98
  for two_storey_below_lip), against 0.89 to 0.97 at 4096 (tree_corner 0.89 to 0.91).
- **Passes at 2048**: basic 2 of 2, basic_below_lip 2 of 2, close_neighbours_prior 1 of
  2, two_storey_below_lip 2 of 3 (the third had no problem but a reported segment on no
  gutter), tree_corner 0 of 3 (one with no problem but a station skipped).

## Lesson

When a model judges a simulator's photos wrong, look at what it was shown before
teaching it to see past it: a defect the renderer draws and a real camera would not,
like a shadow in steps, is the simulator's to fix. Change the setting alone, draw the
same view again, and judge both; and finer is not always truer: a shadow too sharp is
as false as one in steps.
