# Changelog: ground-height-from-histogram

Newest first. Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Versions are
MAJOR.MINOR (docs/KNOWLEDGE.md section 8).

## [1.0] - 2026-11-30

First version. Evidence E1, status candidate.

### Added
- Method, visibility check, calibration of `min_points`, three pitfalls.
- Ten cases, all `dev`:
  - five cut from Gazebo runs;
  - five derived from them with the takeoff spot 0.8 m above the ground.
- One known failure of wukong's implementation: `10m-basic-low-ring-raised-takeoff`
  (episode 2026-11-30-ground-raised-takeoff).
- `scripts/evaluate.py`, with the trivial baselines and `--check`.
- Episodes: 2026-11-29-ground-window-edge, 2026-11-30-ground-raised-takeoff.
- Blind test, one run per arm:
  - Both agents passed 10/10, including 7 cases neither saw.
  - The skill did not change the pass rate. The arm with it used about two thirds of
    the time and tokens.
  - The cases need to be harder (see SKILL.md, Evidence).
