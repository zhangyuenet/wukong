# Changelog: channel-bottom-in-view

Newest first. Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Versions are
MAJOR.MINOR (docs/KNOWLEDGE.md section 8).

## [1.0] - 2026-12-05

First version. Evidence E1, status candidate, approved by the owner on 2026-12-05.

### Added
- Method (the share of the bottom in view over a straight lip, in the plane square to the
  channel), the parameters, four pitfalls, what is not validated.
- 145 cases cut from wukong's Gazebo runs by `scripts/extract_cases.py`, the truth by ray
  casting the scenes' own geometry:
  - 78 `dev`: the level photos of the debris-below-the-lip baseline
    (`log/eval_m2/20261204-202804`, `20261204-210533`) and a first set of photos from
    above (`20261204-233716`, some askew);
  - 67 `heldout`: a later evaluation (`20261205-025820`).
- `scripts/evaluate.py`, with the trivial baselines "nothing in view" and "all in view",
  and `--check`.
- Episodes: 2026-12-04-a-gutter-seen-from-the-side,
  2026-12-04-clean-from-a-photo-that-cannot-show-the-bottom, 2026-12-05-a-gutter-seen-askew.
- No blind test yet.
