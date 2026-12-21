# Changelog: budget-on-a-reading-that-stops

Newest first. Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Versions are
MAJOR.MINOR (docs/KNOWLEDGE.md section 8).

## [0.1] - 2026-12-21

First draft. Evidence E1 proposed, status draft; neither approved by the owner yet.

### Added
- Method (the sample, the rate and the answer kept apart on one clock; reading,
  reckoned or stop by the age of the last sample and whether a rate was measured), the
  parameters, six pitfalls, what is not validated.
- 20 cases, generated worlds held in `assets/cases.json` itself: 15 `dev`, 5 `heldout`.
  wukong passes 20/20. Three expected times (the moment a reading comes back) were
  written wrong and corrected before this version; no case's world was changed.
- `scripts/evaluate.py`, with four implementations that must fail (`trivial-last`,
  `trivial-stop`, `naive-read-time`, `naive-default-rate`; each passes 1/20), and `--check`.
- In review of the draft (Codex, PR 76), before it was merged: the evaluation let a
  keeper answer nothing until it had a rate, and one that forgot its highest rate,
  pass every case. Its two bounds now hold from the first sample (above: the last
  sample less its age at the highest rate the keeper can know; below: at the highest
  the battery has had), and three worlds have a drain that changes (`high-then-low`,
  `low-then-high`, `high-then-low-quarter`). Ten defects, one for each statement of
  the Method, were then put into the implementation: nine fail cases, and the tenth
  (no rate since the first sample) shows that statement to add nothing here.
- Reference implementation: `wukong_flight/battery.py`, the class taken out of
  `mission.py` for it, with no change in behaviour (3000 random flights end as before).
- Episodes: 2026-12-20-a-full-battery-that-was-an-old-reading,
  2026-12-21-a-budget-on-a-reading-that-stops,
  2026-12-21-a-check-that-asked-the-code-under-test.
- No blind test yet.
