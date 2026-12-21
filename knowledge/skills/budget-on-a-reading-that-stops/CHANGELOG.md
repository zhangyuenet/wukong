# Changelog: budget-on-a-reading-that-stops

Newest first. Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Versions are
MAJOR.MINOR (docs/KNOWLEDGE.md section 8).

## [0.1] - 2026-12-21

First draft. Evidence E1 proposed, status draft; neither approved by the owner yet.

### Added
- Method (the sample, the rate and the answer kept apart on one clock; reading,
  reckoned or stop by the age of the last sample and whether a rate was measured), the
  parameters, six pitfalls, what is not validated.
- 17 cases, generated worlds held in `assets/cases.json` itself: 13 `dev`, 4 `heldout`.
  wukong passes 17/17. Three expected times (the moment a reading comes back) were
  written wrong and corrected before this version; no case's world was changed.
- `scripts/evaluate.py`, with four implementations that must fail (`trivial-last`,
  `trivial-stop`, `naive-read-time`, `naive-default-rate`; each passes 1/17), and `--check`.
- Reference implementation: `wukong_flight/battery.py`, the class taken out of
  `mission.py` for it, with no change in behaviour (3000 random flights end as before).
- Episodes: 2026-12-20-a-full-battery-that-was-an-old-reading,
  2026-12-21-a-budget-on-a-reading-that-stops,
  2026-12-21-a-check-that-asked-the-code-under-test.
- No blind test yet.
