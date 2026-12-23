# Conventions

This document is the "repository layout and coding conventions" item of M0 in
[PLAN.md](PLAN.md). It is kept short; rules are added when a real problem needs one.

## 1. Repository layout

```
wukong/                   the repository is itself the colcon workspace
├── docs/                 documents
│   ├── designs/          one reviewed design per change (docs/designs/README.md)
│   └── references/       reports of technical research (docs/references/README.md)
├── knowledge/            reusable skills and the episodes behind them (docs/KNOWLEDGE.md)
├── src/                  ROS 2 packages, one directory each, names start with wukong_
│   ├── wukong_flight/    PX4 link, skill library, pre-flight checks, plan execution
│   ├── wukong_perception/ depth image to points, height map and eave lines, voxel map (numpy only)
│   ├── wukong_mission/   finding the house and the survey, path planning, LLM planning,
│   │                     photo judging, task report
│   └── third_party/      third-party packages imported from wukong.repos (not committed)
├── sim/                  simulation worlds, models, scenarios (scenarios/), scenario
│                         generation and scoring scripts
├── config/               (planned, not created yet) configuration shared by packages;
│                         real-site configuration goes in config/local/ (not committed)
├── scripts/              setup and launch scripts
└── private/              local private files (not committed)
```

A package's own default parameters live in its `config/` directory and are installed with
it.

Layers inside a package:

| File | Content | Depends on ROS |
|---|---|---|
| Logic module (e.g. `mission.py`) | state machines, geometry, plain logic | no |
| Interface module (e.g. `px4_link.py`) | topic names, QoS, message field conversion | yes |
| Node (`*_node.py`) | parameters, timers, wiring the two together | yes |

Logic does not depend on ROS, so it can be unit-tested without starting a simulation.

## 2. Programming languages

- **Python (rclpy)**: mission management, skills, talking to the LLM. It iterates fast,
  and the LLM SDKs are mainly Python. Python is fast enough for 10–50 Hz control loops.
- **C++ (rclcpp)**: only once some part is too slow in Python; expected for depth image
  processing and visual localisation in M4. It gets its own package then.

## 3. Python style

- Follow ROS 2's ament checks: flake8 (line length 99) and pep257. `colcon test` runs them
  on the three packages. `sim/`, `scripts/` and `knowledge/` are not packages, so
  `scripts/check.sh` checks them with the same rules.
- A multi-line docstring has its summary on the second line (ROS's pep257 rule D213).
- Public functions have type annotations: module-level functions and methods of public
  classes, parameters and return value (`__init__` may omit the return). Missing ones are
  found by `scripts/check_annotations.py`. Heavy dependencies needed only for annotations
  (ROS nodes) are imported under `if TYPE_CHECKING:`, so logic modules still do not
  depend on them at run time; a provider's SDK is imported only inside its engine, when
  that engine is made.
- Every source file (Python and shell) starts with the copyright and license; in shell
  scripts, after the shebang. Empty `__init__.py` files are the exception:

  ```python
  # Copyright 2026 Yue Zhang
  # SPDX-License-Identifier: Apache-2.0
  ```

## 4. Language, comments and documents

- Everything in the repository is in English: code, comments, commit messages, documents
  in `docs/`, the knowledge base, scripts' messages, and examples of instructions to the
  drone. The aim is that an English-only reader or user gets all the useful information.
- README.md is bilingual (English and Chinese). Chinese elsewhere is optional: existing
  Chinese lines may stay, and new ones need not be added. No information may exist only
  in Chinese.
- README.md shows what Wukong can do now, under "See what it can do today": the hardest
  scene it takes on, the commands to run it, what to watch for, and how it went when last
  flown, failures included. A change that lets it take on a harder scene, or that changes
  how the shown scene goes, updates that section in the same pull request. Installing
  and the first run that checks the setup belong in docs/GETTING_STARTED.md, not in the
  README.
- docs/PLAN.md is the plan: the goals, how the project got here, where it stands, what
  comes next, and the open problems. It changes when one of those does; it is not a log
  of changes. A pull request states its goal first and ends with whether it was met, and
  what a change taught goes into a knowledge episode. docs/PLAN_LOG.md is the log the
  plan kept until 2026-12-12, archived; nothing is added to it.
- A system design document such as [OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md)
  describes how the system works and where each step stands. The early history of
  obstacle avoidance is archived in docs/OBSTACLE_AVOIDANCE_LOG.md. Leave it unchanged.
- A report of technical research (how other projects, papers and products handle a
  problem) is kept in docs/references/, dated and listed in its README.md. A search of
  that kind comes before a rule is designed for a new class of failure. A report is a
  snapshot of its date and is not rewritten later.
- Comments say "why", especially traps already fallen into and safety trade-offs; for
  example, why `mission.py` brakes before landing.

### 4.1 Design before coding

**One goal, one design, one pull request (PR).** Choose a result that stands on its
own and can be verified independently. If the work is too large, agree on smaller
independent goals during design. Keep the parts needed for any one goal together,
including its tests, tools and documentation. These can span several commits.

1. **Write the design.** On the working branch, copy the [template](designs/TEMPLATE.md)
   to `docs/designs/<topic>.md` and commit it before coding. Explain the problem and
   its priority, the goal and its limits, alternatives, the chosen design, risks and
   acceptance checks. A reader should understand the decision without reading earlier
   PRs. See the [guide](designs/README.md) for how much detail to include. Only
   spelling, formatting and other purely editorial corrections may use the PR
   description alone.
2. **Review the design on the branch before opening a PR.** Ask the reviewer to
   check the trade-offs, failure cases and whether the proposed checks prove the goal.
   Resolve blockers and agree on the acceptance criteria and methods. Start coding
   only after the reviewer accepts the design and the owner explicitly agrees to proceed.
3. **Implement and verify.** If the goal, approach, safety assumptions or acceptance
   criteria need to change, pause and update the same design. Get the revision
   reviewed and confirmed by the owner before continuing. Keep any existing PR open.
   Never drop a failing check or defer part of the agreed goal to get a PR merged.
4. **Open the PR when all checks pass.** Fill in the results and evidence in the
   design and include it with the implementation. Begin the PR description with
   the problem and intended outcome. Link the design, name the design commit the
   owner approved, summarise the solution and end with the measured outcome. After a
   fix, rerun affected checks and refresh the evidence before requesting review.
   Every agreed criterion must pass on the version proposed for merge.

## 5. Units and frames

- SI units throughout: metres, seconds, radians. A parameter name without a unit suffix
  is in SI units.
- The PX4 interface uses PX4's local NED frame (x north, y east, z down).
- User-facing parameters (waypoints, altitude) use "north, east, altitude", relative to
  the takeoff point, altitude positive up, converted to NED inside the logic modules.
  Nobody should have to write a negative number to mean "up".

## 6. Safety coding rules

- When the mode is taken away in flight (RC takeover or a PX4 failsafe), the node stops
  sending commands at once and never takes control back.
- Every wait has a timeout, and what happens on timeout is explicit: cancel before
  takeoff; after takeoff, brake first, then land.
- Ctrl+C in flight means "stop and land", not "exit".
- Decisions by AI, safety by geometry (PLAN.md principle 2). A model's answer reaches the
  flight as an obstacle added, a margin widened, a choice among options that geometry
  has found safe, or the target to work on; no code path lets it make space free or
  narrow a margin. When a model answers wrongly, look first at the question and the
  picture it was given, and measure the job with a check that the next model can be put
  through (`sim/engine_check.py`, `sim/outline_check.py`); do not write a rule that
  tells what a thing is in the model's place.
- The LLM only proposes plans. Every plan, whatever its source, must pass the geometric
  checks of `check_plan()` before takeoff. LLM calls never enter the flight control loop:
  planning finishes before takeoff, and photo judging runs in a background thread.
- Every model call goes through an engine (`wukong_mission/llm.py`); only the modules in
  `wukong_mission/engines/` import a provider's SDK, so the AI engine can be switched.
  An engine flies only after it passes `sim/engine_check.py` (DEV_SETUP.md section 11).
- Simulation-only settings (such as `NAV_DLL_ACT=0`) must be explained in a code comment
  and appear only in simulation scripts.

## 7. Tests

- Plain logic gets pytest unit tests in the package's `test/` directory.
- A change to flight behaviour is also flown once in simulation, besides its unit tests.
- Run: `colcon test --packages-select <package> && colcon test-result --verbose`
- Before committing, run `./scripts/check.sh`. It:
  - builds the three packages and runs their tests;
  - checks the style of `sim/`, `scripts/` and `knowledge/`;
  - runs `sim/`'s tests;
  - runs every skill's evaluation (`knowledge/skills/*/scripts/evaluate.py`) with wukong's
    own implementation;
  - checks the type annotations of public functions.

  It returns 0 only if everything passes.

### 7.1 Logs and test leftovers

PX4 SITL goes on logging while the simulation idles: on 2026-11-20 a simulation left
running made PX4 write a 44 GB `.ulg` and filled the disk. So logs have hard limits, and
every test session ends with a clean-up.

**Limits** (enforced by [scripts/clean_logs.sh](../scripts/clean_logs.sh); adjustable
with environment variables):

| What | Where | Kept |
|---|---|---|
| PX4 flight logs | `PX4-Autopilot/build/px4_sitl_default/rootfs/log/` | newest 3, at most 1 GB in total |
| Evaluation results | `log/eval_m2/<time>/` | newest 3, plus those with a `KEEP` file |
| Mission results | `log/missions/<time>/` | newest 5, plus those with a `KEEP` file, plus directories named by hand |
| Sensor checks | `log/sensor_check/<time>/` | newest 3, plus those with a `KEEP` file |
| colcon logs | `log/build_*`, `log/test_*` | newest 2 of each kind |
| ROS 2 node logs | `~/.ros/log/` | 7 days |

**Automatic guards**:

- `sim.sh` runs `clean_logs.sh` every time it starts.
- While `sim.sh` runs, it checks every 30 seconds. When the current `.ulg` passes 500 MB
  or less than 10 GB of disk is left, it stops PX4 logging (the simulation goes on).
- `eval_m2.sh` runs `clean_logs.sh` when it ends.
- PX4 logs only while armed (`SDLOG_MODE=0`, set by `sim.sh`).

**After every test session** (for people and AI assistants alike):

1. Stop the simulation and check that nothing is left:
   `pgrep -af 'px4|gz sim|MicroXRCE'` prints nothing.
2. Run `./scripts/clean_logs.sh`.
3. Keep only what later work needs. Put a `KEEP` file, with the reason, in a run that
   proves a milestone or is a baseline to compare against, for example
   `echo "M3 passed" > log/eval_m2/<time>/KEEP`. Delete diagnostic plots, intermediate data
   and one-off script output once they have been looked at. A run that shows something
   worth an episode: cut its cases into the knowledge base first, or `KEEP` it until then
   ([KNOWLEDGE.md](KNOWLEDGE.md) section 3).
4. Large temporary files (images, point clouds, `.npy`) go in `/tmp` or `scratch/` (not
   committed) and are deleted after use, never scattered through the repository.

## 8. Commits

- Commit messages are in English: the first line sums up the change, the body says why.
- Before committing, check that nothing breaks the privacy rules of [PLAN.md](PLAN.md)
  section 14.
- When a change teaches something beyond the one bug (a problem found in simulation, a
  flight or a review; a method confirmed under new conditions; an approach given up),
  the same commit adds an episode to `knowledge/episodes/`, and updates or starts the
  skill it supports ([KNOWLEDGE.md](KNOWLEDGE.md)).

## 9. Review rounds

- Record design feedback and approval separately from PR reviews. A design discussion
  neither adds to nor resets the count below. After a pause, discussing a revised
  design alone does not authorise more code or another PR review.
- A review round is one completed review of a pull request. It does not pass when it
  reports at least one P1 or P2 finding. A round counts once, however many findings,
  replies or commits it holds.
- **Three rounds in a row that do not pass: development on the subject stops.** No
  further fix is pushed and no further review is asked for. The owner is told, with the
  findings of the three rounds and what they have in common, and the goal of the pull
  request and the way it is built are discussed together before any more code is
  written. The outcome may be a new design, a smaller goal, or the pull request closed.
- The count is of rounds in a row, per subject, not per pull request; the findings of
  the three rounds need not be alike. A pull request that goes on with the subject of
  an earlier one takes over its count: one that fixes a finding the earlier one was
  merged or closed with, or is opened in its place. Its description names the earlier
  one and the count it starts with. A round that passes starts the count again. After
  a stop, work and a new count begin only when the owner says so.
  Why: pull request 71 was merged with a P2 open and pull request 72, its fix, did not
  pass twice. That was three rounds on one subject, a battery reading that stops, and
  two on either pull request; counted per pull request, opening a new one would start
  the count again each time.
- Asking for a review. Codex reviews a pull request by itself when it is opened: the
  author waits for that review and does not comment `@codex review` on a new pull
  request. `@codex review` is commented only after the findings of the last round have
  been dealt with and the new commit is pushed, and never while a review is running.
  Why: on pull request 71 the comment, made two seconds after opening, started a second
  review of the same commit; one of the two found a P2 and the other "no major issues",
  six seconds apart, and the pull request was merged on the second.
- Before a pull request is called clean, every finding on its head commit is read, not
  the last summary alone: a review that finds nothing does not cancel another's finding.
- The reviewer keeps the same count and stops reviewing at the same point
  ([AGENTS.md](../AGENTS.md), "When to pause PR reviews").
- Why: pull request 68 went through twelve rounds, eleven in a row with findings, all of
  them right and eight of them P1. Seven were about one thing, the way home and its
  budget, got wrong one case at a time; by the third round the design, not the cases,
  was what needed looking at.
