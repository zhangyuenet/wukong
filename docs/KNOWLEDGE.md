# Knowledge base: how it is kept

wukong's code solves one problem: inspecting a house's gutters with a drone. The
experience gained while solving it is meant to be reusable by other robot projects. One
example is a lawn robot that has to tell where one townhouse ends and the next begins.

The knowledge base is where that experience is written down. Its readers are AI agents,
and the people behind them, working on other projects. It is not a runtime interface:
nothing calls it while a robot runs.

This document is for maintainers, us included. The entry point for readers is
[knowledge/README.md](../knowledge/README.md).

Two kinds of record:
- An **episode** records one thing that happened in development: a problem found and
  fixed, a method confirmed under new conditions, or an approach tried and abandoned.
- A **skill** is a capability distilled from one or more episodes. It is written so an
  agent with no access to wukong can apply it, knows its limits, and can test its own
  implementation.

The point is not to produce many skills. It is to keep the structure and the data that
make distilling them possible, as a by-product of the main work.

## 1. Layout

```
knowledge/
├── README.md                    for readers: what is here, what the levels mean
├── topics.yaml                  the problems episodes belong to (section 2)
├── episodes/
│   └── <date>-<slug>.md         one episode
└── skills/
    └── <skill-name>/            Agent Skills format (https://agentskills.io)
        ├── SKILL.md
        ├── CHANGELOG.md         one entry per version (section 8)
        ├── scripts/
        │   ├── evaluate.py      scores any implementation on the cases
        │   └── extract_cases.py how the cases were cut from runs (maintainers)
        └── assets/
            ├── cases.json       index: truth, conditions, source of each case
            └── cases/<id>.npz   the data of each case
```

`.claude/skills/<skill-name>` is a link to each skill, so a coding agent working on wukong
loads it (section 7). Everything is in English, like the rest of the repository.

## 2. Episodes

**When to write one.** Write an episode in the same commit as the work, for one of three
kinds:

| Kind | When |
|---|---|
| `fix` | A problem found in simulation, a flight or a review, with a lesson beyond the one bug |
| `validation` | A method kept working under a condition it had not met before (another depth range, scene or sensor) |
| `dead-end` | An approach tried and given up, with the reason |

Not for refactors, renames or bugs with nothing to learn (a typo, a wrong sign). Many
commits produce no episode, and a commit may produce two.

**Format.** Markdown with a YAML header; see
[2026-11-29-ground-window-edge.md](../knowledge/episodes/2026-11-29-ground-window-edge.md).

```yaml
---
id: <date>-<slug>              # same as the file name
date: 2026-11-29               # when it happened
kind: fix                      # fix | validation | dead-end
topic: <topic>                 # the problem it belongs to: one of knowledge/topics.yaml
skills: [<skill-name>, ...]    # skills it supports; may be empty
conditions:                    # what was specific to this case
  data: simulation | real
  platform: ...
  sensor: ...
  scene: ...
  phase: ...                   # what the robot was doing
sources:
  commits: [<hash>, ...]
  runs: [log/eval_m2/<time>/<scenario>, ...]   # local runs, not in the repository
  cases: [<case id>, ...]       # cases cut from this episode, if any
---
```

The body has these sections:
- **What happened**: the symptom, as observed.
- **Why**: the mechanism, checked against data.
- **What changed**: the fix or the decision.
- **Evidence**: numbers, and what they were measured on.
- **Lesson**: one or two sentences that stay true without the `conditions`.

Writing `conditions` and `Lesson` apart is the abstraction step. The conditions are the
special case; the lesson is what another project can use.

An episode is a record and is not rewritten. When a later look shows it was wrong, add a
dated **Correction** section; the ground episode has one.

**Topics: from episodes to skills** (2026-12-05). By then wukong had 19 episodes and one
skill. The episodes fell into a few problems that came back again and again, but nothing
gathered them, and the runs behind them had been cleaned away, so no skill could be tested.
So:

- Each episode names its `topic`, the problem it belongs to, from `knowledge/topics.yaml`.
  Use an existing topic where one fits; add a topic, with one line on what it covers,
  only for a problem none covers.
- When a topic has a second episode, put a `KEEP` file in the runs of both (naming the
  topic), or cut their cases at once: the third episode is likely to need them.
- When a topic has three, draft a skill for it (E0 or better), or say in `topics.yaml`
  why not yet (`no_skill_yet`), for example because its lessons rest on a simulator's
  assumptions still to be checked on real data.

`scripts/check_knowledge.py` checks that every topic exists and that a topic with three
episodes has a skill or a reason.

## 3. Cases: the data a skill is tested on

A case is what an implementation would be given at one moment, together with the right
answer. Cases make a lesson checkable; without them a skill is only an opinion.

- **Keep sensor-level data**: points and poses, images, depth maps, in `npz`, `json` or
  `png`. Never pickles of wukong's own classes: they stop loading when the code changes,
  and other projects cannot read them at all.
- **Cut cases before cleaning up.** `log/eval_m2` keeps only the newest runs plus those
  with a `KEEP` file (CONVENTIONS.md section 7.1). Either cut the case right away, or put
  a `KEEP` file in the run naming the episode.
- **Size**: at most 1 MB per case and 10 MB per skill. Crop to the moment and the region
  that matter.
- **Privacy**: only simulation data goes into the repository (PLAN.md section 10). A case
  from a real flight or a real photo goes under `private/knowledge/<skill>/` (not
  committed). It is listed in `cases.json` with `"private": true`, and `evaluate.py`
  skips it when the file is absent. The evaluation result on it may be written in the
  skill.
- **Small cases inline.** A case whose data are a few numbers (a camera's position, a
  line) keeps them in `cases.json` itself, marked `"inline": true`, with no `npz`.
- **Fields.** Each case in `cases.json` has:
  - `id`, the truth, the conditions it was taken under, its source run, and a one-line
    note on why it is there;
  - `split`: `dev` (seen while developing the method) or `heldout` (never tuned on);
  - `added_in`: the skill version that added it.
- **Derived cases** reuse another case's data with a stated transform: `derived_from`,
  and for example `shift`. Use them when the simulator cannot vary a condition, for
  example when its ground is always at the takeoff level.
- **Known failures.** A case that wukong's implementation is known to fail is marked
  `known_failure`, with the reason. It is reported, does not fail `check.sh`, and is
  reported again once it passes, so that the mark can be removed. Prefer this to leaving
  out a case that shows a weakness.
- **Cases that discriminate.** A trivial answer (a constant, or always "not found") must
  fail at least one case. `evaluate.py --check` tests this; if it passes everything, the
  cases cannot tell a method from a guess.

## 4. Skills

Skills use the [Agent Skills](https://agentskills.io) format, which coding agents load on
demand. `SKILL.md` starts with this header:

```yaml
---
name: <skill-name>            # lowercase and hyphens, same as the directory
description: >-               # what it does AND when to use it: agents choose by this
  ...
license: Apache-2.0
metadata:                     # strings only (Agent Skills format)
  version: "1.0"              # MAJOR.MINOR, see section 8
  evidence: E1                # see section 5
  status: candidate           # draft | candidate | published | deprecated | retired
  implementation: <path in wukong> (<function>)
  episodes: <id>, <id>
---
```

The body has these sections:

| Section | Content |
|---|---|
| What it answers | and what it does not; a reader must not stretch it to a nearby question |
| Inputs and assumptions | what goes in, which frame, what is assumed about the sensor and scene |
| Method | steps any language can follow; why this way and not the obvious one |
| Setting the parameters | how to calibrate them on your own data, with wukong's values as an example only |
| Pitfalls | failures seen, each linked to its episode, with the defence |
| Evidence | the level, conditions and numbers, and what is missing |
| Not validated | conditions never tested |
| Reference implementation | a link to wukong's code; no copy, so the two cannot drift apart |
| Evaluate your own implementation | how to run `scripts/evaluate.py` with another function |

`scripts/evaluate.py` takes any implementation through a plain function interface and
scores it on every case. It exits with status 1 if a case fails. `./scripts/check.sh`
runs it for every skill with wukong's own implementation, so the code and the skill
cannot disagree unnoticed.

## 5. Evidence levels and publishing

| Level | Meaning |
|---|---|
| E0 | Episodes only |
| E1 | A rule, cases, and an evaluation the reference implementation passes |
| E2 | Also passes cases from conditions not used to develop it (held out) |
| E3 | Also passes cases from the real world |

A level says how far a reader can trust the skill, so it is always stated. A skill tested
only in Gazebo says so.

Status:
- `draft`: being written.
- `candidate`: complete, at E1 or above.
- `published`: also passed a blind test.
- `deprecated`: to be retired; its description starts "Deprecated: use ...".
- `retired`: superseded or found wrong. The skill stays, with the reason.

The owner approves every change of level or status. Claude proposes.

**Blind test.** It checks that the skill teaches, not just that the code works:
1. Give two fresh agents the same task: implement the capability.
   - Both work in an empty directory with the cases meant for development.
   - Neither may read wukong's source.
   - One agent also gets `SKILL.md`.
2. Score both with `scripts/evaluate.py` on all cases, including the ones they did not
   see.
3. The skill passes if the agent with it passes every case.

The agent without it shows what the skill adds. When both pass, the skill adds little for
that task, and that result is recorded too. The task, both results and the date go in the
skill's Evidence section.

Agents' results vary from run to run. To publish, or after a MAJOR change, run each arm
three times and report k/3. A single run is a smoke test. Run the no-skill arm early too,
while the skill is a draft: what it gets wrong is what the skill must teach.

The with-skill agent sometimes writes a better implementation than wukong's. That
implementation becomes a challenger (section 8); it does not replace wukong's code
without the usual development steps.

## 6. In the workflow

- When a fix teaches something: write the episode, cut its cases, and update or start
  the skill, all in the same commit.
- At the end of a milestone, read the episodes since the last one. Collect the ones that
  support the same capability, and propose new skills or level changes.
- Old development notes (OBSTACLE_AVOIDANCE.md section 9, the re-checks in PLAN.md) are
  not converted wholesale. When a skill needs one of them, write it up as an episode,
  marked E0 evidence if its data are gone.

## 7. How wukong uses its own skills

A skill nobody uses goes stale. wukong uses its own skills in three ways:

1. **Code implements the skill.** For a geometric skill, wukong's function is the
   reference implementation. `check.sh` runs the skill's cases against it on every check
   (`evaluate.py --check`). A case added to the skill therefore binds wukong's code at
   once: it passes, or it is marked as a known failure with a reason.
2. **Prompts read the skill.** For a skill that a language model applies, such as judging
   from a photo where one townhouse ends, wukong's prompt is built from the skill's text.
   Improving the skill then changes wukong's behaviour, and there is no second copy to
   keep in step. None exists yet; the first one will set the pattern.
3. **The coding agent reads the skill.** `.claude/skills/<name>` links to each skill. A
   coding agent working on wukong loads a skill when its description matches the task.
   This is also a running test of whether the skill is readable.

`scripts/check_knowledge.py`, run by `check.sh`, keeps these links honest:
- the implementation that `metadata.implementation` names exists, and its source names
  the skill back (`knowledge/skills/<name>`);
- the `.claude/skills` link exists;
- episodes and skills cite each other;
- the header, version, changelog and case fields are well formed.

## 8. How a skill evolves

Based on the practice collected in the sources below, scaled to a project with a few
episodes a week.

**What triggers a revision.** Each trigger ends in a commit, or in a dated "no change"
line in the changelog:
- a case fails in `check.sh`;
- a new episode cites the skill;
- data from a new condition arrive (another range, scene, sensor, or the real world);
- a blind test: the skill arm fails, or the no-skill arm passes as well;
- a reader from another project reports a problem;
- the review at the end of a milestone.

An agent wanting tidier text is not a trigger.

**Allowed changes.** Each is a small diff that cites the episode or case behind it:
- **Add** a case, a pitfall, or a "Not validated" condition.
- **Edit** one section.
- **Support**: cite a new episode that agrees.
- **Contradict**: an episode or a Correction that disagrees. Two unresolved
  contradictions call for a review of the skill.
- **Narrow** the scope ("What it answers") instead of adding special cases.
- **Split** a skill that grows past 500 lines or covers more than one capability.
- **Deprecate**, then **retire**.

Not allowed:
- Regenerating `SKILL.md` as a whole. Wholesale rewrites lose details ("context
  collapse"), and repeated summarising drifts towards short generic advice ("brevity
  bias").
- Changing an existing case's data or truth. Add a corrected case, and mark the old one
  `superseded` with the reason.
- Moving a `heldout` case to `dev` without a changelog line.
- A change to Method or Setting the parameters without a case that fails before it and
  passes after.

**Versions.** `metadata.version` is MAJOR.MINOR:
- MAJOR: the `evaluate.py` interface, a truth, the pass rule, or the scope changes.
- MINOR: new cases, pitfalls, wording.

`CHANGELOG.md` in the skill gives each version, newest first, under Added, Changed,
Deprecated, Removed, Fixed. Each entry states the evidence level, the case counts
(dev / held out / private) with results, and the episodes. A version once committed is
not edited; the next change is a new version.

**The regression gate**, on every commit that touches a skill or its implementation:
1. The reference implementation passes every case but its known failures.
2. The trivial baselines each fail some case.
3. After a MAJOR change, or before publishing: the blind test, three runs per arm, old
   SKILL.md against new.

**Held-out cases.** New conditions enter as `heldout` and are scored once, before any
tuning. Once a held-out failure has driven a change, the case moves to `dev`, with a
changelog line. E2 needs held-out cases that nothing was tuned on: a reused held-out set
stops measuring anything.

**Challengers.** Another implementation that passes a superset of the cases (from a
blind test, a paper, another project) is recorded in the skill as a challenger. Adopting
it in wukong is development work: a flight-behaviour change is also flown in simulation.

**Retirement.**
- Deprecate a skill when:
  - another skill passes a superset of its cases;
  - an episode shows it is wrong inside its own conditions, and narrowing cannot help;
  - its implementation is gone.
- It stays deprecated for at least one milestone. Its description starts
  "Deprecated: use ...", so agents stop choosing it.
- Then retire it with the reason and `superseded_by`. The files stay, and its cases may
  still be run.
- Episodes are never retired; they get Corrections.

**Sources.**
- Anthropic, Skill authoring best practices:
  https://platform.claude.com/docs/en/agents-and-tools/agent-skills/best-practices
- skill-creator: https://github.com/anthropics/skills/tree/main/skills/skill-creator
- Demystifying evals for AI agents:
  https://www.anthropic.com/engineering/demystifying-evals-for-ai-agents
- Agent Skills specification: https://agentskills.io/specification
- ExpeL (insights: add, edit, upvote, downvote): https://arxiv.org/abs/2308.10144
- Agentic Context Engineering (incremental updates, context collapse, brevity bias):
  https://arxiv.org/abs/2510.04618
- Voyager (only verified skills enter the library): https://arxiv.org/abs/2305.16291
- Dynamic Cheatsheet (faulty heuristics get amplified): https://arxiv.org/abs/2504.07952
- SkillsBench (curated skills beat self-generated ones; small skills beat exhaustive
  ones): https://arxiv.org/abs/2602.12670
- The ML Test Score (compare with the previous model; test a simple baseline):
  https://research.google/pubs/pub46555/
- The reusable holdout:
  https://research.google/blog/the-reusable-holdout-preserving-validity-in-adaptive-data-analysis/
- Model cards (results by condition): https://arxiv.org/abs/1810.03993
- SIMPLER (trust simulation only if it ranks methods as the real world does):
  https://arxiv.org/abs/2405.05941
- Keep a Changelog: https://keepachangelog.com/en/1.1.0/
