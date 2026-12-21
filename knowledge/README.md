# wukong knowledge base

This directory holds what the wukong project learned while building a drone that
inspects house gutters. Each item is written so that another robot project can reuse it.
The intended reader is an AI agent, or a person, solving a problem on the chain from
vision to recognition to action. The goal is to save them the exploration it cost us.

## What is here

- **[skills/](skills/)**: capabilities in the [Agent Skills](https://agentskills.io)
  format. Each one has:
  - a `SKILL.md` saying what it answers, how to do it, how to set its parameters, the
    pitfalls, and the evidence;
  - evaluation cases (`assets/`);
  - a script that scores any implementation on those cases (`scripts/evaluate.py`).
- **[episodes/](episodes/)**: the development events the skills are distilled from. Each
  episode records what happened, why, what changed, the evidence and the lesson, with
  the conditions of that one case listed apart.

| Skill | Version | Evidence | Status | In short |
|---|---|---|---|---|
| [ground-height-from-histogram](skills/ground-height-from-histogram/SKILL.md) | 1.0 | E1 | candidate | The ground's height from 3D points, and when the ground is not in view |
| [channel-bottom-in-view](skills/channel-bottom-in-view/SKILL.md) | 1.0 | E1 | candidate | How much of a gutter's bottom a camera sees over its lip, before judging a photo |
| [budget-on-a-reading-that-stops](skills/budget-on-a-reading-that-stops/SKILL.md) | 0.1 | E1 | draft | What to budget on when a reading goes old or stops, and when that itself ends the job |

Each skill's `CHANGELOG.md` says what changed between versions and on what evidence.

## How far to trust a skill

Every skill states its evidence level. Read it before relying on the skill.

| Level | Meaning |
|---|---|
| E0 | Episodes only |
| E1 | A rule, evaluation cases, and a reference implementation that passes them |
| E2 | Also passes cases from conditions not used to develop it |
| E3 | Also passes real-world cases |

A skill is **published** once an agent that had only the skill (not wukong's code)
implemented it and passed every case. **Candidates** have not passed that blind test yet.
A **deprecated** skill names its replacement in its description.

Some cases are marked as known failures of wukong's own implementation. They show where
the method is weak; read them before relying on the skill.

Most evidence so far comes from simulation: Gazebo, a PX4 X500 quadcopter with a depth
camera, and generated houses. Each skill's "Not validated" section says what that leaves
open.

## Using a skill

1. Read the `SKILL.md`, in particular "What it answers", "Inputs and assumptions" and
   "Pitfalls".
2. Calibrate the parameters on your own data as described; wukong's values are examples
   only.
3. Score your implementation:
   `python3 knowledge/skills/<name>/scripts/evaluate.py --impl your_module:your_function`

How the knowledge base is maintained: [docs/KNOWLEDGE.md](../docs/KNOWLEDGE.md).
License: Apache-2.0, like the rest of the repository.
