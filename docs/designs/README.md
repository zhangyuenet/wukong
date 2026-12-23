# Designs for individual changes

Each design explains why a change was worth making, which alternatives were
considered, how it works and how the result was verified. The [project plan](../PLAN.md)
sets priorities. System documents such as the [obstacle-avoidance design](../OBSTACLE_AVOIDANCE.md)
describe how the parts work together.

## Writing a design

Copy [TEMPLATE.md](TEMPLATE.md) to a file named for the problem, such as
`sudden-battery-drop.md`. Write in English. Give enough context for someone new
to Wukong to understand the decision. Link to earlier work for detail.

- **Small, well-understood bug.** A sentence or two per section and a regression
  check can be enough. Purely editorial corrections need only a PR description.
- **New behaviour or changes across modules.** Aim for one or two pages. Explain
  what each module owns and how the parts interact.
- **Flight safety, state transitions or fault handling.** Spell out what can fail,
  who has control, time limits and fallback behaviour. Add a decision table or
  state diagram where it makes the cases easier to check.

## Choosing the scope

Ask whether the result would still be useful and complete if no further PR followed.
For example, if the goal is safe landing after a sudden battery drop, finding a
landing site alone leaves the goal unmet. Route selection, handling a blocked route,
fault injection and evidence of a safe landing belong in that same PR.

## Using the acceptance table

Before coding, agree on each ID, expected result and verification method. Include a
case that would catch the original failure. For example, a drone can land safely
even when the simulation failed to inject the fault under test.

| ID | Condition and expected outcome | How to verify | Observed result and evidence |
|---|---|---|---|
| AC1 | A safe landing with no sudden drop counts as “not injected” and earns no pass. | Score a simulation trace with steady drain and a safe landing. | Pending |

Before opening the PR, fill in the observed results and point to reproducible
evidence. Use the IDs in tests or the PR summary so a reviewer can trace each claim.
Keep the design with the change. The [review process](../CONVENTIONS.md#41-design-before-coding)
explains when to ask for approval and what to do if the design changes.
