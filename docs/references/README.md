# References

Reports of technical research done for Wukong: how other projects, papers and products
handle a problem the project has met. They are kept so that the owner, contributors and
later work can see what was read and what was concluded from it.

A report is a snapshot of its date. It is not updated when the project's design moves on;
a later report on the same subject is added beside it. What the project does with a
report's conclusions is in [the plan](../PLAN.md) and the design documents, not here.

| Date | Report | Question |
|---|---|---|
| 2026-12-17 | [Bound the house before flying close](2026-12-17-target-building-outline-and-inspection-planning.md) | How do autonomous drone systems fix which building is the target and plan its inspection with short-range depth sensing, and which of the project's problems are already documented? |
| 2026-12-22 | [Keep a checked way down ready, and let the control loop only choose](2026-12-22-emergency-landing-after-a-sudden-battery-drop.md) | When a multirotor's battery fails suddenly near a house and trees, how do others choose where to come down and how to get there, keep the choice fast, and handle a way that cannot be flown? |
| 2027-01-01 | [Hover when the commander is gone, and keep the fallback on board](2027-01-01-losing-the-onboard-computer-or-the-model.md) | What do others have a drone do when the onboard computer that commands it stops, or when a model it reaches over a network does not answer? |

## Adding a report

- Search before designing a rule for a new class of failure, and keep the search bounded.
- Name the file `YYYY-MM-DD-subject.md` and add a row to the table above.
- Cite every source with a link, and say how far it was read (the page, the abstract only,
  a search snippet only). Mark the report's own inferences as inferences.
- Say what was not found. "Nothing found" after a brief search is weak evidence and is
  written as such.
- Keep the owner's real site out of it, as everywhere in the repository: no address,
  coordinates or anything else that reveals the location.
