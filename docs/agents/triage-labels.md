# Triage Labels

The engineering skills speak in terms of five canonical triage roles. This file maps those roles to the label strings on `open-astro/AlpacaBridge`. These labels sit beside, not instead of, the type, priority and size groups every issue must carry ([issue tracker](issue-tracker.md)).

| Label in mattpocock/skills | Label in our tracker | Meaning                                  |
| -------------------------- | -------------------- | ---------------------------------------- |
| `needs-triage`             | `needs-triage`       | Maintainer needs to evaluate this issue  |
| `needs-info`               | `needs-info`         | Waiting on reporter for more information |
| `ready-for-agent`          | `ready-for-agent`    | Fully specified, ready for an AFK agent  |
| `ready-for-human`          | `ready-for-human`    | Requires human implementation            |
| `wontfix`                  | `wontfix`            | Will not be actioned                     |

When a skill mentions a role (e.g. "apply the AFK-ready triage label"), use the corresponding label string from this table.

Every open issue that is not exempt (see the end of this section) carries one of these labels, and `needs-triage` is the default. The `Issue labels` workflow (`.github/workflows/issue-labels.yml`) adds `needs-triage` to an open issue that has none of the five, whatever type, priority or size labels it has, and removes it when one of the other four is set. So:

- File an issue that is already briefed with its state label (`ready-for-agent` or `ready-for-human`) in the create command. Leave the state out only when a maintainer still has to evaluate it.
- To triage an issue, add its new state label; `needs-triage` goes by itself.
- To send an issue back to triage, remove its state label. Adding `needs-triage` next to another state does not work: the workflow removes it.

Issues opened by a bot, or labelled `dependencies`, `github_actions` or `wayfinder:*`, do not get `needs-triage` from the workflow.
`scheduled-failure.yml` sets it on the issues it opens, because GitHub starts no workflow for an issue opened with the Actions token.
