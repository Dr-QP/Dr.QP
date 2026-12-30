# As-built records

An as-built record states one running system as it stands now: its parts, how
they connect, and the state that no tracked file gives. A record is not a
decision, a procedure, a measurement, or the output of a build.

- Path: `data/as-built/<slug>.md`. The slug names the system or the host.
- Frontmatter: `type: as-built`. The schema does not accept a `stage`.

A statement belongs in a record only when all three of these are true:

1. **It is true of the running system today.** A state that is intended and not
   yet confirmed on the system stays in the backlog task that confirms it.
2. **No tracked file states it.** A statement that a tracked file gives is a
   code anchor to that file, not a sentence.
3. **It is not a choice between alternatives.** A choice is an ADR, and the
   record links to it.

A statement that fails a test has a different home:

| The statement                                   | Home                             |
| ----------------------------------------------- | -------------------------------- |
| A tracked file gives it                         | The file, by a code anchor       |
| Someone picked it over a real alternative       | An ADR (`schema/adrs.md`)        |
| It is an alternative that was rejected          | An ADR (`schema/adrs.md`)        |
| It is a sequence of steps                       | A guide (`schema/guides.md`)     |
| It is a measurement that leaves a question open | A finding (`schema/findings.md`) |
| It is intended, and nobody confirmed it         | The backlog task that confirms   |
| It tells what changed, or what was tried        | Nowhere: git history records it  |

```yaml
---
type: as-built # required
description: One sentence that names the system and its role. # required
---
```

Body: an H1 of the form `<system> as built`, one paragraph that says what the
system is, then these sections in this order. Each section is optional, and the
schema permits no other section.

- `## Parts` — the hosts, guests, devices, and services of the system. A part
  that a tracked file defines is a code anchor to that definition.
- `## State outside the repository` — configuration that was made by hand, or
  that a device or an external account holds. Each item is one fact, and it ends
  with `Read:` and the command or the UI path that shows the fact on the running
  system.
- `## Constraints` — what the facts above forbid or require.
- `## Failure effects` — what stops and what continues when a part is lost.
- `## Decisions` — links to the ADRs in force for this system, with no other
  text.

These rules also apply:

- The change that alters a system edits its record in the same change. A plan
  has a task for each record that its work changes.
- The `check-anchors` check resolves each code anchor in a record on each
  commit.
- A record is read last and is not fully trusted. Before an action that is
  difficult to reverse, the reader runs the `Read:` of each fact that the action
  depends on, and corrects the record when the system disagrees.
- Each item under `## State outside the repository` is state that nothing
  manages. When a tracked file starts to manage it, a code anchor replaces the
  item. A record gets shorter with time.
- A reason is one clause on the fact that it explains. A reason that needs a
  sentence of its own is an ADR.
- A record has no rejected alternative, no history, no date, and no status of
  work in progress.
- A record never contains a secret value. It names the vault and the item.
