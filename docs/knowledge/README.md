# Dev workspace

[![OKF
v0.2](https://img.shields.io/badge/OKF-v0.2%20conformant-blue)](https://github.com/GoogleCloudPlatform/knowledge-catalog/blob/main/okf/SPEC.md)

**Memory for your coding agent.** A ready-to-use markdown knowledge base for a
software project: what the product is, how it must behave, what's planned,
shipped, broken, and released — structured as a queryable graph your agent reads
at the start of every session and writes back to before it ends.

Agents are good at writing code and bad at remembering why. Chat history
evaporates, and the reasons behind last month's design decision evaporate with
it. This workspace is the fix: a system of record the agent maintains as it
works, so every session starts with context instead of archaeology.

It is also a conformant [Open Knowledge
Format](https://github.com/GoogleCloudPlatform/knowledge-catalog/blob/main/okf/SPEC.md)
v0.2 bundle — an open standard for agent-maintained knowledge — so your project
graph is portable to any OKF consumer, not locked to one tool. Every document
carries a `type`, provenance (`sources`) and lifecycle (`stage`, `rank`,
`stale_after`) live in frontmatter, and conformance is checked in CI on every
commit. No document lists the others, and a work item's state lives only in its
own file, so parallel pull requests rarely conflict in the graph.

## Quickstart

1. **Use this template** (GitHub → *Use this template*) or clone it — either
   standalone next to your code, or as a `docs/` folder inside your repo.

2. **Install [IWE](https://iwe.md)** — the CLI that gives the graph its queries,
   renames, and validation:

   ```bash
   brew install iwe-org/iwe/iwe
   ```

3. **Open the workspace in your coding agent** (Claude Code, or anything that
   reads `AGENTS.md`) and say: **"run the setup"**. The setup skill reads your
   codebase, drafts the product doc and the first guides from it, asks you only
   what the code can't answer, and deletes the example documents.

## How you use it

**Day one.** Run the setup. For an existing codebase it's mostly reading — the
skill drafts from your code and you correct; greenfield, it's a short interview.

**Every session after.** The loop is: **explore**
(`"let's think about dark mode"` — a thinking partner that reads code and graph
but never implements) → **plan** (`"plan dark mode"` — files a plan with
verified code anchors, acceptance scenarios, and proposed ADRs) → **implement**
(`"work on the next task"` — executes the plan task-by-task, ticking checkboxes
as tests pass) → **verify** (`"is it ready to ship?"` — an optional standalone
check of tasks and acceptance scenarios against the actual code) → **ship**
(`"ship dark mode"` — invokes that verification as a mandatory gate, then
accepts the plan's ADRs, flips stages, and archives the finished work; a release
cut later writes the release page from the archive) → occasionally **weekly**
(`"weekly digest"` — what moved, what's stuck, what's next). Enter and leave the
loop anywhere — invoking Ship directly still runs its verification gate. Each
step leaves the graph consistent, so the next session — or the next agent —
picks up exactly where this one stopped.

Ask questions against the graph instead of re-reading the codebase:

```bash
iwe find --filter '{type: plan, stage: done}' -f keys               # what shipped
iwe find --filter '{rank: {$exists: true}}' --sort rank:1 -f keys    # the build order
iwe find --references data/adr/0001-timer-counts-wall-clock-time -f keys  # what cites this ADR
```

## What's inside

```
data/
├── index.md                            # the graph root
├── product.md                          # the document that each session reads first
├── plans/
├── bugs/
├── adr/
├── as-built/
├── findings/
├── guides/
├── releases/
├── backlog/
├── someday/
└── archive/
```

The documents in `schema/` define each of these: what the document type holds,
its frontmatter, its body, and its stages.

Every document carries typed, schema-validated frontmatter —
`iwe schema validate` is the commit gate. Relationships are links, not fields;
the `*.example.md` docs show every convention on a small fictional app and are
deleted by setup.

`AGENTS.md` is the agent's operating manual. `SCHEMA.md` and the documents in
`schema/` are the only definition of the document types.

## Built on IWE

[IWE](https://iwe.md) treats markdown files as a graph: a link on its own line
makes the target a child document, so the links between documents are structure,
not convention. The CLI queries it (`iwe find`, `iwe tree`), refactors it safely
(`iwe rename` updates every reference), and validates it
(`iwe schema validate`). Editor support (VSCode, Neovim, Zed, Helix) via LSP.

## Acknowledgments

This workspace adapts the WHEN/THEN scenario format from
[OpenSpec](https://github.com/Fission-AI/OpenSpec)'s spec-driven workflow. A
plan holds its scenarios in its own document, without OpenSpec's change bundles
or its merge into canonical specs. The ADR format follows the `ADR-FORMAT.md` of
the [mattpocock/skills](https://github.com/mattpocock/skills) repository. The
workspace shape follows its sibling template,
[marketing-workspace](https://github.com/iwe-org/marketing-workspace).

## License

MIT — see `LICENSE.md`.
