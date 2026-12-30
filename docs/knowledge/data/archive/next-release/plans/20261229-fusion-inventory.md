---
type: plan
description: Commit an inventory of the robot's Fusion assembly and the parts it links to, and the command that refreshes it, so an agent finds a design without opening Fusion.
created: 2026-12-29
release: internal
sources:
- id: guide
  resource: docs/source/Howto/fusion-mcp.md
- id: rules
  resource: cad/AGENTS.md
stage: cancelled
---

# Fusion inventory

## Context

The Fusion design is the reference for the dimensions of the parts that are
being [rebuilt as CAD
code](../../../adr/0003-cad-is-python-code-using-build123d.md). The project also
holds experiments, old versions, and several files with the same name. The file
list does not show which ones the robot uses or which ones have sketches. To
find out, an agent has to open the files one by one, on a computer where Fusion
runs.

The goal: an agent answers these questions from the checkout, with Fusion
closed:

- Which file holds a part, and what ID opens it?
- Which files does the robot use, and how often?
- Does a file have sketches and dimensions, or only a finished shape?
- How large is each body?

## Approach

Two things are committed under `cad/fusion/`:

- `inventory.json`, the data. Agents query it with `jq`. Nobody edits it by
  hand.
- `inventory.py`, the command that writes it. It talks to the MCP server of
  Fusion directly, so it works in a session without the `fusion` tools. It uses
  only the Python standard library.

The scripts that run inside Fusion are files of their own, next to the command,
so the linters check them: `look_up_files.py` returns the name, folder, and
version of files by ID, `scan_design.py` describes the open document, and
`active_document.py` returns only its ID. The command sends their text with
`readOnly` set to `true`.

**Coverage.** The inventory starts from the main assembly, `All in one Rpi5`,
and covers only that file and the files it links to, directly or through another
file. The ID of the main assembly is a constant in the command and a field in
the data. The command looks files up by ID. After a run that exits with 0, a
file missing from the inventory is not used by the main assembly.

**Data.** One entry for each file, sorted by folder, name, and ID:

| Field                       | Content                                                                                                                                              |
| --------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------- |
| `id`                        | The file ID that opens the document                                                                                                                  |
| `folder`, `name`, `version` | As in Fusion. Names are not unique, IDs are                                                                                                          |
| `parametric`                | Whether the design has a history                                                                                                                     |
| `parameters`                | Named parameters, with their expressions                                                                                                             |
| `timeline`                  | Number of steps in the history, by kind                                                                                                              |
| `components`                | The components the file itself owns: name, number of uses, sketches, sketch dimensions, and `bodies`, each with its `volume` in mm³ and `size` in mm |
| `uses`                      | The components that belong to other files: file ID, name, component name, and number of uses                                                         |

`components` and `uses` are separate, so a part is described once, in its own
file. The values of sketch dimensions stay in Fusion: a rebuild has to look at
the sketch anyway.

**Refresh.** The command looks up the main assembly, and opens it when its
version is not in the inventory yet. Its `uses` name the linked files. The
command looks those up too, and opens only the ones whose version is not in the
inventory. It writes the inventory after each file, so an interrupted run
continues where it stopped. A file that the assembly no longer links to leaves
the inventory. When the main assembly cannot be scanned, the command stops,
because its links are not known. After a change to the fields, delete
`inventory.json` and run the command again: a full scan opens every file in the
inventory, about 25.

**Safety.** The command follows the rules in the Fusion guide:

- It never sends `save`, or either of the confirmations that `close` takes for
  unsaved changes. According to the server's tool description, Fusion then does
  not close a document with unsaved changes.
- `open` reports `alreadyOpen` and `isDirty`. A document that was already open
  is scanned and stays open. One with unsaved changes is not scanned.
- The person at the computer may switch documents during a run. The command
  records a scan only when it reports the ID that was asked for.
- The command closes each document it opened, also when the scan failed. Right
  before that, it asks for the ID of the active document, and does not close
  another one. It names a document that it had to leave open, and exits with an
  error at the end.
- A file that is skipped or fails keeps its old entry. The command names it,
  goes on with the next linked file, and exits with an error at the end.

`close` acts on the active document. A person who switches documents between
that check and `close` can still have the wrong one closed, though never with
unsaved changes. The guide must therefore ask to leave Fusion alone during a run
(Task 4).

**Assumption.** The repository is public, so the names, folders, and IDs of the
main assembly and its linked files become public. An ID opens a file only for an
account that has access to it.

## Implementation Steps

### Task 1: The command refreshes an inventory from a Fusion server

**Files:** `cad/fusion/inventory.py`, `cad/fusion/look_up_files.py`,
`cad/fusion/scan_design.py`, `cad/fusion/active_document.py`,
`cad/tests/test_fusion_inventory.py`

Write each test first. The tests run the command against a small HTTP server in
the test, which plays Fusion: it keeps the files, their links, and the open
documents, and records the requests.

- [ ] A test starts without an inventory, runs the command, and finds entries
  for exactly the main assembly and its linked files, nested links included, and
  none for another file of the project.
- [ ] `test_only_a_changed_file_is_opened` raises the version of one file, runs
  the command again, and finds that only this file was opened.
- [ ] A test removes a link from a new version of the main assembly and finds
  the entry of that file gone.
- [ ] A test finds a document that was already open still open after the run,
  and every other one closed.
- [ ] `test_unsaved_changes_are_left_alone` marks an open document as changed
  and finds its old entry kept, its name in the output, and a non-zero exit
  code.
- [ ] A test switches to another document after `open`, and finds that document
  neither recorded nor closed, the requested one named in the output, and a
  non-zero exit code.
- [ ] A test lets the scan of one linked file fail and finds its document
  closed, the files after it recorded, and a non-zero exit code.
- [ ] A test lets the main assembly fail and finds the inventory unchanged, and
  a non-zero exit code.
- [ ] `test_missing_server_changes_nothing` runs the command without a server
  and finds the inventory unchanged, and a message that names the Fusion guide.
- [ ] A test finds `readOnly` set to `true` on every script that was sent, and
  no `save` and no confirmation in any request.

### Task 2: The inventory is recorded from the real assembly

**Files:** `cad/fusion/inventory.json`

**Closed by:** the implementing session, with Fusion and the tunnel open on the
maintainer's computer.

- [ ] `python3 cad/fusion/inventory.py` exits with 0 and writes an entry for the
  main assembly and each file it links to.

### Task 3: A second run opens nothing

**Closed by:** the implementing session, with Fusion and the tunnel open on the
maintainer's computer.

- [ ] The command, run again, opens no document and leaves `inventory.json`
  unchanged.

### Task 4: Agents find the inventory

**Files:** `cad/AGENTS.md`, `docs/source/Howto/fusion-mcp.md`

- [ ] `cad/AGENTS.md` tells agents to look a Fusion design up in
  `cad/fusion/inventory.json` before they open Fusion, and lists `cad/fusion/`
  under `## Files`.
- [ ] The Fusion guide has a section on the inventory: its fields and coverage,
  the refresh command, and the request to leave Fusion alone during a run.
- [ ] The section has one tested `jq` query for each question in `## Context`.

## Spec changes

None — no behavioral change of the robot.

## Acceptance

### Scenario: Find a part without Fusion

- **GIVEN** a checkout, and no connection to Fusion
- **WHEN** an agent looks up the files that `All in one Rpi5` uses
- **THEN** it gets each file's ID and number of uses, with F2 used 12 times
- **AND** the entry of F2 shows a design without history, and one body of 7336.3
  mm³
- **Checked at ship:** `cad/fusion/inventory.json`

### Scenario: Refresh after a change

- **GIVEN** an inventory, and one linked file with a newer version in Fusion
- **WHEN** the command runs
- **THEN** it opens this file only, and replaces its entry
- **Test:**
  `cad/tests/test_fusion_inventory.py@test_only_a_changed_file_is_opened`

### Scenario: Leave the user's work alone

- **GIVEN** a linked document that is open in Fusion with unsaved changes
- **WHEN** the command needs to scan it
- **THEN** the document stays open and unsaved, and its old entry stays
- **AND** the command names the document and exits with an error
- **Test:**
  `cad/tests/test_fusion_inventory.py@test_unsaved_changes_are_left_alone`

### Scenario: Fusion is not reachable

- **GIVEN** no server on port 27182
- **WHEN** the command runs
- **THEN** it exits with an error that points to the Fusion guide, and the
  inventory is unchanged
- **Test:**
  `cad/tests/test_fusion_inventory.py@test_missing_server_changes_nothing`

## Verification

- `uv run --only-group cad pytest cad/tests/test_fusion_inventory.py` passes.

- `uvx ruff@0.17.8 check cad/fusion cad/tests` and
  `uvx ruff@0.17.8 format --check cad/fusion cad/tests` pass.

- This prints `12`:

  ```bash
  jq '(.files[] | select(.name == "F2").id) as $f2
    | .files[] | select(.name == "All in one Rpi5").uses[]
    | select(.id == $f2).count' cad/fusion/inventory.json
  ```

- This prints nothing, so every linked file has an entry:

  ```bash
  jq -r '[.files[].id] as $ids | .files[] | select(.name == "All in one Rpi5")
    | .uses[] | select(.id | IN($ids[]) | not).name' cad/fusion/inventory.json
  ```

- Each `jq` query in the Fusion guide runs on `cad/fusion/inventory.json` and
  returns a result.

- This prints `[false,[7336.3]]`:

  ```bash
  jq -c '.files[] | select(.name == "F2")
    | [.parametric, [.components[].bodies[].volume]]' cad/fusion/inventory.json
  ```

## Out of scope

- Rebuilding a part, and the order to rebuild them in.
- Values of sketch dimensions, and exported shapes or pictures.
- Files of the project that the main assembly does not link to.
- A scheduled refresh. Fusion runs on a personal computer, so a person starts
  it.

## Key references

Verified anchor points (line numbers as of 2026-12-29):

- `cad/AGENTS.md:7` — the pointer to the Fusion guide
- `cad/AGENTS.md:24` — `## Files`
- `docs/source/Howto/fusion-mcp.md:48` — `## Reading a design`, with the rules
  for agents and the example script
- `docs/source/Howto/fusion-mcp.md:93` — `## Limits`
- `cad/tests/conftest.py:6` — puts `cad/` on the import path
- `.github/workflows/cad.yml:76` — runs `cad/tests` in CI
- `.github/workflows/cad.yml:80` — runs every `cad/*.py`, which leaves out
  `cad/fusion/`
