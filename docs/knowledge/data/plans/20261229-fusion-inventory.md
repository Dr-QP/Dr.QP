---
type: plan
description: Commit an inventory of the Fusion project and the command that refreshes it, so an agent finds a design without opening Fusion.
created: 2026-12-29
release: internal
sources:
- id: guide
  resource: docs/source/Howto/fusion-mcp.md
- id: rules
  resource: cad/AGENTS.md
---

# Fusion inventory

## Context

The Fusion design is the reference for the dimensions of the parts that are
being [rebuilt as CAD code](../architecture/cad-as-code.md). Fusion offers no
overview of it. Several files share a name, and the file list does not show
which ones the robot uses or which ones have sketches. To find out, an agent has
to open the files one by one, on a computer where Fusion runs.

The goal: an agent answers these questions from the checkout, with Fusion
closed:

- Which file holds a part, and what ID opens it?
- Which files does a full robot use, and how often?
- Does a file have sketches and dimensions, or only a finished shape?
- How large is each body?

## Approach

Two things are committed under `cad/fusion/`:

- `inventory.json`, the data. Agents query it with `jq`. Nobody edits it by
  hand.
- `inventory.py`, the command that writes it. It talks to the MCP server of
  Fusion directly, so it works in a session without the `fusion` tools. It uses
  only the Python standard library.

The two scripts that run inside Fusion are files of their own, next to the
command, so the linters check them: `list_files.py` lists the project and
`scan_design.py` describes the open document. The command sends their text with
`readOnly` set to `true`.

**Coverage.** The inventory covers the `f3d` files directly in the project root,
`Parts`, `Rpi5`, and `PhantomX Hexapod MKIII`. These hold the newest full robots
and every file that `All in one Rpi5` refers to. The other folders hold
experiments, older assemblies, and parts of other projects. The folder names are
a constant in the command and a field in the data, so a reader can tell "not
covered" from "does not exist".

**Data.** One entry for each file, sorted by path, name, and ID:

| Field                     | Content                                                                                                                                     |
| ------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| `id`                      | The file ID that opens the document                                                                                                         |
| `path`, `name`, `version` | As in Fusion. Names are not unique, IDs are                                                                                                 |
| `parametric`              | Whether the design has a history                                                                                                            |
| `parameters`              | Named parameters, with their expressions                                                                                                    |
| `timeline`                | Number of steps in the history, by kind                                                                                                     |
| `components`              | The components the file itself owns: name, number of uses, sketches, sketch dimensions, and each body with its volume in mm³ and size in mm |
| `uses`                    | The components that belong to other files: file ID, name, component name, and number of uses                                                |

`components` and `uses` are separate, so a part is described once, in its own
file. The values of sketch dimensions stay in Fusion: a rebuild has to look at
the sketch anyway.

**Refresh.** The command lists the project, then opens only the files whose ID
and version are not in the inventory yet. It writes the inventory after each
file, so an interrupted run continues where it stopped. A file that left the
project leaves the inventory. After a change to the fields, delete
`inventory.json` and run the command again: a full scan opens about 90 files and
takes several minutes.

**Safety.** The command follows the rules in the Fusion guide:

- It never sends `save`, or either of the confirmations that `close` takes for
  unsaved changes. According to the server's tool description, Fusion then does
  not close a document with unsaved changes.
- `open` reports `alreadyOpen` and `isDirty`. A document that was already open
  is scanned and stays open. One with unsaved changes is not scanned.
- Before it records or closes a document, the command checks that the scan
  reports the ID it asked for. The person at the computer may have switched
  documents.
- A file that is skipped or fails keeps its old entry. The command names it,
  goes on, and exits with an error at the end.

`close` acts on the active document. A person who switches documents between the
scan and `close` can still have the wrong one closed, though never with unsaved
changes. The guide must therefore ask to leave Fusion alone during a run (Task
4).

**Assumption.** The repository is public, so the names, folders, and IDs of the
covered files become public. An ID opens a file only for an account that has
access to it.

## Implementation Steps

### Task 1: The command refreshes an inventory from a Fusion server

**Files:** `cad/fusion/inventory.py`, `cad/fusion/list_files.py`,
`cad/fusion/scan_design.py`, `cad/tests/test_fusion_inventory.py`

Write each test first. The tests run the command against a small HTTP server in
the test, which plays Fusion: it keeps a list of files and of open documents,
and records the requests.

- [ ] A test starts without an inventory, runs the command, and finds an entry
  for each covered `f3d` file and none for a file in another folder.
- [ ] `test_only_a_changed_file_is_opened` raises the version of one file, runs
  the command again, and finds that only this file was opened.
- [ ] A test removes a file from the server and finds its entry gone.
- [ ] A test finds a document that was already open still open after the run,
  and every other one closed.
- [ ] `test_unsaved_changes_are_left_alone` marks an open document as changed
  and finds its old entry kept, its name in the output, and a non-zero exit
  code.
- [ ] A test lets the server report another document than the requested one, and
  finds that it was neither recorded nor closed.
- [ ] A test lets one file fail and finds the files after it recorded, and a
  non-zero exit code.
- [ ] `test_missing_server_changes_nothing` runs the command without a server
  and finds the inventory unchanged, and a message that names the Fusion guide.
- [ ] A test finds `readOnly` set to `true` on every script that was sent, and
  no `save` and no confirmation in any request.

### Task 2: The inventory is recorded from the real project

**Files:** `cad/fusion/inventory.json`

**Closed by:** the implementing session, with Fusion and the tunnel open on the
maintainer's computer.

- [ ] `python3 cad/fusion/inventory.py` exits with 0 and writes an entry for
  each covered file.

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

- **GIVEN** an inventory, and one covered file with a newer version in Fusion
- **WHEN** the command runs
- **THEN** it opens this file only, and replaces its entry
- **Test:**
  `cad/tests/test_fusion_inventory.py@test_only_a_changed_file_is_opened`

### Scenario: Leave the user's work alone

- **GIVEN** a covered document that is open in Fusion with unsaved changes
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

- `ruff check cad/fusion cad/tests` and
  `ruff format --check cad/fusion cad/tests` pass.

- This prints `12`:

  ```bash
  jq '(.files[] | select(.name == "F2").id) as $f2
    | .files[] | select(.name == "All in one Rpi5").uses[]
    | select(.id == $f2).count' cad/fusion/inventory.json
  ```

- Each `jq` query in the Fusion guide runs on `cad/fusion/inventory.json` and
  returns a result.

- The entry of F2 in `cad/fusion/inventory.json` has `parametric` false and one
  body of 7336.3 mm³.

## Out of scope

- Rebuilding a part, and the order to rebuild them in.
- Values of sketch dimensions, and exported shapes or pictures.
- The folders the inventory does not cover, and electronics files.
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
