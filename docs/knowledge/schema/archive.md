# Archive

Finished work is archived. `data/archive/` has the folder `next-release` and one
folder for each cut version that has not been pruned. Each folder has the
subfolder that its documents were in: `plans/`, `bugs/`, `backlog/`, `adr/`, or
a retired type's folder. Archived documents are neither re-verified nor
maintained: no schema is bound under `data/archive/`, and `check-anchors` does
not read it.

- The session that closes a plan, a bug, a task, or an ADR moves it with
  `iwe rename` to `data/archive/next-release/<folder>/` in the same change that
  closes it. The stage table of each type shows which stages are in the archive.
- The release cut moves all documents under `next-release` to the folder of the
  version, and keeps the subfolders.
- The folder is the only record of the release of a document. No document has a
  `released` field. A document that no plan closed is part of the release that
  was open when the document closed.
- `architecture/` and `features/` hold retired types: a system design note, with
  the alternatives that were rejected, and a proposal of what users must get,
  written before the work.
- A released version's folder may be pruned: it is deleted, and git history
  keeps it. `next-release` is never pruned. A link into a pruned folder becomes
  the link's plain text, and a `sources` entry for a pruned document is dropped.
- The `ship-records` check fails when a document is in the incorrect folder for
  its stage.
