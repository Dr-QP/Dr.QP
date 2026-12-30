# Index file

`data/index.md` is a reserved filename of OKF (the Open Knowledge Format), not a
concept document. It has no `type`, and `okf-index.yaml` checks it. Its only
frontmatter is `okf_version: "0.2"`. The body is `#` sections of link bullets.
Each bullet is a Markdown link to a tracker, then `-`, then the `description` of
that document.

The index lists the trackers and no other document, so it changes only when a
tracker is added or removed. A query by `type` or a folder listing gives the
documents of a type. The graph has no `data/log.md`, which OKF makes optional.
