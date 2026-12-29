---
type: architecture
description: Why parts are assembled in Onshape, and why its mates use connectors exported from the CAD source.
sources:
- id: rules
  resource: cad/AGENTS.md
- id: export
  resource: cad/part_io.py
- id: feature
  resource: cad/onshape/part_connector.fs
---

# Parts are assembled in Onshape through exported connectors

## Decision

Parts are designed in Python, [as CAD code](cad-as-code.md). Onshape only
assembles them. Nobody models or edits a part there. One document holds all
parts and the assembly.

Each part names the frames where other parts attach, its connectors. The export
writes them to a JSON file next to the STEP file. A FeatureScript feature,
`Part connector`, reads that file in Onshape and creates a mate connector from
it. Assemblies mate those connectors only.

[The CAD guidelines](../../../../cad/AGENTS.md) hold the working rules and the
steps in Onshape.

## Why

- The connectors come from the same parameters as the shape, so a mate moves
  with the design.
- The Python tests place parts by the same frames. They check the fit and
  compare the offset with the robot model before Onshape sees a part.
- A mate refers to the connector feature, not to a face or an edge, so it does
  not depend on Onshape finding the same geometry in a changed file.
- When both files are updated in their tabs, Onshape rebuilds the part, the
  connectors, and the mates in the same document on its own.

## Rejected alternatives

- **Mate connectors typed in by hand at an offset from the origin:** they stay
  at the old position when the design moves, and Onshape reports no error.
- **Mates on faces, edges, or holes:** they follow simple changes, but Onshape
  has to match the old geometry to the new. They also cannot mark a point
  without geometry, such as the middle between two mounting holes.
- **A document for each part:** the assembly would then use saved versions, so
  every change of a part needs a new version and an updated reference. Git
  already keeps the versions.
- **Parts modeled in FeatureScript:** the code only runs in Onshape, where
  neither Git nor the tests see it.

## Consequences

- The FeatureScript exists twice, in Git and in the Onshape document. A change
  has to be pasted there.
- Renaming a connector breaks the mates that use it.
- Uploading an export to Onshape is a manual step.
- Documents of a free Onshape account are public.
