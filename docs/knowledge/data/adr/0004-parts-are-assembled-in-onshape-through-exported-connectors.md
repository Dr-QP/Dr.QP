---
type: adr
stage: accepted
sources:
- id: rules
  resource: cad/AGENTS.md
- id: export
  resource: cad/part_io.py
- id: feature
  resource: cad/onshape/part_connector.fs
---

# Parts are assembled in Onshape through exported connectors

Onshape only assembles the parts that [the CAD
code](0003-cad-is-python-code-using-build123d.md) defines, and nobody models or
edits a part there. Each part names the frames where other parts attach, its
connectors. The export writes them next to the STEP file, a FeatureScript
feature turns them into mate connectors, and assemblies mate those only. The
connectors come from the same parameters as the shape, so a mate moves with the
design. The Python tests place parts by the same frames, so they check the fit
before Onshape sees a part. A mate does not depend on Onshape finding the same
face or edge in a changed file, and Onshape rebuilds the assembly when both
files are updated in their tabs.

## Considered Options

- **Mate connectors typed in by hand** at an offset from the origin. They stay
  at the old position when the design moves, and Onshape reports no error.
- **Mates on faces, edges, or holes.** Onshape has to match the old geometry to
  the new, and they cannot mark a point without geometry, such as the middle
  between two mounting holes.
- **A document for each part.** The assembly would then use saved versions, so
  every change of a part needs a new version and an updated reference. Git
  already keeps the versions.
- **Parts modeled in FeatureScript.** The code runs only in Onshape, where
  neither Git nor the tests see it.

## Consequences

- The FeatureScript exists twice, in Git and in the Onshape document. A change
  has to be pasted there.
- Renaming a connector breaks the mates that use it.
- Uploading an export to Onshape is a manual step.
- Documents of a free Onshape account are public.
