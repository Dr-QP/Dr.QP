# CAD Guidelines

All CAD in this repository is Python using build123d. Do not introduce CadQuery or other CAD
libraries. [The decision record](../docs/knowledge/data/architecture/cad-as-code.md) gives the
reasons.

## Environment

CAD uses the workspace environment: the `cad` dependency group in the root `pyproject.toml`, locked
in the root `uv.lock`. Do not create a second project or lockfile. Run scripts from the repository
root:

```bash
uv run --only-group cad python cad/<part>.py
```

The geometry kernel, `nanocct`, loads the system libraries `libX11.so.6` and `libGL.so.1`, also when
no window opens. On Ubuntu, the packages `libx11-6` and `libgl1` provide them.

## Files

- **Python source** is the source of truth for every part we design.
- **`cad/vendor/`** holds STEP models of bought parts (servos, boards, cameras, batteries). They are
  inputs: commit them unmodified, and record the source and license of each in
  `cad/vendor/README.md`.
- **`cad/build/`** holds exported STEP and STL files. They are build outputs: Git ignores them, and
  nobody edits them by hand.
- **Robot meshes** in `packages/runtime/drqp_control/meshes/` are committed, because the URDF loads
  them. Export them from the CAD source in metres, with the origin and orientation the URDF expects.

## Writing Code

- Do not write build123d calls from memory. First check the installed source, or the
  [documentation](https://build123d.readthedocs.io) for the pinned version.
- Model parts in builder mode (`with BuildPart()` blocks). Do not mix modes in a file. Assemblies
  position and join finished parts, so this rule does not apply to them.
- Select geometry with typed selectors (`sort_by(Axis.Z)`, `filter_by(GeomType.CIRCLE)`), never by
  index into an unsorted list.
- Make dimensions named parameters at the top of the file, not literals in the geometry.
- Define a dimension that several parts share once, and import it.
- Joint offsets must match `packages/runtime/drqp_control/urdf/`. Cover each one with a test that
  compares the CAD value with the URDF.
- Every part script runs headless, asserts that the result is valid, asserts its volume and bounding
  box within a tolerance stated in the file, and exports STEP.

## Version Policy

- build123d is pre-1.0 and its API changes between releases. `build123d` and `nanocct` are pinned to
  exact versions (`==`).
- Renovate is disabled for both in `.github/renovate.json`. Do not remove that rule.
- Never bump either one as a side effect of other work, "upgrade all" steps included. Upgrade only
  on explicit request.

## Upgrade Procedure (Only When Asked)

1. Review first and change nothing. Read the release notes of every version between the pin and the
   target. List each breaking change with the files here that it affects. Post the list and wait for
   approval.
2. After approval, bump both pins to versions that work together, and migrate the affected code in
   the same pull request, with no unrelated changes.
3. Record the volume and bounding box of every part before and after the bump. Include the
   comparison in the pull request, and explain any geometry difference.
4. If a change cannot be migrated cleanly, stop and report it instead of working around it.
