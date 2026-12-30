# CAD Guidelines

All CAD in this repository is Python using build123d. Do not introduce CadQuery or other CAD
libraries. [The decision record](../docs/knowledge/data/adr/0003-cad-is-python-code-using-build123d.md) gives the
reasons.

The old Fusion design is a reference for dimensions. [The Fusion guide](../docs/source/Howto/fusion-mcp.md)
explains how an agent reads it, and the rules that keep it unchanged.

## Environment

CAD uses the workspace environment: the `cad` dependency group in the root `pyproject.toml`, locked
in the root `uv.lock`. Do not create a second project or lockfile. Run scripts from the repository
root:

```bash
uv run --only-group cad python cad/<part>.py   # check and export one part
uv run --only-group cad pytest cad/tests       # check all parts
```

The geometry kernel, `nanocct`, loads the system libraries `libX11.so.6` and `libGL.so.1`, also when
no window opens. On Ubuntu, the packages `libx11-6` and `libgl1` provide them.

## Files

- **Python source** is the source of truth for every part we design.
- **`cad/vendor/`** holds STEP models of bought parts (servos, boards, cameras, batteries). They are
  inputs: commit them unmodified, and record the source and license of each in
  `cad/vendor/README.md`. When the license does not allow that, model the part in Python from its
  dimensions and link the source.
- **`cad/build/`** holds exported STEP and STL files. They are build outputs: Git ignores them, and
  nobody edits them by hand.
- **`cad/onshape/`** holds the FeatureScript that Onshape assemblies need. Git is the source; the
  copy in Onshape is pasted from it.
- **Robot meshes** in `packages/runtime/drqp_control/meshes/` are committed, because the URDF loads
  them. After a change to a part, export them again with
  `uv run --only-group cad python cad/robot.py packages/runtime/drqp_control/meshes`. A test
  compares the meshes, and the masses of the leg parts in the URDF, with the parts.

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
- Every part script runs headless and states the expected volume and bounding box of its part. It
  exports through `cad/part_io.py`, which checks them within its tolerances, checks that the result
  is valid, and writes STEP.
- The volume does not show a hole that moved. Probe the position of each hole pattern in a test.
- A builder links to its parent only inside one function. In a helper function, pass the sketch on:
  `extrude(sketch.sketch, amount=...)`.

## Connectors and Assemblies

Parts are assembled in Onshape, which only receives exports.
[The decision record](../docs/knowledge/data/adr/0004-parts-are-assembled-in-onshape-through-exported-connectors.md) gives the reasons.
[The Onshape guide](../docs/source/Howto/onshape.md) covers the account, API key, and agent tools.
A connector is a named frame where another part attaches. Mates use connectors, so a part can change
shape without breaking an assembly.

- Give every part a `CONNECTORS` dictionary, built from its named parameters. Never repeat a number.
- Joined connectors face each other: their origins and X axes coincide, and their Z axes are
  opposite. In Python, place parts with `join()` from `cad/part_io.py`, so the fit tests check the
  frames that Onshape uses.
- Point Z out of the seating face. On a turning joint, that is also the axis. When a part is held
  from both sides, put Z along the screws, in opposite directions on the two parts.
- Test every joint for overlap. A test that only compares frames passes when Z points the wrong way.
- Put X where the joint is at angle zero.
- Treat the names as an interface. Moving a connector is safe. Renaming or removing one breaks the
  mates that use it, so a
  test pins the names and frames.
- Keep each part a single solid: the **Part connector** feature accepts only one.

`export()` writes the connectors to `<name>-connectors.json`, next to the STEP file.

### Add a Part to Onshape

1. Import `<name>.step` and `<name>-connectors.json` into the `Dr.QP Robot` document. Name the part
   in its Part Studio: Onshape does not take the name from the file.
2. In the Part Studio, add one **Part connector** feature for each connector: select the JSON file
   and type the name.
3. In the assembly, mate these connectors, not faces, edges, or holes. When
   the parts overlap instead of facing each other, flip the primary axis of the mate.

### Update a Part in Onshape

Update both files in their existing tabs. Do not import them as new tabs: mates stay with the old
ones. The part, its connectors, and the mates follow without further steps.

After a change to `cad/onshape/part_connector.fs`, paste it into the **Part connector** Feature Studio
of the document.

## Three Versions of Every Part

Every part we model has three versions, built in the same file from the same named parameters and in
the same frame:

| Version       | Shows                                                    | Use it for                        | Files                       |
| ------------- | -------------------------------------------------------- | --------------------------------- | --------------------------- |
| High fidelity | Everything another part, screw or nut can touch          | Onshape, fit tests, and printing  | `<name>.step`, `<name>.stl` |
| Low fidelity  | Plain blocks and cylinders, with every hole in its place | Drawing the robot, in many copies | `<name>-low.stl`            |
| Collision     | Boxes and prisms                                         | Simulated contact                 | `<name>-collision.stl`      |

- `build_part(high_fidelity=...)` builds the first two, and `build_collision()` the third. `build()`
  returns all three as a `CadPart`. The flag has no default, so a caller always picks a version.
- Each version contains the more detailed one, and all share one bounding box. So the low-fidelity
  version only fills in: it leaves out notches, pockets, recesses, chamfers and tapers, and draws
  what sticks out at its full size.
- A small part with fewer than 100 triangles may use one shape for all three. Say so in its
  docstring.
- Connectors and hole positions are the same in the high- and low-fidelity versions.
- Leave out of both what nothing attaches to, such as labels and small fillets. Name it in the
  docstring of the file.
- The collision model has at most 150 triangles. Keep it tight where another link moves past: the
  robot simulates self-collision, so a loose shape blocks a joint.
- `cad/part_io.py` checks these rules, except the holes, and exports the files. State the expected
  volume of the high- and low-fidelity versions.
- List a new part in `PARTS` in `cad/tests/test_parts.py`.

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
