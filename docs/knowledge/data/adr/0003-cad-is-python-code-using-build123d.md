---
type: adr
stage: accepted
sources:
- id: rules
  resource: cad/AGENTS.md
- id: pins
  resource: pyproject.toml
- id: renovate
  resource: .github/renovate.json
- id: old-design
  resource: docs/source/Dev/designs.md
---

# CAD is Python code using build123d

Robot parts are redesigned from scratch as parametric Python models with
build123d, and the Fusion design is a reference for dimensions only. Source code
gives readable diffs, reviews, and tests in Git, and lets the CAD, the robot
model, and the kinematics check the same dimensions. build123d is a dependency
group of the one workspace project, which keeps CAD usable together with the
notebooks and `drqp_kinematics` in one environment. `build123d` and its geometry
kernel, `nanocct`, are pinned to exact versions and move only when a person
asks: build123d is before 1.0, Renovate merges updates on its own once the
checks pass, and a bump could change the geometry of a part with no person
looking at it. This is an exception to [ADR-0001 of
agent-main](https://github.com/plume-works/agent-main/blob/main/docs/knowledge/data/adr/0001-one-renovate-standard-for-every-repository.md),
by which updates of any size merge on their own.

## Considered Options

- **Claude 3D Builds.** It exports finished shapes, and the CAD source must be
  editable files kept in Git.
- **Fusion as the master design.** Its files give no readable diffs, and the
  existing design is not a clean base.
- **CadQuery.** One CAD library keeps the code consistent.
- **A separate project for the CAD code.** It would freeze every CAD dependency,
  but split the workspace into two environments.

## Consequences

- The version limits of build123d apply to the whole workspace. They hold
  `webcolors` at 24.8.
- Lock file maintenance still moves the other dependencies of build123d. The
  volume and bounding box checks of each part have to catch a change in
  geometry, so `CAD finished` has to be a required check on `main`.
- Every CI job that installs all dependency groups also installs build123d.
- An environment that runs CAD scripts needs `libX11` and `libGL`.
