---
type: architecture
description: Why Dr.QP's CAD is Python code using build123d in the main workspace, and why its version moves only on request.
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

## Decision

Robot parts are redesigned from scratch as parametric Python models with
build123d, in `cad/`. The Fusion design is a reference for dimensions only.
Bought parts, such as servos and boards, are imported as STEP when their license
allows committing it, and modeled from their dimensions when not.

Every part we model has three versions, built from the same parameters:

- **High fidelity** for assemblies, fit tests, and printing.
- **Low fidelity** for drawing the robot, which shows 18 servos at once.
- **Collision** for simulated contact. The simulated robot collides with itself,
  so this one is tight.

Each version contains the more detailed one. A clearance found with a simpler
version therefore also exists on the detailed part.

build123d is a dependency group of the one workspace project. It has no project,
lockfile, or environment of its own.

`build123d` and its geometry kernel, `nanocct`, are pinned to exact versions.
Renovate is disabled for both, and they move only when a person asks.

[The CAD guidelines](../../../../cad/AGENTS.md) hold the working rules. [Parts
are assembled in Onshape](onshape-assemblies.md).

## Why

- Source code gives readable diffs, reviews, and tests in Git.
- CAD, the robot model, and the kinematics can check the same dimensions.
- One project keeps CAD usable together with the notebooks and `drqp_kinematics`
  in one environment.
- build123d is pre-1.0, and Renovate merges updates on its own once checks pass.
  A bump could change part geometry with no person looking at it.

## Rejected alternatives

- **Claude 3D Builds:** the CAD source must be editable files kept in Git, and
  it exports finished shapes.
- **Fusion as the master design:** its files give no readable diffs, and the
  existing design is not a clean base.
- **CadQuery:** one CAD library keeps the code consistent.
- **A separate project for `cad/`:** it would freeze every CAD dependency, but
  split the workspace into two environments.

## Consequences

- build123d's version limits apply to the whole workspace. It holds `webcolors`
  at 24.8.
- Lock file maintenance still moves the other dependencies of build123d. The
  volume and bounding box checks of each part have to catch a change in
  geometry, so `CAD finished` has to be a required check on `main`.
- Every CI job that installs all dependency groups also installs build123d.
- An environment that runs CAD scripts needs `libX11` and `libGL`.
