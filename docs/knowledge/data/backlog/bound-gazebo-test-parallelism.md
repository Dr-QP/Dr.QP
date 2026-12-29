---
type: task
description: Gazebo launch tests run with unlimited CTest parallelism, which makes physics timing and measured motion unstable.
stage: pending
priority: medium
rank: 300
created: 2026-12-24
sources:
- id: ci
  resource: .github/workflows/ci.yml
- id: tests
  resource: packages/simulation/drqp_gazebo/test/CMakeLists.txt
- id: run
  resource: https://github.com/Dr-QP/Dr.QP/actions/runs/29560942132
---

# Bound Gazebo test parallelism

CI sets `CTEST_PARALLEL_LEVEL` to blank, so CTest picks the number of parallel
jobs. The `drqp_gazebo` launch tests set a timeout but no limit on how many run
together. In the CI run listed in the sources, four Gazebo processes ran at the
same time, and the same motion test measured different travel on each attempt.

Limit how many Gazebo tests run at once, for example with a CTest
`RESOURCE_LOCK` or `PROCESSORS` property. Other tests stay parallel. Compare
total job time and measured travel before and after.
