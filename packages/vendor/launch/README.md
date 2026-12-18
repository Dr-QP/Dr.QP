# ROS 2 Launch Framework

Vendored copy of the `launch` package from the fork and revision recorded in
[source-info.yaml](source-info.yaml).

The fork carries two changes on top of upstream `rolling`:

- `ExecuteLocal` kills the subprocesses a launched process leaves behind
  ([ros2/launch#632](https://github.com/ros2/launch/pull/632), not merged). This
  workspace needs it for Gazebo. `gz sim` runs its server as a child of a
  wrapper process, and without the change the server outlives the launch that
  started it. The next launch in the same test run then finds the old
  controller manager and its controller spawners fail with
  `Controller already loaded`.
- `LaunchService` wakes its run loop when a background task finishes. Upstream
  counts unfinished tasks as work in progress but does not wait on them, so the
  subprocess signalling above, which ends without emitting an event, would hang
  a launch that is shutting down after an action raised.

`launch_pytest` is not vendored: the workspace uses the 3.9.x release that ROS 2
Lyrical ships. `drqp_launch_testing`'s shutdown-behavior tests (see their
`SPEC.md`) pin down the retry and shutdown behavior this workspace relies on.
Retire this copy once the `ExecuteLocal` change above ships in the ROS
distribution.

- [License](LICENSE)
- [Contribution Guide](CONTRIBUTING.md)
- [Upstream documentation](https://docs.ros.org/en/rolling/p/launch/)
