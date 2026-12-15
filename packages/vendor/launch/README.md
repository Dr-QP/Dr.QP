# ROS 2 Launch Framework

Vendored copy of the `launch` package from the fork and revision recorded in
[source-info.yaml](source-info.yaml).

The fork adds one change to upstream: `ExecuteLocal` kills the subprocesses a
launched process leaves behind
([ros2/launch#632](https://github.com/ros2/launch/pull/632), not merged). This
workspace needs it for Gazebo. `gz sim` runs its server as a child of a wrapper
process, and without the change the server outlives the launch that started it.
The next launch in the same test run then finds the old controller manager and
its controller spawners fail with `Controller already loaded`.

`launch_pytest` is not vendored: the ROS 2 Lyrical release carries the same
sources. Retire this copy once the change above ships in the ROS distribution.

- [License](LICENSE)
- [Contribution Guide](CONTRIBUTING.md)
- [Upstream documentation](https://docs.ros.org/en/rolling/p/launch/)
