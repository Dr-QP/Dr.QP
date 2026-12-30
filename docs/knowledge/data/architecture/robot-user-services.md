---
type: architecture
description: Why the robot's container services are systemd user units with lingering, not system units.
sources:
- id: ansible
  resource: docker/ros/ansible/playbooks/100_startup_service.yml
---

# Robot services as systemd user units

## Decision

`100_startup_service.yml` installs `drqp-control-service`,
`drqp-joystick-service`, and `drqp-docker-prune-service` as systemd user units
of the robot user, in `~/.config/systemd/user`. It enables lingering for that
user and removes the system units that earlier versions installed.

## Why

- A local session, a person's or an agent's, starts and stops the robot with
  `systemctl --user` and no `sudo` password.
- `docker stop` is no substitute: the units have `Restart=always`, so systemd
  starts the container again.
- The robot user is in the `docker` group, so its units need no other
  privileges.

## Rejected alternatives

- **System units with a sudoers or polkit rule:** also avoids the password, but
  adds a privilege rule to maintain.
- **System units with `User=`:** changes who runs the process, not who may
  control the unit.

## Consequences

- Lingering is required. Without it, the services start at login and stop at
  logout.
- A user unit cannot depend on `docker.service`, which belongs to the system
  manager. Each service waits for the Docker daemon in `ExecStartPre` and
  retries without a start limit.
- A user manager that started before its user joined the `docker` group cannot
  reach Docker. The playbook checks this before it removes the system units, and
  asks for a reboot.
