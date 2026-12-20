# Xpra Desktop

Installs the browser-reachable desktop of the development image: Xpra with its
HTML5 client, Mesa OpenGL, Xvfb, and VirtualGL. A systemd user unit,
`drqp-xpra.service`, runs the `drqp-xpra` launcher, which serves display `:100`
on port 14500.

The role edits unit symlinks with `systemctl` offline, so it runs in an image
build. It also disables the base image's `agentdev-xpra.service` when the base
still ships it, so only one server binds the port.

## Variables

| Variable                            | Default                                                 | Description                                 |
| ----------------------------------- | ------------------------------------------------------- | ------------------------------------------- |
| `xpra_desktop_launcher_path`        | `/usr/local/bin/drqp-xpra`                              | Where the launcher is installed.            |
| `xpra_desktop_service_name`         | `drqp-xpra`                                             | The systemd user unit's name.               |
| `xpra_desktop_xpra_repo_url`        | `https://xpra.org`                                      | Xpra APT repository.                        |
| `xpra_desktop_xpra_key_url`         | `https://xpra.org/xpra.asc`                             | Key that signs the Xpra repository.         |
| `xpra_desktop_virtualgl_repo_url`   | `https://packagecloud.io/dcommander/virtualgl/any/`     | VirtualGL APT repository.                   |
| `xpra_desktop_virtualgl_key_url`    | `https://packagecloud.io/dcommander/virtualgl/gpgkey`   | Key that signs the VirtualGL repository.    |
| `xpra_desktop_packages`             | Mesa, Xvfb, and Xpra's Python helpers                   | Packages installed without recommendations. |
| `xpra_desktop_masked_units`         | The `xpra` package's system server sockets and services | Units masked so they never hold the port.   |
| `xpra_desktop_superseded_user_unit` | `agentdev-xpra.service`                                 | The base image's unit, disabled when found. |

The role reads `system_arch` and `system_dist` from `extra_facts`.

## Example

```yaml
- hosts: all
  become: true
  roles:
    - extra_facts
    - xpra_desktop
```

Manage the server inside the container:

```bash
systemctl --user restart drqp-xpra
drqp-xpra --help
```
