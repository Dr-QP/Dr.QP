# Rosdep Role

This Ansible role initializes and updates rosdep, the ROS dependency management tool used for installing system dependencies for ROS packages.

## Role Variables

| Variable                   | Description                                                                                               | Default |
| -------------------------- | --------------------------------------------------------------------------------------------------------- | ------- |
| `rosdep_update_user_cache` | Run `rosdep update` for `ros_user`. Disable when that account's home is not the one rosdep will run from. | `true`  |

## Example Usage

```yaml
- name: Setup rosdep
  hosts: all
  become: true
  roles:
    - { role: rosdep, tags: ['rosdep'] }
```

## Notes

Rosdep is a command-line tool for installing system dependencies for ROS packages. This role ensures that rosdep is properly initialized and updated, which is required for installing ROS packages and their dependencies.
