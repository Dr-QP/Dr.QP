# Clang Role

This Ansible role installs and configures Clang/LLVM for C++ development.

It installs the requested version from the distribution's own archive when the
archive carries it, and falls back to [apt.llvm.org](https://apt.llvm.org)
otherwise. Both paths install the same package set.

## Role Variables

| Variable        | Description                   | Default |
| --------------- | ----------------------------- | ------- |
| `clang_version` | Clang/LLVM version to install | `20`    |

## Example Usage

```yaml
- name: Install Clang
  hosts: all
  become: true
  roles:
    - { role: clang, tags: ['clang'] }
```

## Notes

The role adds Clang to `PATH` system-wide for both shells, through
`/etc/bash.bashrc` and `/etc/fish/conf.d/clang.fish`. A Docker image needs the
path in its environment as well, for processes no shell starts:

```dockerfile
ENV PATH=/usr/lib/llvm-{{ clang_version }}/bin:$PATH
```
