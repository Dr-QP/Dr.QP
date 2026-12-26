# Digest-pinned so a Renovate bump rebuilds the ROS development image against a newer base.
# The pin lives under docker/**, inside the `ros` path filter, so merging the bump runs
# that build. Renovate manages it through the agentdev-devcontainer rule in .github/renovate.json.
#
# The base supplies Ubuntu 26.04, the `dev` account, systemd as PID 1 with the nested Docker
# engine, the agent CLIs, mise, and the Dev Container lifecycle commands, which its
# `devcontainer.metadata` label declares. This image adds ROS, the C/C++ toolchain, and the
# Xpra desktop (Xpra, Mesa, Xvfb, VirtualGL) that serves the ROS GUI tools. The tools in
# mise.toml are in neither image: scripts/install-toolchain installs them in the checkout's
# Dev Container.
ARG FROM_IMAGE=ghcr.io/plume-works/agentdev-devcontainer:edge@sha256:0e1f31b1bf7dec83964cdc337a082a8d6de117b1973aa7342961cba82c6dabfd

# Only the Ansible step mounts this uv; the image carries none.
FROM docker.io/astral/uv:0.14.0@sha256:63f073253f2826c7776cfd6072c08003422c4ada0ed87c7edc734ad2358f2c7f AS uv

FROM $FROM_IMAGE

SHELL ["/bin/bash", "-euo", "pipefail", "-c"]

ARG ROS_DISTRO=lyrical
ENV ROS_DISTRO=$ROS_DISTRO

ARG CLANG_VERSION=20
ARG OVERLAY_WS=/opt/ros/overlay_ws

# colcon's mixins and metadata, outside every home directory: the account's home is a
# per-container volume, and a GitHub Actions `container:` job runs with another HOME.
ENV COLCON_HOME=/opt/colcon

# The base image carries no Ansible, so uv runs the pinned release for this one step and
# leaves nothing installed. python3-apt is what Ansible's apt modules import.
# renovate: datasource=pypi depName=ansible-core
ARG ANSIBLE_CORE_VERSION=2.22.1

# Ubuntu packages come from the Azure mirror instead of the base image's snapshot pin.
RUN --mount=type=bind,readonly,source=deploy/use-azure-ubuntu-mirror.sh,target=/tmp/use-azure-ubuntu-mirror.sh \
    /tmp/use-azure-ubuntu-mirror.sh

# Install ROS.
#
# The base image already provides the generic development environment, so this
# playbook is only the ROS delta -- see docker/ros/ansible/playbooks/20_ros_setup.yml.
# It runs as root, with privilege escalation off because there is nothing to escalate to:
# nothing it writes belongs in a home directory.
#
# `cd` (not WORKDIR) into /ros-scripts/ansible: that path only exists for the
# duration of this RUN's bind mount, so WORKDIR would break later build steps.
# hadolint ignore=DL3003
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    --mount=type=bind,readonly,source=.,target=/ros-scripts \
    --mount=type=bind,readonly,from=uv,source=/uv,target=/tmp/uv \
    apt-get update \
    && apt-get install -y --no-install-recommends python3-apt \
    && cd /ros-scripts/ansible \
    && UV_NO_CACHE=1 UV_PYTHON_DOWNLOADS=never \
      /tmp/uv tool run --python /usr/bin/python3 --from "ansible-core==${ANSIBLE_CORE_VERSION}" \
      ansible-playbook playbooks/20_ros_setup.yml \
        -i inventories/localhost.yml \
        -vvv \
        -e "ansible_python_interpreter=/usr/bin/python3 \
            ansible_become=false \
            clang_version=$CLANG_VERSION \
            ros_distro=$ROS_DISTRO \
            colcon_setup_home=$COLCON_HOME \
            rosdep_update_user_cache=false \
            install_xpra_desktop=true \
           " \
    && chmod -R a+rX "$COLCON_HOME"

WORKDIR $OVERLAY_WS

# The display the drqp-xpra user unit serves, and its HTML5 client's port.
ENV DISPLAY=:100
EXPOSE 14500

# Force clang installed in /usr/lib/llvm-${CLANG_VERSION}/bin to be the default in docker
ENV PATH="/usr/lib/llvm-${CLANG_VERSION}/bin:$PATH"
ENV CC=clang
ENV CXX=clang++

# The base image keeps systemd as PID 1, so this is not the entrypoint. It is installed for
# `docker run --entrypoint /ros_entrypoint.sh`, which sources ROS and the overlay before the
# command.
COPY --chmod=755 deploy/ros_entrypoint.sh /ros_entrypoint.sh
