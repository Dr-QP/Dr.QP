# Digest-pinned so a Renovate bump rebuilds the ROS development image against a newer base.
# The pin lives under docker/**, inside the `ros` path filter, so merging the bump runs
# that build. Renovate manages it through the agentdev-devcontainer rule in .github/renovate.json.
#
# The base supplies Ubuntu 26.04, the `dev` account, systemd as PID 1 with the nested Docker
# engine, the agent CLIs and catalog, and the Dev Container lifecycle commands, which its
# `devcontainer.metadata` label declares. This image adds ROS, the C/C++ toolchain, and the
# Xpra desktop (Xpra, Mesa, Xvfb, VirtualGL) that serves the ROS GUI tools.
ARG FROM_IMAGE=ghcr.io/plume-works/agentdev-devcontainer:edge@sha256:7577f4e451c6e6f6b0537b141e25b7ab6e0234de575066ee2bfd75d32440fe63

FROM $FROM_IMAGE

SHELL ["/bin/bash", "-euo", "pipefail", "-c"]

ARG ROS_DISTRO=lyrical
ENV ROS_DISTRO=$ROS_DISTRO

ARG CLANG_VERSION=20
ARG OVERLAY_WS=/opt/ros/overlay_ws

# colcon's mixins and metadata, outside every home directory: the account's home is a
# per-container volume, and a GitHub Actions `container:` job runs with another HOME.
ENV COLCON_HOME=/opt/colcon

# The base image carries no Ansible, so uvx runs the pinned release for this one step and
# leaves nothing installed. python3-apt is what Ansible's apt modules import.
# renovate: datasource=pypi depName=ansible-core
ARG ANSIBLE_CORE_VERSION=2.20.10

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
    apt-get update \
    && apt-get install -y --no-install-recommends python3-apt \
    && cd /ros-scripts/ansible \
    && UV_NO_CACHE=1 UV_PYTHON_DOWNLOADS=never \
      uvx --python /usr/bin/python3 --from "ansible-core==${ANSIBLE_CORE_VERSION}" \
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

# Lifecycle hooks the base image's runtime runs at the end of each phase, in name order.
# They are this workspace's additions to the create, start, and attach phases.
COPY --chmod=0755 desktop/hooks/created.d/ /etc/agentdev/hooks/created.d/
COPY --chmod=0755 desktop/hooks/started.d/ /etc/agentdev/hooks/started.d/
COPY --chmod=0755 desktop/hooks/attached.d/ /etc/agentdev/hooks/attached.d/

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
