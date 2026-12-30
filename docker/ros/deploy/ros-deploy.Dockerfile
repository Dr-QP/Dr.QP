ARG ROS_DISTRO=lyrical

ARG OVERLAY_WS=/opt/ros/overlay_ws
ARG GIT_SHA=main
ARG GIT_REPO=https://github.com/Dr-QP/Dr.QP.git
ARG BUILD_IMAGE=ghcr.io/dr-qp/$ROS_DISTRO-ros-desktop:edge

# The `ros` tags are literal, because Renovate cannot write a digest to a tag that holds a
# variable. Change them together with ROS_DISTRO.
# multi-stage for caching
FROM ros:lyrical-ros-base@sha256:fcc6bb91c41241d25100fd7129cc3d290de08d43befef14f6fa091c7ff4bfed5 AS cacher

# clone overlay source
ARG OVERLAY_WS
ARG GIT_SHA
ARG GIT_REPO

WORKDIR $OVERLAY_WS/src
RUN printf '%s\n' \
      "repositories:" \
      "  drqp:" \
      "    type: git" \
      "    url: ${GIT_REPO}" \
      "    version: ${GIT_SHA}" \
      > ../overlay.repos \
    && vcs import ./ < ../overlay.repos

FROM $BUILD_IMAGE AS builder

# The build image sets a `bash -euo pipefail` shell, and a child image inherits it.
# ROS setup files read variables that are not set, so `-u` stops them.
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]

ARG OVERLAY_WS

WORKDIR $OVERLAY_WS
COPY --from=cacher $OVERLAY_WS/src/ $OVERLAY_WS

ARG DEPLOY_PACKAGE="drqp_brain"
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update \
    && rosdep update \
    && rosdep install --ignore-src -y \
      --from-paths "$OVERLAY_WS/drqp/packages/runtime" \
                   "$OVERLAY_WS/drqp/packages/vendor"

ARG OVERLAY_MIXINS="ninja rel-with-deb-info"
# hadolint ignore=SC2086
RUN . "/opt/ros/$ROS_DISTRO/setup.sh" \
    && colcon build \
      --packages-up-to \
        "$DEPLOY_PACKAGE" \
      --mixin $OVERLAY_MIXINS

# Wheels for the overlay's Python requirements. The deployment image has no
# compiler, and some requirements (lgpio) publish no wheel for its Python.
RUN --mount=type=bind,readonly,source=.,target=/deploy-scripts \
    /deploy-scripts/install-overlay-python-requirements.py \
      --wheel-dir /opt/wheels "$OVERLAY_WS/install"

# deployment
FROM ros:lyrical-ros-base@sha256:fcc6bb91c41241d25100fd7129cc3d290de08d43befef14f6fa091c7ff4bfed5 AS deploy

ARG OVERLAY_WS
ARG DEPLOY_USER=rosdeploy
ARG DEPLOY_UID=1001
ARG DEPLOY_GID=1001

WORKDIR $OVERLAY_WS
COPY --from=builder $OVERLAY_WS/install $OVERLAY_WS/install

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    --mount=type=bind,readonly,source=.,target=/deploy-scripts \
    /deploy-scripts/use-azure-ubuntu-mirror.sh \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
      liblgpio1 \
      python3-pip \
    && rosdep update \
    && rm -f "$OVERLAY_WS/install/COLCON_IGNORE" \
    && rosdep install --ignore-src -y \
      --from-paths "$OVERLAY_WS/install" \
      -t exec

RUN --mount=type=bind,readonly,source=.,target=/deploy-scripts \
    --mount=type=bind,from=builder,source=/opt/wheels,target=/opt/wheels \
    PIP_FIND_LINKS=/opt/wheels \
    /deploy-scripts/install-overlay-python-requirements.py \
      "$OVERLAY_WS/install"

ENV OVERLAY_WS=$OVERLAY_WS
ENV ROS_DISTRO=$ROS_DISTRO

RUN groupadd -g "$DEPLOY_GID" "$DEPLOY_USER" \
    && useradd -l -m -u "$DEPLOY_UID" -g "$DEPLOY_GID" "$DEPLOY_USER" \
    && chown -R "$DEPLOY_USER:$DEPLOY_USER" "$OVERLAY_WS"
USER $DEPLOY_USER

COPY ./ros_entrypoint.sh /
ENTRYPOINT ["/ros_entrypoint.sh"]

CMD ["ros2", "launch", "drqp_brain", "bringup.launch.py"]
