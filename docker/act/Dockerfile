ARG DISTRO_VERSION=24.04

# One stage for each version, because Renovate cannot write a digest to a tag that holds a
# variable. BuildKit pulls only the stage that DISTRO_VERSION selects.
FROM ghcr.io/catthehacker/ubuntu:act-24.04 AS base-24.04
FROM ghcr.io/catthehacker/ubuntu:act-22.04 AS base-22.04

FROM base-${DISTRO_VERSION}

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update \
    && apt-get -yq install --no-install-recommends --no-install-suggests moby-engine iptables
