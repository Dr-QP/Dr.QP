ARG DISTRO_VERSION=24.04

# One stage for each version, because Renovate cannot write a digest to a tag that holds a
# variable. BuildKit pulls only the stage that DISTRO_VERSION selects.
FROM ghcr.io/catthehacker/ubuntu:act-24.04@sha256:a264d48dcffe106e7a287f6959b7670606d34b451e3740c8121b64f90efdce2d AS base-24.04
FROM ghcr.io/catthehacker/ubuntu:act-22.04@sha256:154f933a635b2d6dbda63ebb87e211671e2569d1157e1f807133ec884c846cdc AS base-22.04

FROM base-${DISTRO_VERSION}

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update \
    && apt-get -yq install --no-install-recommends --no-install-suggests moby-engine iptables
