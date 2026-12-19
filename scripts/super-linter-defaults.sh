#!/usr/bin/env bash

# Shared Super-Linter defaults. Callers may override the image with the
# SUPER_LINTER_IMAGE environment variable or their own command-line option.
# shellcheck disable=SC2034 # Sourced by Super-Linter wrapper scripts.
SUPER_LINTER_DEFAULT_IMAGE="ghcr.io/super-linter/super-linter:v8.5.0"

# zizmor is installed by the base image (ghcr.io/plume-works/agentdev-devcontainer),
# which pins it in its own toolchain, so there is no local variable to read the
# version from. This records the version that image provides.
#
# The base image is the authority: pre-commit and CI container jobs run its zizmor.
# No Super-Linter release ships the same version, so
# validate-super-linter-tool-versions.sh checks this declaration against the real
# `zizmor --version` wherever the binary is on PATH and only reports the
# Super-Linter version. Bump this when the base image bumps zizmor.
# shellcheck disable=SC2034 # Sourced by Super-Linter wrapper scripts.
BASE_IMAGE_ZIZMOR_VERSION="1.32.0"
