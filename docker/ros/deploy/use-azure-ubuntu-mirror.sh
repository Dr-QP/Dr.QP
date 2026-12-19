#!/usr/bin/env bash
# Point apt's Ubuntu sources at the Azure mirror, which GitHub-hosted runners reach
# at full speed, and drop any APT::Snapshot pin: snapshot.ubuntu.com has no mirrors
# and serves a cold image build at a few hundred kB/s.
#
# The Azure mirror carries amd64 and arm64 for Ubuntu 26.04, which serves both
# architectures from the main archive path.
set -euo pipefail

readonly MIRROR=http://azure.archive.ubuntu.com/ubuntu/

for conf in /etc/apt/apt.conf.d/*; do
  if grep -q 'APT::Snapshot' "$conf"; then
    rm -f "$conf"
  fi
done

for sources in /etc/apt/sources.list /etc/apt/sources.list.d/*.sources \
    /etc/apt/sources.list.d/*.list; do
  [[ -f $sources ]] || continue
  sed -i -E \
    "s#https?://(archive|security)\.ubuntu\.com/ubuntu/?#${MIRROR}#g" \
    "$sources"
done
