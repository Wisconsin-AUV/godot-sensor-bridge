#!/bin/sh
# Rebuild the `addon` branch: the history of addons/sensor_stream/ with that folder as the
# repository root, so a project can mount it with
#   git submodule add -b addon <repo-url> addons/sensor_stream
# The split is deterministic, so rebuilding only appends commits that touched the addon.
set -eu
cd "$(git rev-parse --show-toplevel)"
git subtree split --prefix=addons/sensor_stream -b addon-split >/dev/null
git branch -f addon addon-split
git branch -D addon-split >/dev/null
echo "addon -> $(git rev-parse --short addon)"
