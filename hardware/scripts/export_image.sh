#!/usr/bin/env bash
set -euo pipefail
if [ "$#" -ne 1 ]; then
  echo "Usage: $0 /path/on/a/disk/with/enough/free/space/swarm-airlink.tar" >&2
  exit 2
fi
docker save swarm-airlink:2026-11-16 -o "$1"
sha256sum "$1" > "$1.sha256"
