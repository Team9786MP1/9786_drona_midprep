#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /opt/airlink/install/setup.bash
set -u
if [ "$#" -gt 0 ]; then exec "$@"; fi
# The organizer's plain `docker run -p 8080:8080 IMAGE` must start a preview.
export AIRLINK_CONFIG="${AIRLINK_CONFIG:-/config/hardware.yaml}"
if [ ! -f "$AIRLINK_CONFIG" ]; then
  if [ "$AIRLINK_CONFIG" != /config/hardware.yaml ]; then
    echo "Configuration not found: $AIRLINK_CONFIG" >&2; exit 2
  fi
  export AIRLINK_CONFIG=/opt/airlink/config/hardware.yaml
fi
export AIRLINK_LINKS="${AIRLINK_LINKS:-0}"
export AIRLINK_ENABLE_FLIGHT="${AIRLINK_ENABLE_FLIGHT:-0}"
export AIRLINK_RUN_DIR="/data/hardware_$(date -u +%Y%m%dT%H%M%S)_${HOSTNAME}"
mkdir -p "$AIRLINK_RUN_DIR"
cp "$AIRLINK_CONFIG" "$AIRLINK_RUN_DIR/hardware.yaml"
cp /opt/airlink/SOURCE_MANIFEST.json "$AIRLINK_RUN_DIR/source_manifest.json"
cp /opt/airlink/BUILD_DEPENDENCIES.txt "$AIRLINK_RUN_DIR/build_dependencies.txt"
python3 /opt/airlink/scripts/preflight.py "$AIRLINK_CONFIG" --structural
exec ros2 launch drona_swarm hardware.launch.py config:="$AIRLINK_CONFIG"
