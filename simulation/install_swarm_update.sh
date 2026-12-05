#!/usr/bin/env bash
# Install the variable-size swarm + dashboard update into a workspace (default ~/plutox_ws).
# Every replaced file is backed up first. Files you edited yourself are reported.
set -euo pipefail
SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEST="${1:-$HOME/plutox_ws}"
[[ -d "$DEST/src/drona_swarm" ]] || { echo "No $DEST/src/drona_swarm found" >&2; exit 2; }
BACKUP="$DEST/.swarm_update_backup_$(date +%Y%m%d_%H%M%S)"
# sha256 of versions this update was written against (original archive, dashboard v1, update v2).
KNOWN="
a2e5316d658e4228315ec01e0a76d96603840e20dfa0795923062194d115651c src/drona_swarm/drona_swarm/core.py
ba99ab33d08ab4220eb9ffe24f74566ff128510f98502dce679244599b24e82c src/drona_swarm/drona_swarm/safety_math.py
828fbb26f3e027f78c69f73b0ff0786d032b87f143bf458b43d04dbb286df8f4 src/drona_swarm/drona_swarm/mission.py
652ac07303c24584d83c7ae508aec202c9b26c7f0621a03ffd3a8a7069a7065e src/drona_swarm/launch/gazebo.launch.py
75f204804c6cc46580545844670e42cbb479fb4a93e23066f39bfcc72766b984 src/drona_swarm/launch/indoor_rgbd.launch.py
23448e7c3fba81fef5b8728c61063fe24a61b40d0e52766c723653ad8bb7bafd src/drona_swarm/launch/indoor_rgbd.launch.py
f6091932198236c8b97241fcc3a413cb3cb8b0804eb3e09e59af2d8865b0c151 src/drona_swarm/setup.py
4e39da212c4f9b0a4be7a6672093ac69963d3daac2af26ac20769882172f1312 src/drona_swarm/setup.py
51751eceae3e01d64950914716087bea0937fbfa033ca07e6e0cc89862648eb6 src/drona_swarm/drona_swarm/core.py
d7ed033786937c2057cdf00423059b432caaae2479b577e29cbffa2caa79f1bf src/drona_swarm/drona_swarm/safety_math.py
216c9a57c8926b6e02e926672dbdf2aedfb1401f2e1d94fc82a8c307d6683af8 src/drona_swarm/drona_swarm/mission.py
96efbfa6ce61e1cb41d97ad80f7d783b6ad09bb79b2b9ed73005ee9935d2757f src/drona_swarm/launch/gazebo.launch.py
c5af85220c753325630bdd16e85cde00bf2fb988b685dfc3551a23513ef778de src/drona_swarm/launch/indoor_rgbd.launch.py
4e39da212c4f9b0a4be7a6672093ac69963d3daac2af26ac20769882172f1312 src/drona_swarm/setup.py
"
FILES=(
  src/drona_swarm/drona_swarm/core.py
  src/drona_swarm/drona_swarm/safety_math.py
  src/drona_swarm/drona_swarm/mission.py
  src/drona_swarm/drona_swarm/world_builder.py
  src/drona_swarm/drona_swarm/dashboard_core.py
  src/drona_swarm/drona_swarm/dashboard_server.py
  src/drona_swarm/web/dashboard.html
  src/drona_swarm/launch/indoor_rgbd.launch.py
  src/drona_swarm/launch/gazebo.launch.py
  src/drona_swarm/launch/dashboard.launch.py
  src/drona_swarm/setup.py
  scripts/swarm_dashboard.sh
  scripts/test_dashboard_offline.py
  scripts/test_variable_swarm_offline.py
  docs/DASHBOARD.md
  docs/VARIABLE_SWARM.md
)
edited=()
for f in "${FILES[@]}"; do
  if [[ -f "$DEST/$f" ]]; then
    sum="$(sha256sum "$DEST/$f" | cut -d' ' -f1)"
    if grep -q "^[0-9a-f]* $f\$" <<<"$KNOWN" && ! grep -q "^$sum $f\$" <<<"$KNOWN"; then
      edited+=("$f")
    fi
    mkdir -p "$BACKUP/$(dirname "$f")"; cp "$DEST/$f" "$BACKUP/$f"
  fi
  mkdir -p "$DEST/$(dirname "$f")"; cp "$SRC/$f" "$DEST/$f"
done
chmod +x "$DEST/scripts/swarm_dashboard.sh"
echo "Installed the swarm update into $DEST"
[[ -d "$BACKUP" ]] && echo "Backups of replaced files: $BACKUP"
if ((${#edited[@]})); then
  echo
  echo "NOTE: these files had local changes that the update replaced (originals are in the backup):"
  printf '  %s\n' "${edited[@]}"
  echo "Compare with: diff -u $BACKUP/<file> $DEST/<file>"
fi
echo
echo "Next:"
echo "  cd $DEST && source /opt/ros/jazzy/setup.bash && colcon build --packages-select drona_swarm && source install/setup.bash"
