#!/usr/bin/env bash
# Offline checks of the hardware path. Needs no ROS, no Gazebo and no drone:
# fakeros.py stands in for rclpy and the message packages.
#   bash scripts/hardware_tests/run_all.sh [workspace]     (default: this workspace)
#   add --stress for the gain / trim / latency sensitivity table
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${1:-$(cd "$HERE/../.." && pwd)}"
PKG="$WS/src/drona_swarm"
IFACES="$WS/src/drona_interfaces"
CUSTOM="$(find "$WS/src" -type d -name custom_msgs -not -path '*/install/*' -not -path '*/build/*' -not -path '*/log/*' | head -1)"
[[ -d "$PKG/drona_swarm" && -d "$IFACES/msg" ]] || { echo "No drona_swarm / drona_interfaces under $WS/src" >&2; exit 2; }
[[ -n "$CUSTOM" ]] || { echo "custom_msgs not found: clone https://github.com/DronaAviation/pluto_ros2_package.git into $WS/src" >&2; exit 2; }
PLUTODRONE="$(dirname "$CUSTOM")/plutodrone"
cd "$HERE"
# -I keeps the real ROS Python packages out, so the stand-in is what gets imported.
PY="python3 -I"
echo "### bridge mathematics";            $PY test_units.py   "$PKG" "$IFACES" "$CUSTOM"
echo "### positioning adapter";           $PY test_adapter.py "$PKG" "$IFACES" "$CUSTOM" "$PKG"
echo "### launch file and hardware.yaml"; $PY test_launch.py  "$PKG" "$IFACES" "$CUSTOM" "$PKG"
echo "### simulation in vision_mode:=aruco"; $PY test_sim_aruco.py "$PKG" "$IFACES" "$CUSTOM" "$PKG"
echo "### ArUco with 2, 3 and 5 to 10 drones (config/sim_swarm.yaml, about two minutes)"; $PY test_sim_aruco_swarm.py "$PKG" "$IFACES" "$CUSTOM" "$PKG"
echo "### simulation in vision_mode:=whycon, dashboard marker switch"; $PY test_sim_whycon.py "$PKG" "$IFACES" "$CUSTOM" "$PKG"
echo "### late data: strict on hardware, tolerant in simulation"; $PY test_timing.py "$PKG" "$IFACES" "$CUSTOM" "$PKG"
echo "### hybrid architecture: drone agents, coordinator, faults (about three minutes)"; $PY test_hybrid.py "$PKG" "$IFACES" "$CUSTOM"
echo "### dashboard localization-error export, central and hybrid"; $PY test_dashboard_loc.py "$PKG" "$IFACES" "$CUSTOM"
echo "### plutonode wrapper";             $PY test_link.py    "$PKG" "$IFACES" "$CUSTOM" "$PLUTODRONE"
echo "### whole flight with the drawn camera in the loop, ArUco then WhyCon (about four minutes)"
$PY cam_loop.py "$PKG" "$IFACES" "$CUSTOM" aruco
$PY cam_loop.py "$PKG" "$IFACES" "$CUSTOM" whycon
echo "### closed-loop flight scenarios (about two minutes)"
$PY closed_loop.py "$PKG" "$IFACES" "$CUSTOM" "${@:2}"
