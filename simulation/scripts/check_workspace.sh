#!/usr/bin/env bash
# Is this workspace complete for the Airlink Docker build? Changes nothing.
#   bash scripts/check_workspace.sh            (run from anywhere)
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS" || exit 2
PROBLEMS=0
ok()  { echo "  ok       $1"; }
bad() { echo "  PROBLEM  $1"; PROBLEMS=$((PROBLEMS + 1)); }
need() { if [[ -e "$1" ]]; then ok "$1"; else bad "$1 is missing${2:+ ($2)}"; fi; }

echo "Workspace: $WS"
echo "1. Files for the Docker build and for Drona"
need Dockerfile
if [[ -f .dockerignore ]]; then ok ".dockerignore"
elif [[ -f dockerignore ]]; then bad "the ignore file is named 'dockerignore'; it must be '.dockerignore' (run: mv dockerignore .dockerignore)"
else bad ".dockerignore is missing"; fi
need AIRLINK_README.md "the guide for the people at the arena"
need docs/tags/aruco_tags_80mm.pdf "the print-ready tags"
need docs/arena_layout.png
need scripts/airlink_preflight.sh

echo "2. Hardware layer"
for f in drona_swarm/pluto_bridge.py drona_swarm/positioning_adapter.py drona_swarm/flight_logger.py \
         drona_swarm/drone_agent.py drona_swarm/hybrid_core.py \
         launch/hardware.launch.py config/hardware.yaml; do need "src/drona_swarm/$f"; done
for m in MissionPlan PeerState AgentCommand; do need "src/drona_interfaces/msg/$m.msg" "hybrid architecture message"; done
MISSING=""
for program in pluto_bridge pluto_link positioning_adapter flight_logger aruco_markers camera_coverage drone_agent; do
    grep -q "'$program = " src/drona_swarm/setup.py 2>/dev/null || MISSING="$MISSING $program"
done
if [[ -z "$MISSING" ]]; then ok "src/drona_swarm/setup.py lists the seven hardware programs"
else bad "src/drona_swarm/setup.py is an old version: it does not list$MISSING. Without them the hardware launch cannot start"; fi
if grep -q "<exec_depend>custom_msgs</exec_depend>" src/drona_swarm/package.xml 2>/dev/null && \
   grep -q "<exec_depend>plutodrone</exec_depend>" src/drona_swarm/package.xml 2>/dev/null; then
    ok "src/drona_swarm/package.xml names custom_msgs and plutodrone"
else bad "src/drona_swarm/package.xml is an old version: custom_msgs and plutodrone are not listed, so the Docker build would skip them"; fi
for option in "'ips'" "'camera_height'" "'altitude'" "'count'"; do
    grep -q "DeclareLaunchArgument($option" src/drona_swarm/launch/hardware.launch.py 2>/dev/null || bad "hardware.launch.py is an old version (no $option option)"
done
grep -q "def refine_quad_edges" src/drona_swarm/drona_swarm/positioning_adapter.py 2>/dev/null \
    && ok "positioning_adapter.py is the version with the corner fix" || bad "positioning_adapter.py is an old version (no edge-fit corners)"

for f in whycon.py camera.py run_live.py config.py pipeline.py gates.py association.py __init__.py; do
    [[ -f "src/drona_swarm/vision_localization/$f" ]] || bad "src/drona_swarm/vision_localization/$f is missing"
done
grep -q "def poll" src/drona_swarm/vision_localization/pipeline.py 2>/dev/null \
    && ok "vision_localization: pipeline.py is the ROS version (has poll), with the cv-dev files beside it" \
    || bad "src/drona_swarm/vision_localization/pipeline.py was replaced by the cv-dev version; the simulation's camera tracker needs the devo one"
[[ -d src/drona_swarm/vision_localisation ]] && bad "src/drona_swarm/vision_localisation (misspelt) must be removed; the folder is vision_localization"
for wrong in src/drone_swarm src/drone_interfaces; do [[ -e "$wrong" ]] && bad "$wrong is an old misnamed folder and must be removed (the packages are drona_swarm and drona_interfaces)"; done
[[ -d src/drona_swarm/drona_swarm && -f src/drona_interfaces/package.xml ]] || bad "src/drona_swarm/drona_swarm or src/drona_interfaces/package.xml is missing"

echo "3. Drona's ROS 2 package"
CUSTOM="$(find src -path '*/custom_msgs/package.xml' -not -path '*/install/*' -not -path '*/build/*' -not -path '*/log/*' 2>/dev/null | head -1)"
if [[ -n "$CUSTOM" ]]; then ok "$(dirname "$CUSTOM")"
elif [[ -d src/pluto_ros2_package ]]; then bad "src/pluto_ros2_package is an empty folder. The Docker build will download it, but a local run needs it: rm -rf src/pluto_ros2_package && git clone https://github.com/DronaAviation/pluto_ros2_package.git src/pluto_ros2_package"
else echo "  note     src/pluto_ros2_package is not here. The Docker build downloads it; a local run needs it cloned into src/"; fi
[[ -d src/pluto_ros2_package/.git ]] && echo "  note     src/pluto_ros2_package has its own .git: 'git add' would push it as an empty folder. Remove that .git, or leave the folder out of your repository"

echo "4. Things that should not be here"
BEFORE=$PROBLEMS
for stray in src/build src/install src/log hardware_bridge src/gitup.file; do
    [[ -e "$stray" ]] && bad "$stray should be deleted (rm -rf $stray)"
done
if [[ -d .git ]] && command -v git >/dev/null; then
    TRACKED="$(git ls-files -- build install log 2>/dev/null | head -1)"
    [[ -n "$TRACKED" ]] && bad "build/, install/ or log/ is committed to git (git rm -r --cached build install log)"
fi
for old in closed_loop.py fakeros.py test_adapter.py test_launch.py test_link.py test_units.py run_all.sh; do
    [[ -e "scripts/$old" ]] && bad "scripts/$old is an old copy; the current one is in scripts/hardware_tests/ (rm scripts/$old)"
done
[[ $PROBLEMS -eq $BEFORE ]] && ok "nothing stray"

echo "5. Local build, if there is one"
if [[ -d install/drona_swarm/lib/drona_swarm ]]; then
    MISSING=""
    for program in pluto_bridge pluto_link positioning_adapter flight_logger aruco_markers camera_coverage drone_agent; do
        [[ -x "install/drona_swarm/lib/drona_swarm/$program" ]] || MISSING="$MISSING $program"
    done
    if [[ -z "$MISSING" ]]; then ok "the seven hardware programs are installed"
    else bad "the last colcon build did not install$MISSING. Fix setup.py, then: rm -rf build install log && colcon build"; fi
else echo "  note     not built yet (colcon build)"; fi

echo
if [[ $PROBLEMS -eq 0 ]]; then echo "RESULT: complete. Ready for 'docker build -t pluto-swarm .'"; else echo "RESULT: $PROBLEMS problem(s) above."; fi
exit $PROBLEMS
