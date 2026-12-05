#!/usr/bin/env bash
# Start the dashboard on its own, with the simulation launcher enabled.
# Pick the number of drones in the browser and press Launch.
#   bash scripts/swarm_dashboard.sh            # http://localhost:8080
#   PORT=8090 bash scripts/swarm_dashboard.sh
set +u
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
cd "$WS"
echo "Dashboard: http://localhost:${PORT:-8080}  (Ctrl+C here also stops any simulation it launched)"
exec ros2 run drona_swarm dashboard_server --ros-args \
  -p supervisor:=true -p use_sim_time:=true -p port:="${PORT:-8080}"
