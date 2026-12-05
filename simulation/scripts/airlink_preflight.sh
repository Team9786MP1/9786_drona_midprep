#!/usr/bin/env bash
# Checks to run inside the container at the arena, before the launch.
# Nothing here arms or moves a drone.
#   bash /ws/scripts/airlink_preflight.sh <camera device> <lens height m> <ip d1> <ip d2> <ip d3> <ip d4>
#   bash /ws/scripts/airlink_preflight.sh /dev/video0 2.95 192.168.4.11 192.168.4.12 192.168.4.13 192.168.4.14
#   ALTITUDE=0.85 bash /ws/scripts/airlink_preflight.sh /dev/video0 2.95 ...      # check another flight altitude
set -u
CAMERA="${1:-/dev/video0}"; HEIGHT="${2:-3.0}"; shift 2 2>/dev/null || true
PROBLEMS=0
note() { echo "  $1"; }
bad()  { echo "  PROBLEM: $1"; PROBLEMS=$((PROBLEMS + 1)); }

echo "1. Camera $CAMERA"
if [[ ! -e "$CAMERA" ]]; then
    bad "$CAMERA does not exist in the container. Start it with --device $CAMERA (v4l2-ctl --list-devices on the host shows the node)."
elif ! FORMATS="$(v4l2-ctl -d "$CAMERA" --list-formats-ext 2>&1)"; then
    bad "cannot query $CAMERA: $FORMATS"
else
    note "$(v4l2-ctl -d "$CAMERA" --info 2>/dev/null | grep -m1 'Card type' | sed 's/^\s*//')"
    if echo "$FORMATS" | awk '/MJPG/{m=1} /YUYV|H264/{m=0} m && /1280x720/{f=1} END{exit !f}'; then
        note "MJPG 1280x720 is offered"
    else
        bad "MJPG 1280x720 is not listed for $CAMERA (is this the right video node? many webcams have two)"
    fi
fi

echo "2. Drones"
INDEX=0
for ADDRESS in "$@"; do
    INDEX=$((INDEX + 1)); IP="${ADDRESS%%:*}"; PORT=23; [[ "$ADDRESS" == *:* ]] && PORT="${ADDRESS##*:}"
    if timeout 3 bash -c "exec 3<>/dev/tcp/$IP/$PORT" 2>/dev/null; then
        note "d$INDEX  $IP:$PORT  answers"
    elif ping -c 1 -W 2 "$IP" >/dev/null 2>&1; then
        bad "d$INDEX  $IP answers a ping but port $PORT is closed (drone not ready, or another program is connected to it)"
    else
        bad "d$INDEX  $IP does not answer (powered? same network? container started with --network host?)"
    fi
done
[[ $INDEX -eq 0 ]] && note "no addresses given: skipped"

echo "3. What the camera sees from $HEIGHT m, against the flight in hardware.yaml"
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash 2>/dev/null; source /ws/install/setup.bash 2>/dev/null
CONFIG="${HARDWARE_CONFIG:-}"
CEILING=""                 # ALTITUDE=0.85 checks the flight at that altitude (as altitude:=0.85 in the launch)
[[ -n "${ALTITUDE:-}" ]] && CEILING="--ceiling $(awk -v a="$ALTITUDE" 'BEGIN{printf "%.2f", a + 0.30}')"
ros2 run drona_swarm camera_coverage ${CONFIG:+--config "$CONFIG"} --camera-height "$HEIGHT" --long-side x $CEILING | sed 's/^/  /'
if [[ ${PIPESTATUS[0]} -ne 0 ]]; then
    bad "the flight does not fit under this camera. Use altitude = lens height - 2.10 m: ALTITUDE=<value> here, altitude:=<value> in the launch."
fi

echo
if [[ $PROBLEMS -eq 0 ]]; then echo "Preflight: no problem found."; else echo "Preflight: $PROBLEMS problem(s) above."; fi
exit $PROBLEMS
