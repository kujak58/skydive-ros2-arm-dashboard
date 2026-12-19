#!/bin/bash
# Run the B601-DM driver, robot_state_publisher and rosbridge in Docker, on
# this machine or on another one over ssh (a Jetson). Needs only docker (no
# compose) on that machine, and rsync and ssh here for a remote one.
#
#   scripts/b601.sh <host> <command> [args...]
#
# <host>: local (this machine: a Linux PC, WSL, or the Jetson itself), or an
# ssh host (the sources are copied there to ~/skydive_b601_demo first).
#
#   build              fetch Seeed's URDF here (third_party/seeed, once), sync,
#                      then build the image skydive-b601:jazzy. The fetch needs
#                      GitHub from this machine only: run it from a PC when the
#                      robot's network blocks GitHub.
#   up [launch args]   start the container skydive-b601 in the background. The
#                      arm's serial port is chosen in the dashboard (SETTINGS)
#                      and kept for the next start, or given here:
#                        up port:=/dev/serial/by-id/usb-HDSC_CDC_Device_...-if00
#                        up mock:=true          (a simulated arm)
#   urls               the dashboard's addresses on <host> (also shown by up)
#   down               stop it like Ctrl-C: the arm moves to rest, then torque off
#   logs               follow its log (Ctrl-C leaves it running)
#   exec CMD...        run a command in it, e.g. exec ros2 topic echo /b601/arm_status
#   shell              a shell in it
#   test               run the tests in a throwaway container
#   ports              list the serial adapters (/dev/serial/by-id)
#
# Source changes need build again (the image holds a copy; layers keep it quick).
set -euo pipefail
HOST=${1:?"usage: $0 <local|ssh-host> <command> [args...]"}
CMD=${2:?"usage: $0 <local|ssh-host> <command> [args...]"}
shift 2
IMAGE=skydive-b601:jazzy
NAME=skydive-b601
REMOTE_DIR=skydive_b601_demo  # on a remote host, relative to its home
ROOT=$(cd "$(dirname "$0")/.." && pwd)

on_host() {  # a command line on <host>
  if [ "$HOST" = local ]; then bash -c "$1"; else ssh "$HOST" "$1"; fi
}
on_host_tty() {
  if [ "$HOST" = local ]; then bash -c "$1"; else ssh -t "$HOST" "$1"; fi
}
q() { [ $# -eq 0 ] || printf '%q ' "$@"; }  # quote arguments for the remote shell (none: nothing)
src() { if [ "$HOST" = local ]; then echo "$ROOT"; else echo "$REMOTE_DIR"; fi; }

# Seeed's arm URDF (its meshes are not needed), at a pinned commit (license unstated: not in
# git, fetched). Here, not in the image build: the robot may not reach GitHub.
SEEED_REPO=https://github.com/Seeed-Projects/reBotArmController_ROS2.git
SEEED_COMMIT=4a2b31b569d7856ea310b90f24f7de82374dbc75
# The URDF and its collision meshes (21 MB; not the visual ones)
SEEED_PATHS="src/rebotarm_bringup/description/DM/urdf src/rebotarm_bringup/description/DM/meshes/collision"
SEEED_DIR=$ROOT/third_party/seeed
fetch_seeed() {
  [ "$(cat "$SEEED_DIR/.commit" 2>/dev/null)" = "$SEEED_COMMIT $SEEED_PATHS" ] && return
  echo "fetching Seeed's URDF and collision meshes ($SEEED_COMMIT) into third_party/seeed"
  local tmp; tmp=$(mktemp -d)
  if ! (cd "$tmp" && git init -q && git remote add origin "$SEEED_REPO" \
        && git sparse-checkout set --no-cone $(printf '/%s/ ' $SEEED_PATHS) \
        && git fetch -q --depth 1 --filter=blob:none origin "$SEEED_COMMIT" \
        && git checkout -q FETCH_HEAD); then
    rm -rf "$tmp"
    echo "cannot fetch $SEEED_REPO from this machine. Run the build from a PC that" >&2
    echo "reaches GitHub (scripts/b601.sh <robot ssh host> build), or copy its" >&2
    echo "third_party/seeed here." >&2
    exit 1
  fi
  rm -rf "$tmp/.git" "$SEEED_DIR"
  mkdir -p "$(dirname "$SEEED_DIR")"
  mv "$tmp" "$SEEED_DIR"
  echo "$SEEED_COMMIT $SEEED_PATHS" > "$SEEED_DIR/.commit"
}

# The dashboard's addresses on <host>: its name, LAN and Tailscale. Port from
# dashboard_port:= among the given launch arguments, else 9080.
urls() {
  local port=9080 a
  for a in "$@"; do case "$a" in dashboard_port:=*) port=${a#dashboard_port:=} ;; esac; done
  on_host "
    echo \"http://\$(hostname):$port   (host name, if your network resolves it)\"
    ip -4 -o addr show 2>/dev/null | awk '\$2 !~ /^(lo|docker|br-|veth|tailscale)/ {split(\$4, a, \"/\"); print a[1]}' |
      while read -r ip; do echo \"http://\$ip:$port   (LAN)\"; done
    if command -v tailscale >/dev/null; then
      for ip in \$(tailscale ip -4 2>/dev/null); do echo \"http://\$ip:$port   (Tailscale)\"; done
      name=\$(tailscale status --json 2>/dev/null | python3 -c 'import json,sys; print(json.load(sys.stdin)[\"Self\"][\"DNSName\"].rstrip(\".\"))' 2>/dev/null)
      [ -n \"\$name\" ] && echo \"http://\$name:$port   (Tailscale)\"
    fi
    true
  " | sed 's/^/  /'
}

sync() {
  [ "$HOST" = local ] && return
  rsync -az --delete --exclude .git --exclude .venv --exclude __pycache__ \
    --exclude .pytest_cache --exclude .ruff_cache --exclude /build --exclude /install \
    --exclude /log "$ROOT/" "$HOST:$REMOTE_DIR/"
  # What was copied, since the copy carries no .git
  printf '%s %s%s\n' "$(git -C "$ROOT" branch --show-current)" \
    "$(git -C "$ROOT" rev-parse --short HEAD 2>/dev/null || echo '(no commit)')" \
    "$(git -C "$ROOT" diff --quiet HEAD -- 2>/dev/null || echo ' +uncommitted')" |
    ssh "$HOST" "cat > $REMOTE_DIR/version.txt"
}

# - host network: rosbridge listens on the host's interfaces (LAN, Tailscale).
# - privileged + /dev: the USB-CAN adapter, also after replugging it.
# - --init + SIGINT: docker stop reaches the driver as Ctrl-C (rest, then
#   torque off); --stop-timeout leaves time for that before SIGKILL.
# - the volume skydive-b601-state keeps the last serial port and the cameras
#   chosen in the dashboard across restarts.
# - ROS discovery stays on this host (other machines reach the arm through
#   rosbridge only), and DDS over UDP only: no shared memory files in the
#   host's /dev/shm that other ROS containers (another user) would clash with.
OPTS="--init --stop-signal SIGINT --stop-timeout 40 --network host --privileged -v /dev:/dev \
  -v skydive-b601-state:/var/lib/skydive \
  -e ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-0} \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=\${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST} \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 -e PYTHONUNBUFFERED=1"

case "$CMD" in
  build) fetch_seeed; sync; on_host "cd $(src) && docker build -f docker/Dockerfile -t $IMAGE ." ;;
  up)    if [ "$(on_host "docker container inspect -f '{{.State.Running}}' $NAME" 2>/dev/null)" = true ]; then
           echo "$NAME is already running on $HOST: $0 $HOST down first" >&2
           exit 1
         fi
         # Not --rm: a container that stops keeps its log (logs) until the next up
         on_host "docker rm $NAME >/dev/null 2>&1; docker run -d --name $NAME $OPTS $IMAGE \
           ros2 launch skydive_b601_bringup bringup.launch.py $(q "$@")" >/dev/null
         # A bad launch argument ends it within seconds: show why
         sleep 8
         if [ "$(on_host "docker container inspect -f '{{.State.Running}}' $NAME")" != true ]; then
           echo "$NAME stopped right after starting on $HOST. Its log:" >&2
           on_host "docker logs --tail 40 $NAME" >&2
           exit 1
         fi
         echo "started $NAME on $HOST ($0 $HOST logs to follow it). Dashboard:"
         [ "$HOST" = local ] && echo "  http://localhost:$(for a in "$@"; do case "$a" in dashboard_port:=*) echo "${a#dashboard_port:=}"; exit ;; esac; done; echo 9080)"
         urls "$@" ;;
  urls)  urls "$@" ;;
  down)  on_host "docker stop $NAME >/dev/null; docker rm $NAME >/dev/null 2>&1; true" \
           && echo "stopped $NAME on $HOST" ;;
  logs)  on_host_tty "docker logs -f --tail 100 $NAME" ;;
  exec)  on_host "docker exec $NAME /entrypoint.sh $(q "$@")" ;;
  shell) on_host_tty "docker exec -it $NAME /entrypoint.sh bash" ;;
  test)  on_host "docker run --rm $OPTS -e SKYDIVE_PORT_FILE= -e SKYDIVE_CAMERA_FILE= -e SKYDIVE_OFFSETS_FILE= -e ROS_DOMAIN_ID=\${TEST_DOMAIN_ID:-42} $IMAGE bash -c \
           'cd /ws/src/skydive_b601_demo && python3 -m pytest -q tests ros2'" ;;
  ports) on_host "ls -l /dev/serial/by-id/ 2>/dev/null || echo 'no /dev/serial/by-id: no USB serial adapter'" ;;
  *) echo "unknown command: $CMD" >&2; exit 1 ;;
esac
