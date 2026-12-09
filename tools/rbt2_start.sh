#!/usr/bin/env bash
# ExecStart of warotrans-rbt002.service. One stack at a time, chosen by MODE in ~/.config/warotrans/rbt002.env:
#   MODE=manual  (default) mobile control UI on :8080, base_controller takes /cmd_vel from control_gateway
#   MODE=fleet   RBT-001-equivalent semantic traffic stack: EKF + AMCL + Nav2 + authority gate + robot_gateway
#                BROKER=auto (default) finds the backend laptop by name / ICS address / LAN scan
#                (tools/broker_discovery.py); BROKER=<ip|name> pins it. BUNDLE defaults to map_one_v022.
#   MODE=cloud   the fleet stack against AWS: MQTT over TLS to AWS IoT Core with this robot's thing certificate,
#                evidence to the cloud Recorder; settings in ~/.config/warotrans/cloud.env (tools/cloud.env.example).
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"          # sllidar_ros2
source "$HOME/warotrans_rbt2_ws/install/setup.bash"
MODE=${MODE:-manual}
# Fast DDS shared-memory segments of killed processes stay in /dev/shm; 2026-11-18 ~120 of them (after SIGKILLed
# calibration stacks) made robot_gateway receive nothing (telemetry pose/battery null). "shm clean" removes only
# segments no live process holds.
timeout 20 fastdds shm clean >/dev/null 2>&1 || true
MOTORS_ENABLED=${MOTORS_ENABLED:-false}
# Own DDS domain: RBT-001 uses 0 on the same LAN (laptop RViz / ros2 CLI on 0 would see RBT-001 only).
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-31}
STATE="$HOME/.cache/warotrans/broker"     # what warotrans-rbt002-broker-watch compares against
mkdir -p "$(dirname "$STATE")"
RECORDER_URL=""
if [ "$MODE" = cloud ]; then
  CLOUD_ENV="$HOME/.config/warotrans/cloud.env"
  [ -f "$CLOUD_ENV" ] || { echo "[rbt2_start] MODE=cloud needs $CLOUD_ENV"; exit 2; }
  set -a; source "$CLOUD_ENV"; set +a
  IOT_DIR="${WARO_IOT_DIR:-$HOME/.config/warotrans/iot}"
  CODE="${ROBOT_CODE:-RBT-002}"
  export WARO_MQTT_TLS=true WARO_MQTT_PORT="${WARO_MQTT_PORT:-8883}"
  export WARO_MQTT_CERT_FILE="${WARO_MQTT_CERT_FILE:-$IOT_DIR/$CODE.cert.pem}"
  export WARO_MQTT_KEY_FILE="${WARO_MQTT_KEY_FILE:-$IOT_DIR/$CODE.private.key}"
  export WARO_MQTT_CA_FILE="${WARO_MQTT_CA_FILE:-$IOT_DIR/AmazonRootCA1.pem}"
  for f in "$WARO_MQTT_CERT_FILE" "$WARO_MQTT_KEY_FILE" "$WARO_MQTT_CA_FILE"; do
    [ -f "$f" ] || { echo "[rbt2_start] MODE=cloud: missing $f"; exit 2; }
  done
  [ -n "${WARO_MQTT_HOST:-}" ] && [ -n "${WARO_RECORDER_URL:-}" ] \
    || { echo "[rbt2_start] $CLOUD_ENV must set WARO_MQTT_HOST and WARO_RECORDER_URL"; exit 2; }
  BROKER="$WARO_MQTT_HOST"; RECORDER_URL="$WARO_RECORDER_URL"
  rm -f "$STATE"    # IoT Core has a fixed name: the broker watcher has nothing to follow
  # Production preflight (deployment plan 8.3, same rules as RBT-001's pi_run_semantic.sh): no lab faults, no LAN /
  # local endpoints, an explicit environment + deployment generation (the evidence agent keeps its spool per
  # generation), the expected map, secret files only the owner can read.
  is_local_host() {
    local h="${1,,}"
    [[ -z "$h" || "$h" == localhost || "$h" == *.local || "$h" == *.lan || "$h" == *.internal ]] && return 0
    [[ "$h" =~ ^(127\.|10\.|192\.168\.|169\.254\.|172\.(1[6-9]|2[0-9]|3[01])\.) ]] && return 0
    [[ "$h" == *:* && ( "$h" == ::1 || "$h" == fe80:* || "$h" == fc* || "$h" == fd* ) ]] && return 0
    return 1
  }
  require_private() {
    local mode; mode=$(stat -c '%a' "$1") || exit 2
    [[ "$mode" =~ ^[0-7]00$ ]] || { echo "[rbt2_start] $1 is mode $mode: chmod 600 $1"; exit 2; }
  }
  # Lab faults in cloud mode only when explicitly allowed as well (owner decision 2026-12-09, defence demo).
  [ "${LAB_ENABLED:-false}" = false ] || [ "${LAB_ALLOW_CLOUD:-false}" = true ]     || { echo "[rbt2_start] MODE=cloud refuses LAB_ENABLED=$LAB_ENABLED (set LAB_ALLOW_CLOUD=true too)"; exit 2; }
  if is_local_host "$WARO_MQTT_HOST"; then echo "[rbt2_start] WARO_MQTT_HOST is a local/LAN address"; exit 2; fi
  [[ "$WARO_RECORDER_URL" == https://* ]] || { echo "[rbt2_start] WARO_RECORDER_URL must be https://"; exit 2; }
  RECORDER_HOST="${WARO_RECORDER_URL#https://}"; RECORDER_HOST="${RECORDER_HOST%%[/:]*}"
  if is_local_host "$RECORDER_HOST"; then echo "[rbt2_start] WARO_RECORDER_URL is a local/LAN host"; exit 2; fi
  export WARO_ENVIRONMENT="${WARO_ENVIRONMENT:-prod}"
  [[ "$WARO_ENVIRONMENT" =~ ^[a-z0-9-]{2,16}$ ]] || { echo "[rbt2_start] WARO_ENVIRONMENT must be a short lowercase name"; exit 2; }
  [[ "${WARO_DEPLOYMENT_GENERATION:-}" =~ ^[A-Za-z0-9._-]{1,32}$ ]]     || { echo "[rbt2_start] $CLOUD_ENV must set WARO_DEPLOYMENT_GENERATION (e.g. g1)"; exit 2; }
  [ -n "${WARO_MAP_CODE:-}" ] || { echo "[rbt2_start] $CLOUD_ENV must set WARO_MAP_CODE"; exit 2; }
  require_private "$CLOUD_ENV"; require_private "$WARO_MQTT_KEY_FILE"; require_private "$HOME/.config/warotrans/rbt002.env"
fi
if [ "$MODE" = fleet ]; then
  # The laptop's address changes with the network: resolve it at every start (60 s, then start without MQTT;
  # the watcher restarts the stack once the backend shows up or moves).
  if BROKER=$(BROKER="${BROKER:-auto}" python3 "$(dirname "$0")/broker_discovery.py" resolve --retry-s 60); then
    echo "$BROKER" > "$STATE"
  else
    BROKER=""; echo none > "$STATE"
  fi
fi
if [ "$MODE" = fleet ] || [ "$MODE" = cloud ]; then
  BUNDLE=${BUNDLE:-$(ros2 pkg prefix warotrans_navigation)/share/warotrans_navigation/maps/map_one_v022}
  if [ "$MODE" = cloud ]; then
    BUNDLE_MAP=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['mapCode'])" "$BUNDLE/semantic_manifest.json")       || { echo "[rbt2_start] no semantic_manifest.json in $BUNDLE"; exit 2; }
    [ "$BUNDLE_MAP" = "$WARO_MAP_CODE" ]       || { echo "[rbt2_start] bundle $BUNDLE is $BUNDLE_MAP, cloud.env expects $WARO_MAP_CODE (tools/rbt2_mode.sh cloud <bundle>)"; exit 2; }
  fi
  echo "[rbt2_start] $MODE mode bundle=$BUNDLE env=${WARO_ENVIRONMENT:-dev} generation=${WARO_DEPLOYMENT_GENERATION:-} broker=${BROKER:-<none>} motors=$MOTORS_ENABLED domain=$ROS_DOMAIN_ID sim_battery=${SIM_BATTERY_PERCENT:-off}"
  # ros2 launch rejects an empty "name:=" (2026-11-17: the unit restarted 2770 times on simulated_battery_percent:=),
  # so optional arguments are passed only when set.
  ARGS=(bundle:="$BUNDLE" motors_enabled:="$MOTORS_ENABLED" robot_code:="${ROBOT_CODE:-RBT-002}")
  if [ -n "${BROKER:-}" ]; then ARGS+=(mqtt_host:="$BROKER"); fi
  if [ -n "$RECORDER_URL" ]; then ARGS+=(recorder_url:="$RECORDER_URL"); fi
  # Production camera profile (camera on 127.0.0.1, live view via the agent's outbound relay; launch file).
  if [ "$MODE" = cloud ]; then ARGS+=(cloud_profile:=true); fi
  if [ -n "${SIM_BATTERY_PERCENT:-}" ]; then ARGS+=(simulated_battery_percent:="$SIM_BATTERY_PERCENT"); fi
  # EVIDENCE=false: no evidence agent (no camera recording / upload); the live camera stream stays. Lab 2026-12-02: the
  # recording kept the Pi at load 13-16 and Nav2 timed out on its own action servers.
  if [ "${EVIDENCE:-true}" = false ]; then ARGS+=(evidence:=false); fi
  # Lane-graph mode (ROUTE_GRAPH) was removed 2026-11-24: robot and backend must run the same traffic mode, a
  # robot in another mode was invisible to traffic (audit B6). An old ROUTE_GRAPH in the env is ignored.
  # BENCH_MODE=true: robot on a stand (wheels in the air), pose from wheel odometry, no AMCL/EKF.
  # BENCH_X/Y/YAW: the first pose (later poses come from LOCALIZE / /initialpose and survive restarts).
  if [ "${BENCH_MODE:-false}" = true ]; then
    ARGS+=(bench:=true bench_initial_x:="${BENCH_X:-0.0}" bench_initial_y:="${BENCH_Y:-0.0}" bench_initial_yaw:="${BENCH_YAW:-0.0}")
    echo "[rbt2_start] BENCH MODE (robot on a stand): never use on the floor"
  fi
  # LAB_ENABLED=true (read by robot_gateway from this environment): obey Fault Injection Lab commands (test robots only).
  export LAB_ENABLED="${LAB_ENABLED:-false}"
  exec ros2 launch warotrans_rbt002_bringup fleet.launch.py "${ARGS[@]}"
fi
rm -f "$STATE"
echo "[rbt2_start] MANUAL mode motors=$MOTORS_ENABLED"
exec ros2 launch warotrans_rbt002_bringup bringup.launch.py motors_enabled:="$MOTORS_ENABLED"
