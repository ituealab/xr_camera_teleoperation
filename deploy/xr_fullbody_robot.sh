#!/usr/bin/env bash
# Full-body Quest teleop and EE model arm control on the real robot (PC2), the counterpart of deploy/xr_fullbody_sim.sh
# (PLAN D11: same process graph, the DDS end is the robot). docs/quest-sonic/ROBOT.md. Aliases (deploy/setup_robot_fullbody.sh):
#   sonic-quest  = this sonic    SONIC v1.1 (zmq_manager, configs/sonic_robot.yaml) in the FOREGROUND of this
#                                terminal: `o` = emergency stop. Never relaunched by anything: every start ramps all
#                                joints to the default pose, so it is always the operator's command.
#   quest        = this start    camera (RealSense IR stereo -> :5605), Quest server (https://<robot>/, :5596 xr_frame,
#                                panel), fullbody_node (--source quest, the robot SONIC config); one tmux session each,
#                                logs in ~/.local/state/xr_fullbody; idempotent (starts only what is not running)
#   quest ee     = this ee       EE model arm control (SONIC sole rt/lowcmd + rt/dex3/*/cmd writer; ee_runtime ONLY
#                                with enabled:=false to publish /ee/state): ee_command_relay.py (/ee/command -> ZMQ,
#                                single-writer lock on /ee/status) + fullbody_node (--source ee, robot SONIC config).
#   quest ee [start] [--ee-start] [--hold-home] [--ee-addr ZMQ] | ee stop | ee status | ee logs | ee attach ee-relay|node
#                                --hold-home: the arms wait in HOME (forearms forward, hands open) between model runs
#                                and return there after each run; `ee stop` lowers them (node STANDBY, SONIC stands)
#   quest stop [NAME] | status | logs | attach camera|quest|ee-relay|node
set -euo pipefail
# An interactive robot shell sources the ROS Foxy / robot_runtime env (g1_ros_env/env.sh): its PYTHONPATH points at
# python 3.8 packages (numpy among them) and breaks our conda envs. Our conda processes never use ROS python;
# ee-relay and the /ee/status check source RUNTIME_ENV in a clean environment (ROS_CLEAN_ENV below).
unset PYTHONPATH PYTHONHOME
REPO="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
LOG_DIR="$HOME/.local/state/xr_fullbody"
NODE_PY="$REPO/data/xr-env/bin/python"
QUEST_PY="$REPO/data/quest-env/bin/python"
CAMERA_PY="$REPO/data/camera-env/bin/python"
QUEST_HEALTH=http://127.0.0.1:8771/health
ROBOT_IP="${ROBOT_IP:-192.168.1.164}"           # aksoy-lab, static (ROBOT.md)
QUEST_URL="https://$ROBOT_IP"                   # :443 -> :8012 (quest-https-redirect.service)
SONIC_CONFIG="$REPO/configs/sonic_robot.yaml"
RUNTIME_ENV="${ROBOT_RUNTIME_ENV:-$HOME/robot_runtime/scripts/runtime-env.sh}"
EE_ADDR_DEFAULT="${EE_ADDR:-tcp://127.0.0.1:5593}"
# 848x480 (vfov 58 deg, ~17 Mbit/s): 1280x800 (~40 Mbit/s) stalled the PC2's USB Wi-Fi up to ~0.6 s, and the head data
# from the Quest waited behind it. XR_CAMERA_MODE=1280x800@30 brings the full sensor back.
CAMERA_ARGS=(--bind tcp://127.0.0.1:5605 --mode "${XR_CAMERA_MODE:-848x480@30}" --quality "${XR_CAMERA_QUALITY:-80}")
PREFIX=xr-fullbody
QUEST_NAMES=(camera quest node)
EE_NAMES=(ee-relay node)
ALL_NAMES=(camera quest ee-relay node)

# A tmux server keeps the environment of the shell that started it (tmux show-environment -g): started from a ROS-sourced
# shell it hands every new session PYTHONPATH (python 3.8 packages: breaks the conda envs' numpy) and
# G1_ROS_ENV_SOURCED=1 (g1_ros_env/env.sh then skips itself, so runtime-env.sh no longer puts Foxy's rclpy on the path).
# conda sessions therefore run without PYTHONPATH/PYTHONHOME; ROS sessions and checks start from an empty environment
# and source RUNTIME_ENV themselves (set +u: ROS setup scripts read unset variables).
ROS_CLEAN_ENV=(env -i "HOME=$HOME" "USER=${USER:-$(id -un)}" "LOGNAME=${LOGNAME:-$(id -un)}"
               "PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" "TERM=${TERM:-xterm}"
               "LANG=${LANG:-C.UTF-8}")
ros_cmd() {   # ros_cmd 'command...' -> argv running it in a clean bash that sourced RUNTIME_ENV
  printf -v _ros_cmd 'set +u; source %q >/dev/null 2>&1 || { echo "cannot source %q" >&2; exit 1; }; %s' \
    "$RUNTIME_ENV" "$RUNTIME_ENV" "$1"
}

running() { tmux has-session -t "=$PREFIX-$1" 2>/dev/null; }
launch() {
  local name=$1; shift
  local cmd
  printf -v cmd '%q ' "$@"
  printf -v cmd '%s 2>&1 | tee -i %q' "$cmd" "$LOG_DIR/$name.log"
  tmux new-session -d -s "$PREFIX-$name" -c "$REPO" -x 200 -y 50 \
    "env -u PYTHONPATH -u PYTHONHOME bash -c $(printf '%q' "set -o pipefail; $cmd")"
}
stop_one() {
  local name=$1 pid timeout_s=10
  [[ "$name" == node ]] && timeout_s=20
  running "$name" || return 0
  pid=$(tmux display-message -p -t "=$PREFIX-$name:" '#{pane_pid}')
  pkill -INT -P "$pid" 2>/dev/null || true
  for ((i=0; i<timeout_s; i++)); do running "$name" || return 0; sleep 1; done
  tmux kill-session -t "=$PREFIX-$name"
}
wait_log() {   # wait_log name pattern seconds
  for ((i=0; i<$3; i++)); do
    grep -q "$2" "$LOG_DIR/$1.log" 2>/dev/null && return 0
    running "$1" || { printf '%s kapandı. Log: %s/%s.log\n' "$1" "$LOG_DIR" "$1" >&2; return 1; }
    sleep 1
  done
  printf '%s %s s içinde hazır olmadı. Log: %s/%s.log\n' "$1" "$3" "$LOG_DIR" "$1" >&2
  return 1
}

free_camera() {   # Unitree's video hubs hold the RealSense's UVC nodes (g1_ros_env/tools/free-camera)
  if /unitree/sbin/mscli getenable video_hub_pc4_chest 2>/dev/null | grep -q enable:0; then return 0; fi
  sudo -n "$HOME/g1_ros_env/tools/free-camera" >/dev/null || printf 'UYARI: Unitree video servisleri durdurulamadı; kamera meşgul olabilir.\n' >&2
}

check_single_writer() {
  # Tek yazar kuralı: SONIC kontrol ederken rt/lowcmd ve rt/dex3/*/cmd tek yazarı SONIC'tir.
  # ee_runtime yalnız enabled:=false ile (/ee/state yayını için) çalışabilir; relay de /ee/status'u izler.
  local ee_procs
  ee_procs=$(pgrep -af 'ee_runtime' 2>/dev/null | grep -v 'ee_command_relay' || true)
  if [[ -n "$ee_procs" ]] && grep -qE '(^|[[:space:]])enabled:=[Tt][Rr][Uu][Ee]([[:space:]]|$)' <<<"$ee_procs"; then
    printf 'HATA (tek yazar kuralı): ee_runtime enabled:=true ile çalışıyor.\n' >&2
    printf 'SONIC açıkken rt/lowcmd ve rt/dex3/*/cmd tek yazarı SONIC olmalıdır.\n' >&2
    printf 'ee_runtime yalnız enabled:=false ile (/ee/state yayını için) çalışabilir.\n' >&2
    return 1
  fi
  if [[ -f "$RUNTIME_ENV" ]]; then
    local st py_check
    py_check='import time, rclpy
from rclpy.node import Node
from robot_runtime_interfaces.msg import EEStatus
rclpy.init()
n = Node("ee_single_writer_check")
o = []
n.create_subscription(EEStatus, "/ee/status", lambda m: o.append(bool(m.enabled)), 10)
t0 = time.time()
while not o and time.time() - t0 < 1.5:
    rclpy.spin_once(n, timeout_sec=0.05)
n.destroy_node()
rclpy.shutdown()
print(("ENABLED" if o[0] else "DISABLED") if o else "NO_STATUS")'
    ros_cmd "exec python3 -c $(printf '%q' "$py_check")"
    st=$(timeout 10 "${ROS_CLEAN_ENV[@]}" bash -c "$_ros_cmd" 2>/dev/null | tail -n 1 || true)
    if [[ -z "$st" ]]; then
      printf 'HATA (tek yazar kuralı): /ee/status okunamadı (ROS ortamı %s ile kurulamadı ya da rclpy yok).\n' "$RUNTIME_ENV" >&2
      return 1
    fi
    if [[ "$st" == ENABLED ]]; then
      printf 'HATA (tek yazar kuralı): /ee/status enabled: true bildiriyor (SONIC ile iki lowcmd yazarı yasak).\n' >&2
      printf "Önce kapatın: ros2 service call /ee/set_enabled std_srvs/srv/SetBool '{data: false}'\n" >&2
      return 1
    fi
  fi
}

start() {
  [[ -x "$NODE_PY" && -x "$QUEST_PY" ]] || { printf 'Ortam yok: önce  bash %s/deploy/setup_robot_fullbody.sh\n' "$REPO" >&2; exit 1; }
  if running ee-relay; then
    printf 'EE modu (ee-relay) çalışıyor; Quest moduna geçmeden önce durdurun: %s ee stop\n' "$0" >&2
    exit 1
  fi
  mkdir -p "$LOG_DIR"
  if ! running camera; then
    if [[ -f "$REPO/deploy/realsense_ir_stream.py" ]]; then
      free_camera
      launch camera "$CAMERA_PY" -u "$REPO/deploy/realsense_ir_stream.py" "${CAMERA_ARGS[@]}"
    else
      printf 'UYARI: deploy/realsense_ir_stream.py yok; kamerasız devam.\n' >&2
    fi
  fi
  if ! running quest; then
    if curl -fsS --max-time 2 "$QUEST_HEALTH" >/dev/null 2>&1; then
      printf 'Başka bir Quest sunucusu %s adresinde cevap veriyor; bizimki başlatılmadı.\n' "$QUEST_HEALTH" >&2
    else
      : > "$LOG_DIR/quest.log"
      launch quest "$QUEST_PY" -u -m xr_camera_teleop.operator.quest.server --camera tcp://127.0.0.1:5605 --view ego
      wait_log quest 'Quest browser' 60
    fi
  fi
  if ! running node; then
    launch node "$NODE_PY" -u -m xr_camera_teleop.fullbody.node --source quest --sonic-config "$SONIC_CONFIG" --no-finger-retarget
  fi
  sleep 2
  local failed=0
  for name in "${QUEST_NAMES[@]}"; do
    running "$name" || { printf 'BAŞARISIZ: %s çalışmıyor. Log: %s/%s.log\n' "$name" "$LOG_DIR" "$name" >&2; failed=1; }
  done
  ((failed)) && exit 1
  cat <<EOF

  Ready. SONIC must be running separately (sonic-quest).
  1. Quest: open $QUEST_URL and enter Pass-through to see the room behind the robot camera.
  2. Open the panel: Start, then Take control (or hold A/X for 1 s) to calibrate the current pose and engage.
  3. A/X tap or all four face buttons held 0.5 s pauses. The red panel PAUSE also pauses; SONIC remains running.
     Shutdown: quest stop, then Ctrl-C in the SONIC terminal.

EOF
}

ee_start() {
  local ee_start_flag=0 ee_addr="$EE_ADDR_DEFAULT" hold_home=0
  while (($#)); do
    case "$1" in
      --ee-start) ee_start_flag=1 ;;
      --hold-home) hold_home=1 ;;
      --ee-addr) ee_addr="${2:?--ee-addr bir ZMQ adresi ister}"; shift ;;
      --runtime-env) RUNTIME_ENV="${2:?--runtime-env bir yol ister}"; shift ;;
      *) printf 'Bilinmeyen ee seçeneği: %s\n' "$1" >&2; exit 2 ;;
    esac
    shift
  done
  [[ -x "$NODE_PY" ]] || { printf 'Ortam yok: önce  bash %s/deploy/setup_robot_fullbody.sh\n' "$REPO" >&2; exit 1; }
  [[ -f "$RUNTIME_ENV" ]] || { printf 'robot_runtime ortam dosyası yok: %s (ROBOT_RUNTIME_ENV veya --runtime-env verin)\n' "$RUNTIME_ENV" >&2; exit 1; }
  if running quest || running camera; then
    printf 'Quest modu çalışıyor; EE moduna geçmeden önce durdurun: %s stop\n' "$0" >&2
    exit 1
  fi
  check_single_writer
  mkdir -p "$LOG_DIR"
  if ! running ee-relay; then
    local relay_cmd
    printf -v relay_cmd 'exec python3 -u %q --bind %q' "$REPO/deploy/ee_command_relay.py" "$ee_addr"
    ros_cmd "$relay_cmd"
    : > "$LOG_DIR/ee-relay.log"
    launch ee-relay "${ROS_CLEAN_ENV[@]}" bash -c "$_ros_cmd"
    wait_log ee-relay 'single-writer lock' 20
  fi
  if ! running node; then
    local node_args=(--source ee --sonic-config "$SONIC_CONFIG" --ee-addr "$ee_addr")
    ((ee_start_flag)) && node_args+=(--ee-start)
    ((hold_home)) && node_args+=(--hold-home)
    launch node "$NODE_PY" -u -m xr_camera_teleop.fullbody.node "${node_args[@]}"
  fi
  sleep 2
  local failed=0
  for name in "${EE_NAMES[@]}"; do
    running "$name" || { printf 'BAŞARISIZ: %s çalışmıyor. Log: %s/%s.log\n' "$name" "$LOG_DIR" "$name" >&2; failed=1; }
  done
  ((failed)) && exit 1
  cat <<EOF

  EE modu hazır (relay: /ee/command -> $ee_addr, tek yazar kilidi: /ee/status).
  - Tek yazar kuralı: SONIC (sonic-quest) rt/lowcmd ve rt/dex3/*/cmd tek yazarıdır;
    ee_runtime yalnız enabled:=false ile (/ee/state için) çalışmalıdır.
  - /ee/status enabled: true görülürse ee-relay yayını kalıcı kilitler ve node STANDBY'a geçer.
  - SONIC ayrı terminalde açık olmalıdır (sonic-quest; o = acil durdurma).
    (--ee-start verilmediyse SONIC zaten kontrol ediyor olmalı; gerekirse: $0 ee --ee-start)
  - Durdurma: $0 ee stop  (node STANDBY'a bırakır, relay durur), ardından SONIC terminalinde Ctrl-C.

EOF
}

ee_cmd() {
  case "${1:-start}" in
    start) (($#)) && shift; ee_start "$@" ;;
    --*) ee_start "$@" ;;
    stop)
      for n in node ee-relay; do stop_one "$n"; done
      printf 'EE modu durduruldu.\n' ;;
    status)
      for n in "${EE_NAMES[@]}"; do printf '%-9s %s\n' "$n" "$(running "$n" && echo çalışıyor || echo kapalı)"; done ;;
    logs)
      tail -n 30 "$LOG_DIR"/{ee-relay,node}.log 2>/dev/null || true ;;
    attach)
      tmux attach -t "=$PREFIX-${2:?ee attach ee-relay|node}" ;;
    *)
      printf 'Kullanım: %s ee [start] [--ee-start] [--hold-home] [--ee-addr ZMQ] [--runtime-env PATH] | ee stop | ee status | ee logs | ee attach ee-relay|node\n' "$0" >&2
      exit 2 ;;
  esac
}

sonic() {
  local mode
  mode=$("$HOME/.local/bin/developer" status 2>&1 || true)
  if ! grep -q 'motion servisi bırakılmış' <<<"$mode"; then
    printf 'Robot developer modunda değil (%s).\nÖnce: developer start   (denge kontrolü kapanır: robot askıda olmalı)\n' "$mode" >&2
    exit 1
  fi
  printf 'SONIC açılınca bütün eklemler varsayılan duruşa gider. Robot askıda / destekli mi? [e/H] '
  local answer=""
  read -r answer || true
  [[ "$answer" == [eEyY] ]] || { printf 'İptal edildi; hiçbir şey hareket etmedi.\n' >&2; exit 1; }
  printf 'Acil durdurma: bu terminalde  o  tuşu.\n'
  exec "$NODE_PY" -u -m xr_camera_teleop.sonic.run_deploy --config "$SONIC_CONFIG"
}

case "${1:-start}" in
  start) start ;;
  ee) shift; ee_cmd "$@" ;;
  sonic) sonic ;;
  stop)
    if [[ -n "${2:-}" ]]; then
      [[ " ${ALL_NAMES[*]} " == *" $2 "* ]] || { printf 'Bilinmeyen süreç: %s (%s)\n' "$2" "${ALL_NAMES[*]}" >&2; exit 2; }
      stop_one "$2"
    else
      for n in node ee-relay quest camera; do stop_one "$n"; done
    fi
    printf 'Durduruldu.\n' ;;
  status)
    for n in "${ALL_NAMES[@]}"; do printf '%-9s %s\n' "$n" "$(running "$n" && echo çalışıyor || echo kapalı)"; done
    curl -fsS --max-time 2 "$QUEST_HEALTH" 2>/dev/null | head -c 400 && echo || true
    printf 'Quest adresi: %s\n' "$QUEST_URL" ;;
  logs) tail -n 30 "$LOG_DIR"/{camera,quest,ee-relay,node}.log 2>/dev/null || true ;;
  attach) tmux attach -t "=$PREFIX-${2:?attach camera|quest|ee-relay|node}" ;;
  *) printf 'Kullanım: quest [start] | ee [start|stop|status|logs|attach] | stop [camera|quest|ee-relay|node] | status | logs | attach NAME ; sonic-quest\n' >&2; exit 2 ;;
esac
