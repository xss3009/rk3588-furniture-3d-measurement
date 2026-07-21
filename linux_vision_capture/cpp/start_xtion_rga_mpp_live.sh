#!/usr/bin/env bash
set -euo pipefail
shopt -s nullglob

cd "$(dirname "$0")"

readonly XTION_PRODUCTION_USB_DEVICES_DIR="/sys/bus/usb/devices"
readonly XTION_PRODUCTION_CONTROLLER_PATH="/sys/devices/platform/usbdrd3_1/fc400000.usb/xhci-hcd.4.auto"
readonly XTION_PRODUCTION_USB_DEVICE="3-1"

PORT="${PORT:-8080}"
LOG="${LOG:-xtion_rga_mpp_mjpeg.log}"
PID_FILE="${PID_FILE:-/tmp/xtion_rga_mpp_mjpeg-${PORT}.pid}"
LOCK_FILE="${LOCK_FILE:-/tmp/xtion_rga_mpp_mjpeg-${PORT}.lock}"
XTION_RESET_USB="${XTION_RESET_USB:-0}"
XTION_POWER_CYCLE_USB="${XTION_POWER_CYCLE_USB:-0}"
XTION_USB_RECOVERY_ONLY="${XTION_USB_RECOVERY_ONLY:-0}"
XTION_SYSFS_TEST_ONLY="${XTION_SYSFS_TEST_ONLY:-0}"
if [[ "${XTION_SYSFS_TEST_ONLY}" == "1" && "${EUID}" -eq 0 ]]; then
  printf 'Xtion fake sysfs test mode is forbidden for root\n' >&2
  exit 23
fi
if [[ "${XTION_SYSFS_TEST_ONLY}" == "1" ]]; then
  XTION_USB_DEVICES_DIR="${XTION_USB_DEVICES_DIR:?test sysfs devices directory required}"
  XTION_LOCAL_CONTROLLER_PATH="${XTION_LOCAL_CONTROLLER_PATH:?test controller path required}"
  XTION_LOCAL_USB_DEVICE="${XTION_LOCAL_USB_DEVICE:-3-1}"
else
  if [[ "${XTION_USB_DEVICES_DIR:-${XTION_PRODUCTION_USB_DEVICES_DIR}}" != "${XTION_PRODUCTION_USB_DEVICES_DIR}" || \
        "${XTION_LOCAL_CONTROLLER_PATH:-${XTION_PRODUCTION_CONTROLLER_PATH}}" != "${XTION_PRODUCTION_CONTROLLER_PATH}" || \
        "${XTION_LOCAL_USB_DEVICE:-${XTION_PRODUCTION_USB_DEVICE}}" != "${XTION_PRODUCTION_USB_DEVICE}" ]]; then
    printf 'Xtion production sysfs/controller override rejected\n' >&2
    exit 23
  fi
  XTION_USB_DEVICES_DIR="${XTION_PRODUCTION_USB_DEVICES_DIR}"
  XTION_LOCAL_CONTROLLER_PATH="${XTION_PRODUCTION_CONTROLLER_PATH}"
  XTION_LOCAL_USB_DEVICE="${XTION_PRODUCTION_USB_DEVICE}"
fi
XTION_RECOVERY_STATUS_FILE="${XTION_RECOVERY_STATUS_FILE:-/run/xtion/recovery-status}"
XTION_UPTIME_FILE="${XTION_UPTIME_FILE:-/proc/uptime}"
XTION_USB_DISCONNECT_DELAY_SEC="${XTION_USB_DISCONNECT_DELAY_SEC:-2}"
XTION_USB_ENUMERATION_TIMEOUT_SEC="${XTION_USB_ENUMERATION_TIMEOUT_SEC:-55}"
XTION_PORT_WATCHDOG_TIMEOUT_SEC="${XTION_PORT_WATCHDOG_TIMEOUT_SEC:-8}"

readonly XTION_PERMISSION_DENIED=13
readonly XTION_TOPOLOGY_REJECTED=23
readonly XTION_PORT_OCCUPIED=24
readonly XTION_VBUS_REQUIRED=42
readonly XTION_DMESG_WINDOW_UNAVAILABLE=43

AUTHORIZED_CLEANUP_PATH=""
PORT_CLEANUP_PATH=""
PORT_WATCHDOG_PID=""
RECOVERY_DELAY_PID=""
RECOVERY_START_MONOTONIC=""

if [[ ! -e "${LOCK_FILE}" ]]; then
  (umask 000; : >"${LOCK_FILE}")
fi
exec 9<"${LOCK_FILE}"
flock -x 9

usb_log() {
  printf '%s XTION_USB_RECOVERY %s\n' "$(date '+%Y-%m-%dT%H:%M:%S%z')" "$*" >&2
}

cleanup_recovery_controls() {
  if [[ -n "${RECOVERY_DELAY_PID}" ]]; then
    kill -TERM "${RECOVERY_DELAY_PID}" 2>/dev/null || true
    wait "${RECOVERY_DELAY_PID}" 2>/dev/null || true
    RECOVERY_DELAY_PID=""
  fi
  if [[ -n "${PORT_WATCHDOG_PID}" ]]; then
    kill -TERM "${PORT_WATCHDOG_PID}" 2>/dev/null || true
    wait "${PORT_WATCHDOG_PID}" 2>/dev/null || true
    PORT_WATCHDOG_PID=""
  fi
  if [[ -n "${AUTHORIZED_CLEANUP_PATH}" ]]; then
    if [[ -w "${AUTHORIZED_CLEANUP_PATH}" ]]; then
      printf '1\n' >"${AUTHORIZED_CLEANUP_PATH}" || true
      usb_log "device=${AUTHORIZED_CLEANUP_PATH%/authorized} cleanup=authorized-1"
    else
      usb_log "ERROR cleanup unavailable authorized=${AUTHORIZED_CLEANUP_PATH}"
    fi
    AUTHORIZED_CLEANUP_PATH=""
  fi
  if [[ -n "${PORT_CLEANUP_PATH}" ]]; then
    if [[ -w "${PORT_CLEANUP_PATH}" ]]; then
      printf '0\n' >"${PORT_CLEANUP_PATH}" || true
      usb_log "port=${PORT_CLEANUP_PATH} cleanup=disable-0"
    else
      usb_log "ERROR cleanup unavailable disable=${PORT_CLEANUP_PATH}"
    fi
    PORT_CLEANUP_PATH=""
  fi
}

trap 'cleanup_recovery_controls || true' EXIT
trap 'exit 143' TERM
trap 'exit 130' INT

recovery_delay() {
  sleep "$1" &
  RECOVERY_DELAY_PID=$!
  wait "${RECOVERY_DELAY_PID}" || true
  RECOVERY_DELAY_PID=""
}

run_port_disable_watchdog_window() {
  local port_disable="$1"
  local off_seconds="${XTION_USB_DISCONNECT_DELAY_SEC}"
  local setsid_bin watchdog_script
  if [[ ! "${off_seconds}" =~ ^[0-9]+$ || ! "${XTION_PORT_WATCHDOG_TIMEOUT_SEC}" =~ ^[1-9][0-9]*$ ]]; then
    usb_log "ERROR invalid Xtion root-port watchdog timing disconnect=${off_seconds} watchdog=${XTION_PORT_WATCHDOG_TIMEOUT_SEC}"
    return 1
  fi
  if (( off_seconds > XTION_PORT_WATCHDOG_TIMEOUT_SEC )); then
    off_seconds="${XTION_PORT_WATCHDOG_TIMEOUT_SEC}"
  fi
  if [[ -x /usr/bin/setsid ]]; then
    setsid_bin="/usr/bin/setsid"
  elif [[ -x /bin/setsid ]]; then
    setsid_bin="/bin/setsid"
  else
    usb_log "ERROR setsid unavailable; refusing Xtion root-port cycle"
    return 1
  fi
  if [[ ! -x /bin/bash ]]; then
    usb_log "ERROR /bin/bash unavailable; refusing Xtion root-port cycle"
    return 1
  fi
  watchdog_script='set -eu
port_disable="$1"
off_seconds="$2"
tick=0
ticks=$((off_seconds * 10))
restore_port() {
  printf "0\n" >"${port_disable}" 2>/dev/null || true
}
trap restore_port EXIT TERM INT HUP
printf "1\n" >"${port_disable}"
while (( tick < ticks )); do
  sleep 0.1
  tick=$((tick + 1))
done
printf "0\n" >"${port_disable}"
trap - EXIT TERM INT HUP'
  usb_log "port=${port_disable} action=disable-1 watchdog=${XTION_PORT_WATCHDOG_TIMEOUT_SEC}s session=independent"
  "${setsid_bin}" "/bin/bash" -c "${watchdog_script}" xtion-port-watchdog "${port_disable}" "${off_seconds}" &
  PORT_WATCHDOG_PID=$!
  usb_log "port=${port_disable} watchdog_pid=${PORT_WATCHDOG_PID}"
  local watchdog_result=0
  wait "${PORT_WATCHDOG_PID}" || watchdog_result=$?
  PORT_WATCHDOG_PID=""
  if [[ "${watchdog_result}" -eq 0 ]]; then
    usb_log "port=${port_disable} action=disable-0 watchdog-complete"
  fi
  return "${watchdog_result}"
}

watchdog_tools_available() {
  [[ -x /bin/bash ]] || return 1
  [[ -x /usr/bin/setsid || -x /bin/setsid ]]
}

set_recovery_status() {
  local status="$1"
  local status_dir status_tmp
  if [[ -L "${XTION_RECOVERY_STATUS_FILE}" ]]; then
    usb_log "ERROR refusing symlink recovery status path=${XTION_RECOVERY_STATUS_FILE}"
    return 1
  fi
  status_dir="$(dirname "${XTION_RECOVERY_STATUS_FILE}")"
  if ! mkdir -p "${status_dir}"; then
    usb_log "ERROR cannot create recovery status directory path=${status_dir}"
    return 1
  fi
  if ! status_tmp="$(mktemp "${status_dir}/.recovery-status.XXXXXX")"; then
    usb_log "ERROR cannot allocate recovery status temporary file path=${status_dir}"
    return 1
  fi
  if ! printf '%s\n' "${status}" >"${status_tmp}" || \
     ! chmod 644 "${status_tmp}" || \
     ! mv -f "${status_tmp}" "${XTION_RECOVERY_STATUS_FILE}"; then
    rm -f "${status_tmp}"
    usb_log "ERROR cannot commit recovery status path=${XTION_RECOVERY_STATUS_FILE}"
    return 1
  fi
}

clear_recovery_status() {
  if [[ -L "${XTION_RECOVERY_STATUS_FILE}" ]]; then
    usb_log "ERROR refusing symlink recovery status path=${XTION_RECOVERY_STATUS_FILE}"
    return 1
  fi
  rm -f "${XTION_RECOVERY_STATUS_FILE}"
}

port_cycle_attempt_is_persisted() {
  [[ -r "${XTION_RECOVERY_STATUS_FILE}" ]] || return 1
  [[ "$(cat "${XTION_RECOVERY_STATUS_FILE}" 2>/dev/null || true)" == "XTION_PORT_CYCLE_ATTEMPTED" ]]
}

capture_recovery_start_boundary() {
  local uptime _idle
  if [[ ! -r "${XTION_UPTIME_FILE}" ]] || ! read -r uptime _idle <"${XTION_UPTIME_FILE}"; then
    usb_log "WARN dmesg_window=unavailable reason=uptime-unreadable path=${XTION_UPTIME_FILE}"
    return 1
  fi
  if [[ ! "${uptime}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
    usb_log "WARN dmesg_window=unavailable reason=uptime-invalid value=${uptime}"
    return 1
  fi
  RECOVERY_START_MONOTONIC="${uptime}"
}

read_recovery_dmesg_window() {
  local kernel_log
  if [[ -z "${RECOVERY_START_MONOTONIC}" ]]; then
    return 2
  fi
  if ! kernel_log="$(dmesg 2>/dev/null)"; then
    return 2
  fi
  if [[ -z "${kernel_log}" ]]; then
    return 1
  fi
  printf '%s\n' "${kernel_log}" | awk -v start="${RECOVERY_START_MONOTONIC}" '
    BEGIN { parsed = 0 }
    /^\[[[:space:]]*[0-9]+([.][0-9]+)?\]/ {
      line = $0
      sub(/^\[[[:space:]]*/, "", line)
      split(line, fields, "]")
      parsed += 1
      if ((fields[1] + 0) >= (start + 0)) print $0
    }
    END {
      if (NR > 0 && parsed == 0) exit 2
    }
  '
}

derive_exact_xtion_root_port_disable() {
  local bus_number root_port root_hub root_hub_path controller_path expected_bus_path
  local port_disable port_disable_path
  if [[ ! "${XTION_LOCAL_USB_DEVICE}" =~ ^([0-9]+)-([0-9]+)$ ]]; then
    usb_log "ERROR Xtion root-port topology rejected device=${XTION_LOCAL_USB_DEVICE}"
    return "${XTION_TOPOLOGY_REJECTED}"
  fi
  bus_number="${BASH_REMATCH[1]}"
  root_port="${BASH_REMATCH[2]}"
  root_hub="${XTION_USB_DEVICES_DIR}/usb${bus_number}"
  root_hub_path="$(readlink -f -- "${root_hub}" 2>/dev/null || true)"
  controller_path="$(readlink -f -- "${XTION_LOCAL_CONTROLLER_PATH}" 2>/dev/null || true)"
  expected_bus_path="${controller_path}/usb${bus_number}"
  if [[ -z "${controller_path}" || -z "${root_hub_path}" || "${root_hub_path}" != "${expected_bus_path}" ]]; then
    usb_log "ERROR Xtion root-hub topology rejected controller=${controller_path} expected=${expected_bus_path} actual=${root_hub_path}"
    return "${XTION_TOPOLOGY_REJECTED}"
  fi
  port_disable="${root_hub_path}/${bus_number}-0:1.0/usb${bus_number}-port${root_port}/disable"
  port_disable_path="$(readlink -f -- "${port_disable}" 2>/dev/null || true)"
  if [[ -z "${port_disable_path}" || "${port_disable_path}" != "${port_disable}" || "${port_disable_path}" != "${controller_path}/"* ]]; then
    usb_log "ERROR Xtion root-port canonical topology rejected controller=${controller_path} expected=${port_disable} actual=${port_disable_path}"
    return "${XTION_TOPOLOGY_REJECTED}"
  fi
  if [[ ! -e "${port_disable_path}" || ! -w "${port_disable_path}" ]]; then
    usb_log "ERROR permission denied for Xtion USB root-port disable control path=${port_disable_path}"
    return "${XTION_PERMISSION_DENIED}"
  fi
  printf '%s\n' "${port_disable_path}"
}

enumeration_requires_vbus_power_cycle() {
  local kernel_log port_disable port_name window_result=0 derive_result=0
  port_disable="$(derive_exact_xtion_root_port_disable)" || derive_result=$?
  if [[ "${derive_result}" -ne 0 ]]; then
    return "${derive_result}"
  fi
  port_name="$(basename "$(dirname "${port_disable}")")"
  kernel_log="$(read_recovery_dmesg_window)" || window_result=$?
  if [[ "${window_result}" -eq 2 ]]; then
    usb_log "WARN dmesg_window=unavailable reason=timestamp-boundary-unavailable"
    return 2
  fi
  if [[ "${window_result}" -ne 0 ]]; then
    return 1
  fi
  [[ "${kernel_log}" == *"usb ${XTION_LOCAL_USB_DEVICE}:"*"error -110"* ]] || return 1
  [[ "${kernel_log}" == *"usb ${port_name}: unable to enumerate USB device"* ]]
}

latch_vbus_power_cycle_required() {
  if port_cycle_attempt_is_persisted; then
    usb_log "ERROR state=XTION_PORT_CYCLE_ATTEMPTED device=${XTION_LOCAL_USB_DEVICE} preserving persisted attempt after recovery failure"
    return "${XTION_VBUS_REQUIRED}"
  fi
  if ! set_recovery_status "VBUS_POWER_CYCLE_REQUIRED"; then
    return 1
  fi
  usb_log "ERROR state=VBUS_POWER_CYCLE_REQUIRED device=${XTION_LOCAL_USB_DEVICE} reason=descriptor-timeout--110-and-unable-to-enumerate; dedicated-root-port-cycle-required-or-failed"
  return "${XTION_VBUS_REQUIRED}"
}

latch_dmesg_window_unavailable() {
  if port_cycle_attempt_is_persisted; then
    usb_log "ERROR state=XTION_PORT_CYCLE_ATTEMPTED device=${XTION_LOCAL_USB_DEVICE} preserving persisted attempt with unavailable dmesg window"
    return "${XTION_DMESG_WINDOW_UNAVAILABLE}"
  fi
  if ! set_recovery_status "DMESG_WINDOW_UNAVAILABLE"; then
    return 1
  fi
  usb_log "ERROR state=DMESG_WINDOW_UNAVAILABLE device=${XTION_LOCAL_USB_DEVICE} dmesg_window=unavailable; refusing to infer VBUS state from unbounded kernel history"
  return "${XTION_DMESG_WINDOW_UNAVAILABLE}"
}

classify_failed_safe_reset() {
  local detection_result=0
  enumeration_requires_vbus_power_cycle || detection_result=$?
  if [[ "${detection_result}" -eq 0 ]]; then
    latch_vbus_power_cycle_required
    return $?
  fi
  if [[ "${detection_result}" -eq 2 ]]; then
    latch_dmesg_window_unavailable
    return $?
  fi
  usb_log "ERROR device=${XTION_LOCAL_USB_DEVICE} safe-software-reset-failed reason=no-new-descriptor-timeout"
  return 1
}

find_xtion_device() {
  local device path expected_path root_hub_path controller_path expected_bus_path bus_number found=""
  if [[ ! "${XTION_LOCAL_USB_DEVICE}" =~ ^([0-9]+)-([0-9]+)$ ]]; then
    usb_log "ERROR Xtion device topology rejected device=${XTION_LOCAL_USB_DEVICE}"
    return "${XTION_TOPOLOGY_REJECTED}"
  fi
  bus_number="${BASH_REMATCH[1]}"
  root_hub_path="$(readlink -f -- "${XTION_USB_DEVICES_DIR}/usb${bus_number}" 2>/dev/null || true)"
  controller_path="$(readlink -f -- "${XTION_LOCAL_CONTROLLER_PATH}" 2>/dev/null || true)"
  expected_bus_path="${controller_path}/usb${bus_number}"
  expected_path="${root_hub_path}/${XTION_LOCAL_USB_DEVICE}"
  if [[ -z "${controller_path}" || -z "${root_hub_path}" || "${root_hub_path}" != "${expected_bus_path}" ]]; then
    usb_log "ERROR Xtion root-hub topology rejected controller=${controller_path} expected=${expected_bus_path} actual=${root_hub_path}"
    return "${XTION_TOPOLOGY_REJECTED}"
  fi
  for device in "${XTION_USB_DEVICES_DIR}"/*; do
    [[ -f "${device}/idVendor" && -f "${device}/idProduct" ]] || continue
    [[ "$(cat "${device}/idVendor")" == "1d27" ]] || continue
    [[ "$(cat "${device}/idProduct")" == "0601" ]] || continue
    path="$(readlink -f -- "${device}" 2>/dev/null || true)"
    if [[ "${path}" != "${expected_path}" ]]; then
      usb_log "ERROR enumerated Xtion topology rejected expected=${expected_path} actual=${path}"
      return "${XTION_TOPOLOGY_REJECTED}"
    fi
    if [[ -n "${found}" ]]; then
      usb_log "ERROR multiple Xtion device entries rejected first=${found} second=${path}"
      return "${XTION_TOPOLOGY_REJECTED}"
    fi
    found="${path}"
  done
  if [[ -z "${found}" ]]; then
    return 1
  fi
  printf '%s\n' "${found}"
}

wait_for_xtion_device() {
  local deadline
  deadline=$((SECONDS + XTION_USB_ENUMERATION_TIMEOUT_SEC))
  while true; do
    if find_xtion_device >/dev/null; then
      return 0
    fi
    if (( SECONDS >= deadline )); then
      break
    fi
    sleep 1
  done
  return 1
}

verify_exact_port_is_safe() {
  local port_disable derive_result=0 device name vendor product path expected_path bus_number root_hub_path
  port_disable="$(derive_exact_xtion_root_port_disable)" || derive_result=$?
  if [[ "${derive_result}" -ne 0 ]]; then
    return "${derive_result}"
  fi
  [[ "${XTION_LOCAL_USB_DEVICE}" =~ ^([0-9]+)-([0-9]+)$ ]] || return "${XTION_TOPOLOGY_REJECTED}"
  bus_number="${BASH_REMATCH[1]}"
  root_hub_path="$(readlink -f -- "${XTION_USB_DEVICES_DIR}/usb${bus_number}" 2>/dev/null || true)"
  expected_path="${root_hub_path}/${XTION_LOCAL_USB_DEVICE}"
  for device in \
    "${XTION_USB_DEVICES_DIR}/${XTION_LOCAL_USB_DEVICE}" \
    "${XTION_USB_DEVICES_DIR}/${XTION_LOCAL_USB_DEVICE}."*; do
    [[ -f "${device}/idVendor" && -f "${device}/idProduct" ]] || continue
    name="$(basename "${device}")"
    vendor="$(cat "${device}/idVendor")"
    product="$(cat "${device}/idProduct")"
    path="$(readlink -f -- "${device}" 2>/dev/null || true)"
    if [[ "${vendor}" == "1d27" && "${product}" == "0601" && "${path}" == "${expected_path}" ]]; then
      continue
    fi
    usb_log "ERROR non-Xtion USB device occupies approved port entry=${name} vid=${vendor} pid=${product} path=${path}"
    return "${XTION_PORT_OCCUPIED}"
  done
  printf '%s\n' "${port_disable}"
}

reset_enumerated_xtion_device() {
  local device="$1"
  local authorized="${device}/authorized"
  if [[ ! -e "${authorized}" || ! -w "${authorized}" ]]; then
    usb_log "ERROR permission denied for Xtion authorized control path=${authorized}"
    return "${XTION_PERMISSION_DENIED}"
  fi
  AUTHORIZED_CLEANUP_PATH="${authorized}"
  usb_log "device=${device} action=authorized-0"
  if ! printf '0\n' >"${authorized}"; then
    return "${XTION_PERMISSION_DENIED}"
  fi
  recovery_delay "${XTION_USB_DISCONNECT_DELAY_SEC}"
  usb_log "device=${device} action=authorized-1"
  if ! printf '1\n' >"${authorized}"; then
    return "${XTION_PERMISSION_DENIED}"
  fi
  AUTHORIZED_CLEANUP_PATH=""
  if wait_for_xtion_device; then
    return 0
  fi
  classify_failed_safe_reset
}

cycle_exact_xtion_root_port() {
  local port_disable verify_result=0
  port_disable="$(verify_exact_port_is_safe)" || verify_result=$?
  if [[ "${verify_result}" -ne 0 ]]; then
    return "${verify_result}"
  fi
  if port_cycle_attempt_is_persisted; then
    usb_log "ERROR state=XTION_PORT_CYCLE_ATTEMPTED device=${XTION_LOCAL_USB_DEVICE} repeated root-port cycle rejected"
    return "${XTION_VBUS_REQUIRED}"
  fi
  if ! watchdog_tools_available; then
    usb_log "ERROR setsid or /bin/bash unavailable; root-port cycle rejected before persistent state change"
    return 1
  fi
  set_recovery_status "XTION_PORT_CYCLE_ATTEMPTED" || return 1
  PORT_CLEANUP_PATH="${port_disable}"
  if ! run_port_disable_watchdog_window "${port_disable}"; then
    return "${XTION_PERMISSION_DENIED}"
  fi
  PORT_CLEANUP_PATH=""
  if wait_for_xtion_device; then
    usb_log "port=${port_disable} result=xtion-enumerated"
    return 0
  fi
  classify_failed_safe_reset
}

prepare_xtion_usb() {
  local device discovery_result=0
  if [[ "${XTION_RESET_USB}" == "1" && "${XTION_POWER_CYCLE_USB}" == "1" ]]; then
    usb_log "ERROR mutually exclusive USB recovery stages requested"
    return "${XTION_TOPOLOGY_REJECTED}"
  fi
  device="$(find_xtion_device)" || discovery_result=$?
  if [[ "${discovery_result}" -eq "${XTION_TOPOLOGY_REJECTED}" ]]; then
    return "${XTION_TOPOLOGY_REJECTED}"
  fi
  if [[ "${XTION_POWER_CYCLE_USB}" == "1" ]]; then
    cycle_exact_xtion_root_port
    return $?
  fi
  if [[ "${discovery_result}" -eq 0 ]]; then
    if [[ "${XTION_RESET_USB}" == "1" ]]; then
      reset_enumerated_xtion_device "${device}"
      return $?
    fi
    return 0
  fi
  if [[ "${XTION_RESET_USB}" != "1" ]]; then
    usb_log "ERROR device=${XTION_LOCAL_USB_DEVICE} missing in process-only recovery stage; no USB control was changed"
    return 2
  fi
  usb_log "ERROR device=${XTION_LOCAL_USB_DEVICE} missing in authorized-reset stage; root port was not changed"
  classify_failed_safe_reset
}

capture_recovery_start_boundary || true

if [[ "${XTION_USB_RECOVERY_ONLY}" == "1" ]]; then
  recovery_result=0
  prepare_xtion_usb || recovery_result=$?
  exit "${recovery_result}"
fi

stop_pid() {
  local pid="$1"
  if ! kill -0 "${pid}" 2>/dev/null; then
    return
  fi
  kill -TERM "${pid}" 2>/dev/null || true
  for _ in $(seq 1 25); do
    if ! kill -0 "${pid}" 2>/dev/null; then
      return
    fi
    sleep 0.2
  done
  kill -KILL "${pid}" 2>/dev/null || true
}

if [[ -s "${PID_FILE}" ]]; then
  stop_pid "$(cat "${PID_FILE}")"
fi
for pid in $(fuser "${PORT}/tcp" 2>/dev/null || true); do
  exe="$(readlink -f "/proc/${pid}/exe" 2>/dev/null || true)"
  if [[ "$(basename "${exe}")" == "xtion_rga_mpp_mjpeg" ]]; then
    stop_pid "${pid}"
  fi
done
while read -r pid args; do
  if [[ "${args}" == *"xtion_rga_mpp_mjpeg --port ${PORT} "* ]]; then
    stop_pid "${pid}"
  fi
done < <(ps -eo pid=,args=)
rm -f "${PID_FILE}"

if prepare_xtion_usb; then
  :
else
  recovery_result=$?
  usb_log "ERROR Xtion USB preparation failed result=${recovery_result}; camera stream will not be started"
  exit "${recovery_result}"
fi

rm -f "${LOG}"

setsid env \
  PORT="${PORT}" \
  WIDTH="${WIDTH:-640}" \
  HEIGHT="${HEIGHT:-480}" \
  FPS="${FPS:-15}" \
  OUTPUT_WIDTH="${OUTPUT_WIDTH:-640}" \
  OUTPUT_HEIGHT="${OUTPUT_HEIGHT:-480}" \
  QUALITY="${QUALITY:-75}" \
  LOG="${LOG}" \
  ./run_xtion_rga_mpp_live.sh "$@" 9>&- </dev/null >/dev/null 2>&1 &
stream_pid=$!
printf '%s\n' "${stream_pid}" >"${PID_FILE}"

ready=0
for _ in $(seq 1 20); do
  if curl -fsS --max-time 1 "http://127.0.0.1:${PORT}/status.json" >/dev/null; then
    ready=1
    break
  fi
  sleep 0.5
done
if [[ "${ready}" != "1" ]]; then
  echo "xtion_rga_mpp_mjpeg did not become ready; see ${LOG}" >&2
  tail -40 "${LOG}" >&2 || true
  stop_pid "${stream_pid}"
  exit 1
fi

read_counts() {
  curl -fsS --max-time 2 "http://127.0.0.1:${PORT}/status.json" |
    python3 -c 'import json,sys; d=json.load(sys.stdin); print(int(d.get("frame_count", 0)), int(d.get("depth_frame_count", 0)))'
}

read -r rgb1 depth1 < <(read_counts)
sleep 2
read -r rgb2 depth2 < <(read_counts)
sleep 2
read -r rgb3 depth3 < <(read_counts)
if (( rgb2 <= rgb1 || rgb3 <= rgb2 || depth2 <= depth1 || depth3 <= depth2 )); then
  echo "RGB/Depth counters did not advance: rgb=${rgb1},${rgb2},${rgb3} depth=${depth1},${depth2},${depth3}" >&2
  stop_pid "${stream_pid}"
  rm -f "${PID_FILE}"
  exit 1
fi

if ! clear_recovery_status; then
  echo "RGB/Depth recovered but recovery status could not be cleared" >&2
  stop_pid "${stream_pid}"
  rm -f "${PID_FILE}"
  exit 1
fi

echo "xtion_rga_mpp_mjpeg started on port ${PORT}; RGB/Depth counters active; log=${LOG}"
