#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

PORT="${PORT:-8080}"
LOG="${LOG:-xtion_rga_mpp_mjpeg.log}"
PID_FILE="${PID_FILE:-/tmp/xtion_rga_mpp_mjpeg-${PORT}.pid}"
LOCK_FILE="${LOCK_FILE:-/tmp/xtion_rga_mpp_mjpeg-${PORT}.lock}"
XTION_RESET_USB="${XTION_RESET_USB:-1}"

exec 9>"${LOCK_FILE}"
flock -x 9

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

find_xtion_controller() {
  local device path name
  for device in /sys/bus/usb/devices/*; do
    [[ -f "${device}/idVendor" && -f "${device}/idProduct" ]] || continue
    [[ "$(cat "${device}/idVendor")" == "1d27" ]] || continue
    [[ "$(cat "${device}/idProduct")" == "0601" ]] || continue
    path="$(readlink -f "${device}")"
    while [[ "${path}" != "/" ]]; do
      name="$(basename "${path}")"
      if [[ "${name}" == xhci-hcd.*.auto ]]; then
        printf '%s\n' "${name}"
        return 0
      fi
      path="$(dirname "${path}")"
    done
  done
  return 1
}

if [[ "${XTION_RESET_USB}" == "1" ]]; then
  controller="$(find_xtion_controller || true)"
  if [[ -n "${controller}" ]]; then
    printf '%s\n' "${controller}" | tee /sys/bus/platform/drivers/xhci-hcd/unbind >/dev/null
    sleep 3
    printf '%s\n' "${controller}" | tee /sys/bus/platform/drivers/xhci-hcd/bind >/dev/null
    sleep 6
  fi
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
  ./run_xtion_rga_mpp_live.sh "$@" </dev/null >/dev/null 2>&1 &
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

echo "xtion_rga_mpp_mjpeg started on port ${PORT}; RGB/Depth counters active; log=${LOG}"
