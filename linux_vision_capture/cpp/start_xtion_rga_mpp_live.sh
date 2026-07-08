#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

PORT="${PORT:-8080}"
LOG="${LOG:-xtion_rga_mpp_mjpeg.log}"

fuser -k "${PORT}/tcp" >/dev/null 2>&1 || true
rm -f "${LOG}"

setsid -f env \
  PORT="${PORT}" \
  WIDTH="${WIDTH:-640}" \
  HEIGHT="${HEIGHT:-480}" \
  FPS="${FPS:-30}" \
  OUTPUT_WIDTH="${OUTPUT_WIDTH:-640}" \
  OUTPUT_HEIGHT="${OUTPUT_HEIGHT:-480}" \
  QUALITY="${QUALITY:-75}" \
  LOG="${LOG}" \
  ./run_xtion_rga_mpp_live.sh "$@" </dev/null >/dev/null 2>&1

sleep 1
if ! curl -fsS --max-time 2 "http://127.0.0.1:${PORT}/status.json" >/dev/null; then
  echo "xtion_rga_mpp_mjpeg did not become ready; see ${LOG}" >&2
  tail -40 "${LOG}" >&2 || true
  exit 1
fi

echo "xtion_rga_mpp_mjpeg started on port ${PORT}; log=${LOG}"
