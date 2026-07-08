#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

PORT="${PORT:-8080}"
WIDTH="${WIDTH:-640}"
HEIGHT="${HEIGHT:-480}"
FPS="${FPS:-30}"
OUTPUT_WIDTH="${OUTPUT_WIDTH:-640}"
OUTPUT_HEIGHT="${OUTPUT_HEIGHT:-480}"
QUALITY="${QUALITY:-75}"
LOG="${LOG:-xtion_rga_mpp_mjpeg.log}"

fuser -k "${PORT}/tcp" >/dev/null 2>&1 || true

./xtion_rga_mpp_mjpeg \
  --port "${PORT}" \
  --width "${WIDTH}" \
  --height "${HEIGHT}" \
  --fps "${FPS}" \
  --output-width "${OUTPUT_WIDTH}" \
  --output-height "${OUTPUT_HEIGHT}" \
  --quality "${QUALITY}" \
  "$@" >"${LOG}" 2>&1
