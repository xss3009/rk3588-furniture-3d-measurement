#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

install -o root -g root -m 0755 \
  "${SCRIPT_DIR}/systemd/rtpa-xtion-no-audio" \
  /usr/local/sbin/rtpa-xtion-no-audio
install -o root -g root -m 0644 \
  "${SCRIPT_DIR}/systemd/99-rtpa-xtion-no-audio.rules" \
  /etc/udev/rules.d/99-rtpa-xtion-no-audio.rules
install -o root -g root -m 0644 \
  "${SCRIPT_DIR}/systemd/rtpa-xtion-no-audio.service" \
  /etc/systemd/system/rtpa-xtion-no-audio.service

udevadm control --reload-rules
systemctl daemon-reload
systemctl enable --now rtpa-xtion-no-audio.service

printf 'Xtion USB audio isolation installed.\n'
