#!/bin/sh
set -eu

NO_START=0

for arg in "$@"; do
    case "$arg" in
        --no-start)
            NO_START=1
            ;;
        -h|--help)
            echo "usage: $0 [--no-start]"
            exit 0
            ;;
        *)
            echo "unknown option: $arg" >&2
            exit 1
            ;;
    esac
done

if [ "$(id -u)" -ne 0 ]; then
    echo "please run as root" >&2
    exit 1
fi

cd "$(dirname "$0")"

install -m 0755 rtpa_motor_daemon /usr/local/bin/rtpa_motor_daemon
install -m 0755 rtpa_motor_daemon_client.py /usr/local/bin/rtpa_motor_daemon_client
install -m 0644 systemd/rtpa-motor-daemon.service /etc/systemd/system/rtpa-motor-daemon.service

if [ ! -f /etc/default/rtpa-motor-daemon ]; then
    install -m 0644 systemd/rtpa-motor-daemon.env /etc/default/rtpa-motor-daemon
else
    echo "keep existing /etc/default/rtpa-motor-daemon"
fi

systemctl daemon-reload
systemctl enable rtpa-motor-daemon.service

if [ "$NO_START" -eq 0 ]; then
    systemctl start rtpa-motor-daemon.service
fi

systemctl status rtpa-motor-daemon.service --no-pager || true
