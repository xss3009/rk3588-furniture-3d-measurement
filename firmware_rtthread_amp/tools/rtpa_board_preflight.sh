#!/usr/bin/env bash
set -u

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
CLI="${RTPA_STEPPER_CLI:-$SCRIPT_DIR/rtpa_stepper_cli}"
DAEMON_CLIENT="${RTPA_MOTOR_DAEMON_CLIENT:-$SCRIPT_DIR/rtpa_motor_daemon_client.py}"
BITRATE=500000
DAEMON_SERVICE="rtpa-motor-daemon.service"
DAEMON_SOCKET="/run/rtpa-motor.sock"
CAN_MONITOR_IFACE="can0"
SKIP_DAEMON=0
CHECK_CAN_MONITOR=0
FAILURES=0

usage() {
    cat <<EOF
usage: $0 [options]

Options:
  --cli <path>              Path to rtpa_stepper_cli
  --bitrate <500000|1000000>
  --daemon-client <path>    Path to rtpa_motor_daemon_client.py
  --daemon-service <name>   Motor daemon service, default rtpa-motor-daemon.service
  --daemon-socket <path>    Motor daemon socket, default /run/rtpa-motor.sock
  --skip-daemon             Skip motor daemon check before daemon installation
  --check-can-monitor       Also check external CAN monitor tools/interface
  --can-iface <name>        External CAN monitor interface, default can0
  -h, --help                Show this help

No motion is performed. This is a no-motion gate before smoke or motion tests.
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --cli)
            CLI="$2"
            shift 2
            ;;
        --bitrate)
            BITRATE="$2"
            shift 2
            ;;
        --daemon-client)
            DAEMON_CLIENT="$2"
            shift 2
            ;;
        --daemon-service)
            DAEMON_SERVICE="$2"
            shift 2
            ;;
        --daemon-socket)
            DAEMON_SOCKET="$2"
            shift 2
            ;;
        --skip-daemon)
            SKIP_DAEMON=1
            shift
            ;;
        --check-can-monitor)
            CHECK_CAN_MONITOR=1
            shift
            ;;
        --can-iface)
            CAN_MONITOR_IFACE="$2"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "unknown option: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

record_pass() {
    echo "PASS: $*"
}

record_fail() {
    echo "FAIL: $*" >&2
    FAILURES=$((FAILURES + 1))
}

check_json_status() {
    local first_json="$1"
    local second_json="$2"

    python3 - "$first_json" "$second_json" "$BITRATE" <<'PY'
import json
import sys

first = json.loads(sys.argv[1])
second = json.loads(sys.argv[2])
expected_bitrate = int(sys.argv[3])
expected_nodes = {0: 1, 1: 2}

errors = []

if int(second.get("heartbeat", -1)) <= int(first.get("heartbeat", -1)):
    errors.append("heartbeat did not increase")

for label, status in (("first", first), ("second", second)):
    if int(status.get("last_result", 0)) != 0:
        errors.append("%s last_result=%s" % (label, status.get("last_result")))
    if int(status.get("last_error", 0)) != 0:
        errors.append("%s last_error=%s" % (label, status.get("last_error")))
    motors = status.get("motors", [])
    if len(motors) < 2:
        errors.append("%s status has fewer than two motors" % label)
        continue
    for motor in motors[:2]:
        motor_id = int(motor.get("motor", -1))
        node_id = int(motor.get("node_id", -1))
        transport = int(motor.get("transport", -1))
        can_error_count = int(motor.get("can_error_count", -1))
        last_result = int(motor.get("last_result", -1))
        last_error = int(motor.get("last_error", -1))
        bitrate = int(motor.get("can_bitrate", -1))
        if motor_id in expected_nodes and node_id != expected_nodes[motor_id]:
            errors.append("%s motor%d node_id=%d expected=%d" % (label, motor_id, node_id, expected_nodes[motor_id]))
        if transport != 1:
            errors.append("%s motor%d transport=%d expected=1" % (label, motor_id, transport))
        if bitrate != expected_bitrate:
            errors.append("%s motor%d can_bitrate=%d expected=%d" % (label, motor_id, bitrate, expected_bitrate))
        if can_error_count != 0:
            errors.append("%s motor%d can_error_count=%d" % (label, motor_id, can_error_count))
        if last_result != 0:
            errors.append("%s motor%d last_result=%d" % (label, motor_id, last_result))
        if last_error != 0:
            errors.append("%s motor%d last_error=%d" % (label, motor_id, last_error))

if errors:
    for error in errors:
        print("FAIL: " + error)
    sys.exit(1)

print("PASS: heartbeat/node_id/transport/can_error_count/last_result/last_error checks")
PY
}

echo "rtpa_board_preflight"
echo "time=$(date -Iseconds)"
echo "cli=$CLI"
echo "daemon_client=$DAEMON_CLIENT"
echo "bitrate=$BITRATE"
echo "daemon_service=$DAEMON_SERVICE"
echo "daemon_socket=$DAEMON_SOCKET"
echo "can_monitor_iface=$CAN_MONITOR_IFACE"
echo "No motion will be performed."

if [ "$BITRATE" != "500000" ] && [ "$BITRATE" != "1000000" ]; then
    record_fail "invalid bitrate: $BITRATE"
fi

if [ "$(id -u)" != "0" ]; then
    record_fail "run as root; rtpa_stepper_cli maps /dev/mem"
else
    record_pass "running as root"
fi

if [ -x "$CLI" ]; then
    record_pass "CLI executable exists: $CLI"
else
    record_fail "CLI is missing or not executable: $CLI"
fi

if [ "$SKIP_DAEMON" -eq 0 ]; then
    if command -v systemctl >/dev/null 2>&1; then
        if systemctl is-active --quiet "$DAEMON_SERVICE"; then
            record_pass "motor daemon service is active: $DAEMON_SERVICE"
        else
            record_fail "motor daemon service is not active: $DAEMON_SERVICE"
        fi
    else
        record_fail "systemctl is missing"
    fi

    if [ -S "$DAEMON_SOCKET" ]; then
        record_pass "motor daemon socket exists: $DAEMON_SOCKET"
    else
        record_fail "motor daemon socket missing: $DAEMON_SOCKET"
    fi

    if [ -x "$DAEMON_CLIENT" ]; then
        if "$DAEMON_CLIENT" --socket "$DAEMON_SOCKET" status >/tmp/rtpa_preflight_daemon_status.out 2>/tmp/rtpa_preflight_daemon_status.err; then
            record_pass "rtpa_motor_daemon_client.py status"
        else
            record_fail "daemon status failed: $(cat /tmp/rtpa_preflight_daemon_status.err)"
        fi
    else
        record_fail "daemon client is missing or not executable: $DAEMON_CLIENT"
    fi
else
    echo "SKIP: motor daemon check"
fi

if [ "$CHECK_CAN_MONITOR" -eq 1 ]; then
    if command -v candump >/dev/null 2>&1; then
        record_pass "candump is available"
    else
        record_fail "candump is missing; install can-utils"
    fi
    if ip link show "$CAN_MONITOR_IFACE" >/dev/null 2>&1; then
        record_pass "external CAN monitor interface exists: $CAN_MONITOR_IFACE"
    else
        record_fail "external CAN monitor interface missing: $CAN_MONITOR_IFACE"
    fi
fi

if [ -x "$CLI" ]; then
    FIRST_STATUS=$("$CLI" --bitrate "$BITRATE" status --json 2>/tmp/rtpa_preflight_status.err)
    FIRST_RET=$?
    if [ "$FIRST_RET" -ne 0 ]; then
        record_fail "first status read failed: $(cat /tmp/rtpa_preflight_status.err)"
    else
        sleep 1
        SECOND_STATUS=$("$CLI" --bitrate "$BITRATE" status --json 2>/tmp/rtpa_preflight_status.err)
        SECOND_RET=$?
        if [ "$SECOND_RET" -ne 0 ]; then
            record_fail "second status read failed: $(cat /tmp/rtpa_preflight_status.err)"
        else
            if check_json_status "$FIRST_STATUS" "$SECOND_STATUS"; then
                :
            else
                FAILURES=$((FAILURES + 1))
            fi
        fi
    fi
fi

if [ "$FAILURES" -eq 0 ]; then
    echo "result=PASS"
    exit 0
fi

echo "result=FAIL"
exit 1
