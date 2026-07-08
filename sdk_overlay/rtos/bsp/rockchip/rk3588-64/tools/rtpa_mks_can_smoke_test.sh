#!/usr/bin/env bash
set -u

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
CLI="${RTPA_STEPPER_CLI:-$SCRIPT_DIR/rtpa_stepper_cli}"
LOG_DIR="${RTPA_SMOKE_LOG_DIR:-$SCRIPT_DIR/smoke_logs}"
BITRATE=500000
MOVE_TEST=0
CALIBRATION_JSON=""
TURNTABLE_MDEG=1000
LINEAR_UM=1000
RPM=60
TIMEOUT_MS=10000

usage() {
    cat <<EOF
usage: $0 [options]

Options:
  --cli <path>              Path to rtpa_stepper_cli
  --log-dir <path>          Directory for logs
  --bitrate <500000|1000000>
  --move-test               Enable tiny motion tests
  --calibration-json <path> Load calibration JSON into rtpa_stepper_cli for this run
  --turntable-mdeg <value>  Tiny turntable move, default 1000
  --linear-um <value>       Tiny linear move, default 1000
  --rpm <value>             Motion speed, default 60
  --timeout-ms <value>      Command timeout, default 10000
  -h, --help                Show this help

Default mode is no-motion: status, heartbeat, clear-error, and read-position only.
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --cli)
            CLI="$2"
            shift 2
            ;;
        --log-dir)
            LOG_DIR="$2"
            shift 2
            ;;
        --bitrate)
            BITRATE="$2"
            shift 2
            ;;
        --move-test)
            MOVE_TEST=1
            shift
            ;;
        --calibration-json)
            CALIBRATION_JSON="$2"
            shift 2
            ;;
        --turntable-mdeg)
            TURNTABLE_MDEG="$2"
            shift 2
            ;;
        --linear-um)
            LINEAR_UM="$2"
            shift 2
            ;;
        --rpm)
            RPM="$2"
            shift 2
            ;;
        --timeout-ms)
            TIMEOUT_MS="$2"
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

if [ "$BITRATE" != "500000" ] && [ "$BITRATE" != "1000000" ]; then
    echo "invalid bitrate: $BITRATE" >&2
    exit 2
fi

if [ -n "$CALIBRATION_JSON" ] && [ ! -f "$CALIBRATION_JSON" ]; then
    echo "ERROR: calibration JSON is missing: $CALIBRATION_JSON" >&2
    exit 2
fi

mkdir -p "$LOG_DIR"
STAMP=$(date +%Y%m%d_%H%M%S)
LOG_FILE="$LOG_DIR/rtpa_mks_can_smoke_$STAMP.log"

exec > >(tee -a "$LOG_FILE") 2>&1

echo "RK3588 RTPA MKS CAN smoke test"
echo "time=$(date -Iseconds)"
echo "cli=$CLI"
echo "bitrate=$BITRATE"
echo "move_test=$MOVE_TEST"
echo "calibration_json=$CALIBRATION_JSON"
if [ -n "$CALIBRATION_JSON" ]; then
    echo "calibration_json_loaded=1"
else
    echo "calibration_json_loaded=0"
fi
echo "log=$LOG_FILE"

if [ "$(id -u)" != "0" ]; then
    echo "ERROR: run as root; rtpa_stepper_cli maps /dev/mem" >&2
    exit 1
fi

if [ ! -x "$CLI" ]; then
    echo "ERROR: CLI is missing or not executable: $CLI" >&2
    exit 1
fi

run_cmd() {
    echo
    echo "+ $*"
    "$@"
}

cli_cmd() {
    if [ -n "$CALIBRATION_JSON" ]; then
        "$CLI" --calibration-json "$CALIBRATION_JSON" --bitrate "$BITRATE" "$@"
    else
        "$CLI" --bitrate "$BITRATE" "$@"
    fi
}

run_status() {
    local label="$1"
    echo
    echo "### status: $label"
    run_cmd cli_cmd status --json
}

run_status "initial"
sleep 1
run_status "after_1s"

run_cmd cli_cmd clear-error
run_cmd cli_cmd read-pos turntable
run_cmd cli_cmd read-pos linear
run_status "after_read_pos"

if [ "$MOVE_TEST" -eq 1 ]; then
    echo
    echo "### tiny motion tests enabled"
    run_cmd cli_cmd enable turntable
    run_cmd cli_cmd set-zero turntable
    run_cmd cli_cmd move-rel turntable --mdeg "$TURNTABLE_MDEG" --rpm "$RPM" --timeout-ms "$TIMEOUT_MS"
    run_cmd cli_cmd move-abs turntable --mdeg 0 --rpm "$RPM" --timeout-ms "$TIMEOUT_MS"
    run_cmd cli_cmd stop turntable

    run_cmd cli_cmd enable linear
    run_cmd cli_cmd set-zero linear
    run_cmd cli_cmd move-rel linear --um "$LINEAR_UM" --rpm "$RPM" --timeout-ms "$TIMEOUT_MS"
    run_cmd cli_cmd move-abs linear --um 0 --rpm "$RPM" --timeout-ms "$TIMEOUT_MS"
    run_cmd cli_cmd stop linear
    run_status "after_move_test"
else
    echo
    echo "No motion test requested. Re-run with --move-test after wiring, node IDs, and CAN capture are verified."
fi

echo
echo "Smoke test completed. Review can_error_count, last_result, heartbeat, and captured CAN frames."
echo "Analyze this log with: $SCRIPT_DIR/rtpa_mks_can_analyze_log.py $LOG_FILE"
