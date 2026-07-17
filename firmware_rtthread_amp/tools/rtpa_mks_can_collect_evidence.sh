#!/usr/bin/env bash
set -u

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
OUT_ROOT="$SCRIPT_DIR/evidence"
BITRATE=500000
MOVE_TEST=0
PREFLIGHT=0
DRY_RUN=0
SKIP_DAEMON=0
CAN_MONITOR_IFACE=can0
CAPTURE_SECONDS=20
CALIBRATION_CSV=""
CALIBRATION_JSON=""
HARDWARE_RECORD=""

usage() {
    cat <<EOF
usage: $0 [options]

Options:
  --out-dir <path>          Evidence output root, default ./evidence
  --bitrate <500000|1000000>
  --can-iface <name>        External CAN monitor interface, default can0
  --capture-seconds <sec>   Extra candump capture window, default 20
  --preflight               Run no-motion board preflight and store preflight_report.txt
  --skip-daemon             Skip local motor daemon preflight check before daemon installation
  --move-test               Enable tiny motion inside smoke test
  --calibration-csv <path>  Include measured calibration CSV in final acceptance
  --calibration-json <path> Load calibration JSON into the smoke/motion command path
  --hardware-record <path>  Include filled hardware_acceptance_record.md and require sign-off
  --dry-run                 Use fixture logs; no root, /dev/mem, or CAN access
  -h, --help                Show this help

Default mode is no-motion. Motion requires --move-test.
The CAN interface is for an external monitor, not the RT-owned rk_can1 device.
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --out-dir)
            OUT_ROOT="$2"
            shift 2
            ;;
        --bitrate)
            BITRATE="$2"
            shift 2
            ;;
        --can-iface)
            CAN_MONITOR_IFACE="$2"
            shift 2
            ;;
        --capture-seconds)
            CAPTURE_SECONDS="$2"
            shift 2
            ;;
        --move-test)
            MOVE_TEST=1
            shift
            ;;
        --preflight)
            PREFLIGHT=1
            shift
            ;;
        --skip-daemon)
            SKIP_DAEMON=1
            shift
            ;;
        --calibration-csv)
            CALIBRATION_CSV="$2"
            shift 2
            ;;
        --calibration-json)
            CALIBRATION_JSON="$2"
            shift 2
            ;;
        --hardware-record)
            HARDWARE_RECORD="$2"
            shift 2
            ;;
        --dry-run)
            DRY_RUN=1
            shift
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

STAMP=$(date +%Y%m%d_%H%M%S)
RUN_DIR="$OUT_ROOT/rtpa_mks_can_$STAMP"
SMOKE_DIR="$RUN_DIR/smoke_logs"
CAN_LOG="$RUN_DIR/can1_mks_bringup.log"
MANIFEST="$RUN_DIR/manifest.txt"
CAPTURE_PID=""
SMOKE_LOG=""
CALIBRATION_JSON_RUN=""

mkdir -p "$SMOKE_DIR"

if [ -n "$CALIBRATION_JSON" ]; then
    if [ ! -f "$CALIBRATION_JSON" ]; then
        echo "ERROR: calibration JSON is missing: $CALIBRATION_JSON" >&2
        exit 1
    fi
    CALIBRATION_JSON_RUN="$RUN_DIR/calibration_loaded.json"
    cp "$CALIBRATION_JSON" "$CALIBRATION_JSON_RUN"
fi

cleanup() {
    if [ -n "$CAPTURE_PID" ]; then
        kill "$CAPTURE_PID" >/dev/null 2>&1 || true
        wait "$CAPTURE_PID" >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT INT TERM

write_manifest() {
    {
        echo "result=$1"
        echo "time=$(date -Iseconds)"
        echo "run_dir=$RUN_DIR"
        echo "bitrate=$BITRATE"
        echo "can_monitor_iface=$CAN_MONITOR_IFACE"
        echo "move_test=$MOVE_TEST"
        echo "preflight=$PREFLIGHT"
        echo "skip_daemon=$SKIP_DAEMON"
        echo "dry_run=$DRY_RUN"
        echo "preflight_report=$RUN_DIR/preflight_report.txt"
        if [ "$PREFLIGHT" -eq 1 ]; then
            echo "daemon_report=$RUN_DIR/daemon_report.txt"
        fi
        echo "smoke_log=$SMOKE_LOG"
        echo "smoke_report=$RUN_DIR/smoke_report.txt"
        echo "can_log=$CAN_LOG"
        echo "can_report=$RUN_DIR/can_report.txt"
        echo "can_report_json=$RUN_DIR/can_report.json"
        echo "acceptance_report=$RUN_DIR/acceptance_report.txt"
        echo "acceptance_report_json=$RUN_DIR/acceptance_report.json"
        echo "calibration_csv=$CALIBRATION_CSV"
        echo "calibration_report=$RUN_DIR/calibration_report.txt"
        echo "calibration_report_json=$RUN_DIR/calibration_report.json"
        echo "calibration_json=$CALIBRATION_JSON_RUN"
        if [ -n "$CALIBRATION_JSON_RUN" ]; then
            echo "calibration_json_loaded=1"
        else
            echo "calibration_json_loaded=0"
        fi
        echo "hardware_record=$RUN_DIR/hardware_acceptance_record.md"
    } > "$MANIFEST"
}

run_dry() {
    if [ "$PREFLIGHT" -eq 1 ]; then
        cat > "$RUN_DIR/preflight_report.txt" <<'EOF'
rtpa_board_preflight
No motion will be performed.
PASS: running as root
PASS: CLI executable exists: rtpa_stepper_cli
PASS: motor daemon service is active: rtpa-motor-daemon.service
PASS: motor daemon socket exists: /run/rtpa-motor.sock
PASS: rtpa_motor_daemon_client.py status
PASS: heartbeat/node_id/transport/can_error_count/last_result/last_error checks
result=PASS
EOF
        cp "$RUN_DIR/preflight_report.txt" "$RUN_DIR/daemon_report.txt"
    fi

    if [ "$MOVE_TEST" -eq 1 ]; then
        SMOKE_LOG="$SMOKE_DIR/rtpa_mks_can_smoke_motion_good.log"
        cat > "$SMOKE_LOG" <<'EOF'
move_test=1
{"heartbeat":400,"last_result":0,"last_error":0,"motors":[{"motor":0,"transport":1,"node_id":1,"can_bitrate":500000,"is_moving":0,"in_position":1,"zero_valid":1,"last_result":0,"last_error":0,"can_error_count":0,"move_count":0},{"motor":1,"transport":1,"node_id":2,"can_bitrate":500000,"is_moving":0,"in_position":1,"zero_valid":1,"last_result":0,"last_error":0,"can_error_count":0,"move_count":0}]}
{"heartbeat":401,"last_result":0,"last_error":0,"motors":[{"motor":0,"transport":1,"node_id":1,"can_bitrate":500000,"is_moving":0,"in_position":1,"zero_valid":1,"last_result":0,"last_error":0,"can_error_count":0,"move_count":2},{"motor":1,"transport":1,"node_id":2,"can_bitrate":500000,"is_moving":0,"in_position":1,"zero_valid":1,"last_result":0,"last_error":0,"can_error_count":0,"move_count":2}]}
EOF
    else
        SMOKE_LOG="$SMOKE_DIR/rtpa_mks_can_smoke_dry_run.log"
        cp "$SCRIPT_DIR/testdata/rtpa_mks_can_smoke_good.txt" "$SMOKE_LOG"
    fi
    if [ -n "$CALIBRATION_JSON_RUN" ]; then
        {
            echo "calibration_json=$CALIBRATION_JSON_RUN"
            echo "calibration_json_loaded=1"
        } >> "$SMOKE_LOG"
    fi
    cp "$SCRIPT_DIR/testdata/rtpa_can_capture_good.txt" "$CAN_LOG"

    SMOKE_REPORT_ARGS=()
    if [ "$MOVE_TEST" -eq 1 ]; then
        SMOKE_REPORT_ARGS+=(--require-motion)
    fi

    "$SCRIPT_DIR/rtpa_mks_can_analyze_log.py" "${SMOKE_REPORT_ARGS[@]}" "$SMOKE_LOG" > "$RUN_DIR/smoke_report.txt"
    CAN_REPORT_ARGS=()
    if [ "$MOVE_TEST" -eq 1 ]; then
        CAN_REPORT_ARGS+=(--require-motion)
    fi

    "$SCRIPT_DIR/rtpa_can_capture_report.py" "${CAN_REPORT_ARGS[@]}" "$CAN_LOG" > "$RUN_DIR/can_report.txt"
    "$SCRIPT_DIR/rtpa_can_capture_report.py" --json "${CAN_REPORT_ARGS[@]}" "$CAN_LOG" > "$RUN_DIR/can_report.json"
}

generate_acceptance_report() {
    ACCEPTANCE_ARGS=()
    if [ -n "$CALIBRATION_CSV" ]; then
        ACCEPTANCE_ARGS+=(--require-calibration)
    fi
    if [ -n "$HARDWARE_RECORD" ]; then
        ACCEPTANCE_ARGS+=(--require-hardware-record)
    fi

    "$SCRIPT_DIR/rtpa_mks_can_acceptance_report.py" "${ACCEPTANCE_ARGS[@]}" "$RUN_DIR" > "$RUN_DIR/acceptance_report.txt" || true
    "$SCRIPT_DIR/rtpa_mks_can_acceptance_report.py" --json "${ACCEPTANCE_ARGS[@]}" "$RUN_DIR" > "$RUN_DIR/acceptance_report.json" || true
}

generate_calibration_report() {
    if [ -z "$CALIBRATION_CSV" ]; then
        return 0
    fi
    if [ ! -f "$CALIBRATION_CSV" ]; then
        echo "ERROR: calibration CSV is missing: $CALIBRATION_CSV" >&2
        return 1
    fi

    cp "$CALIBRATION_CSV" "$RUN_DIR/calibration_samples.csv"
    "$SCRIPT_DIR/rtpa_calibration_report.py" "$CALIBRATION_CSV" > "$RUN_DIR/calibration_report.txt"
    "$SCRIPT_DIR/rtpa_calibration_report.py" --json "$CALIBRATION_CSV" > "$RUN_DIR/calibration_report.json"
}

copy_hardware_record() {
    if [ -z "$HARDWARE_RECORD" ]; then
        return 0
    fi
    if [ ! -f "$HARDWARE_RECORD" ]; then
        echo "ERROR: hardware acceptance record is missing: $HARDWARE_RECORD" >&2
        return 1
    fi

    cp "$HARDWARE_RECORD" "$RUN_DIR/hardware_acceptance_record.md"
}

run_real() {
    if [ "$(id -u)" != "0" ]; then
        echo "ERROR: run as root; smoke test maps /dev/mem and candump needs CAN access" >&2
        exit 1
    fi
    if ! command -v candump >/dev/null 2>&1; then
        echo "ERROR: candump is missing; install can-utils" >&2
        exit 1
    fi

    if [ "$PREFLIGHT" -eq 1 ]; then
        PREFLIGHT_ARGS=(--bitrate "$BITRATE")
        if [ "$SKIP_DAEMON" -eq 1 ]; then
            PREFLIGHT_ARGS+=(--skip-daemon)
        fi
        if ! "$SCRIPT_DIR/rtpa_board_preflight.sh" "${PREFLIGHT_ARGS[@]}" > "$RUN_DIR/preflight_report.txt" 2>&1; then
            echo "ERROR: board preflight failed; see $RUN_DIR/preflight_report.txt" >&2
            write_manifest "FAIL"
            generate_acceptance_report
            exit 1
        fi
        {
            grep -E 'motor daemon|daemon_|daemon socket|rtpa_motor_daemon_client\.py status|SKIP: motor daemon' "$RUN_DIR/preflight_report.txt" || true
        } > "$RUN_DIR/daemon_report.txt"
    fi

    candump "$CAN_MONITOR_IFACE" -L > "$CAN_LOG" 2>&1 &
    CAPTURE_PID="$!"
    sleep 1

    SMOKE_ARGS=(--log-dir "$SMOKE_DIR" --bitrate "$BITRATE")
    if [ "$MOVE_TEST" -eq 1 ]; then
        SMOKE_ARGS+=(--move-test)
    fi
    if [ -n "$CALIBRATION_JSON_RUN" ]; then
        SMOKE_ARGS+=(--calibration-json "$CALIBRATION_JSON_RUN")
    fi
    "$SCRIPT_DIR/rtpa_mks_can_smoke_test.sh" "${SMOKE_ARGS[@]}"

    sleep "$CAPTURE_SECONDS"
    cleanup
    CAPTURE_PID=""

    SMOKE_LOG=$(ls -t "$SMOKE_DIR"/rtpa_mks_can_smoke_*.log | head -n 1)
    SMOKE_REPORT_ARGS=()
    if [ "$MOVE_TEST" -eq 1 ]; then
        SMOKE_REPORT_ARGS+=(--require-motion)
    fi

    "$SCRIPT_DIR/rtpa_mks_can_analyze_log.py" "${SMOKE_REPORT_ARGS[@]}" "$SMOKE_LOG" > "$RUN_DIR/smoke_report.txt"
    CAN_REPORT_ARGS=()
    if [ "$MOVE_TEST" -eq 1 ]; then
        CAN_REPORT_ARGS+=(--require-motion)
    fi

    "$SCRIPT_DIR/rtpa_can_capture_report.py" "${CAN_REPORT_ARGS[@]}" "$CAN_LOG" > "$RUN_DIR/can_report.txt"
    "$SCRIPT_DIR/rtpa_can_capture_report.py" --json "${CAN_REPORT_ARGS[@]}" "$CAN_LOG" > "$RUN_DIR/can_report.json"
}

echo "RK3588 RTPA MKS CAN evidence collection"
echo "run_dir=$RUN_DIR"
echo "move_test=$MOVE_TEST"
echo "dry_run=$DRY_RUN"

if [ "$DRY_RUN" -eq 1 ]; then
    run_dry
else
    run_real
fi

if ! generate_calibration_report; then
    write_manifest "FAIL"
    generate_acceptance_report
    echo "Evidence collection result=FAIL"
    exit 1
fi

if ! copy_hardware_record; then
    write_manifest "FAIL"
    generate_acceptance_report
    echo "Evidence collection result=FAIL"
    exit 1
fi

SMOKE_RESULT=$(grep -E '^result=' "$RUN_DIR/smoke_report.txt" | tail -n 1 || true)
CAN_RESULT=$(grep -E '^result=' "$RUN_DIR/can_report.txt" | tail -n 1 || true)

echo "$SMOKE_RESULT"
echo "$CAN_RESULT"

if [ "$SMOKE_RESULT" = "result=PASS" ] && [ "$CAN_RESULT" = "result=PASS" ]; then
    write_manifest "PASS"
    generate_acceptance_report
    ACCEPTANCE_RESULT=$(grep -E '^result=' "$RUN_DIR/acceptance_report.txt" | tail -n 1 || true)
    echo "$ACCEPTANCE_RESULT"
    if [ "$ACCEPTANCE_RESULT" != "result=PASS" ]; then
        write_manifest "FAIL"
        generate_acceptance_report
        echo "Evidence collection result=FAIL"
        exit 1
    fi
    echo "Evidence collection result=PASS"
    exit 0
fi

write_manifest "FAIL"
generate_acceptance_report
write_manifest "FAIL"
echo "Evidence collection result=FAIL"
exit 1
