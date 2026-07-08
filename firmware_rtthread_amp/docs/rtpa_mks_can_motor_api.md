# RK3588 RTPA MKS CAN Motor API

This note documents the RK3588 AMP motor-control path for LubanCat 5. Linux sends commands through RTPA shared memory, RT-Thread consumes them on the A55 AMP core, and RT-Thread drives MKS SERVO42D/57D closed-loop stepper motors over CAN1.

## Hardware Mapping

| Function | Motor | MKS CAN node | LubanCat 5 40pin | RK3588 pin |
| --- | --- | ---: | --- | --- |
| CAN1 RX | bus | all | pin 38 | GPIO4_B2 / CAN1_RX_M1 |
| CAN1 TX | bus | all | pin 40 | GPIO4_B3 / CAN1_TX_M1 |
| GND | bus | all | pin 39 preferred | GND |
| Debug UART RX/TX | RT console | none | unchanged | uart3 |

The CAN bus is shared by both closed-loop motors. The turntable uses MKS SERVO42D CAN as motor 0 / node 1. The linear rail uses MKS SERVO57D CAN as motor 1 / node 2.

Keep CAN1 away from I2S1_M0 on GPIO4_B2/GPIO4_B3. The debug UART stays on uart3 and must not be moved onto the CAN pins.

## Bitrate Policy

Default bitrate is 500 kbit/s. Keep production and first bring-up at 500 kbit/s unless a measured bus-load or response-latency problem requires 1 Mbit/s. 1 Mbit/s is supported as a per-command option for lower command/status latency after the wiring is proven stable.

Raising CAN from 500 kbit/s to 1 Mbit/s does not improve angle or linear positioning precision. Precision is set by encoder resolution, motor driver control, homing repeatability, backlash, rigidity, screw lead, and calibration. Use 1 Mbit/s only when bus load or response latency requires it.

All Linux RTPA commands carry the selected bitrate to RT-Thread, including enable, disable, stop, set-zero, read-position, home, and move. This keeps optional 1 Mbit/s tests internally consistent instead of mixing 1 Mbit/s moves with 500 kbit/s utility commands.

## Safety Semantics

These strings are intentionally kept as ASCII review anchors for static checks and field acceptance:

- `in_position requires last_result=OK and position error within tolerance`; it does not merely mean the axis is not moving.
- `CLEAR_ERROR clears software diagnostics only`; it does not stop motion, disable an axis, or mark an axis in position. Use `stop all` or `disable` first when recovering to a safe state.
- `Three consecutive MKS READ_POS feedback failures` trip the RT feedback watchdog and send `EMERGENCY_STOP 0xF7`.
- `home_current_ma is limited to 3000 mA`; larger homing-current requests are rejected instead of being truncated into the CAN payload.
- If `can_error_count` increments, `do not raise bitrate to hide the issue`; inspect wiring, termination, node ID, motor bitrate, ground, and CAN capture evidence first.
- `stop all result is aggregated as a valid enum`; per-axis details remain in the motor status fields.

## Resolution Estimate

The implementation uses the MKS 16384-count encoder model.

| Axis | Mapping | Theoretical command quantum |
| --- | --- | --- |
| Turntable | STM32-compatible 200 pulse/degree semantics, mapped as 4096 counts/degree | about 0.000244 degree/count |
| Linear rail | 10 mm/rev model, 16384 counts/rev | about 0.000610 mm/count |

Real accuracy will be lower than the theoretical command quantum. For reliable high precision, add repeatable homing, measure backlash, tune motor current/speed/accel in the MKS driver, and calibrate counts per degree or counts per millimeter with a dial indicator or encoder reference.

Use `rtpa_calibration_report.py` to turn measured samples into a team review report:

```csv
axis,command,expected,measured
turntable,move_abs_mdeg,1000,0.998
linear,move_abs_um,1000,0.997
```

For `turntable`, `expected` is the commanded millidegree value and `measured` is the measured degree value. For `linear`, `expected` is the commanded micrometer value and `measured` is the measured millimeter value.

```sh
./rtpa_calibration_report.py testdata/rtpa_calibration_sample.csv
./rtpa_calibration_report.py --json testdata/rtpa_calibration_sample.csv
```

The report includes max absolute error, mean absolute error, repeatability, and a first-pass scale factor. Verify any scale factor with a fresh measurement run before using it in production.

The JSON output also carries integer ppm fields that can be loaded directly by
the Linux control layer:

```json
{
  "calibration": {
    "turntable_scale_ppm": 1001335,
    "linear_scale_ppm": 1000667
  }
}
```

Save this as `calibration_report.json` beside the acceptance evidence. The
Linux API applies `scale_ppm` to `mdeg` and `um` commands before writing the
existing RT shared-memory ABI. Raw count commands are not modified.

## Linux CLI

Build:

```sh
make -C bsp/rockchip/rk3588-64/tools
```

On the board, run as root because the first implementation maps `/dev/mem`.

```sh
./rtpa_stepper_cli status
./rtpa_stepper_cli status --json
./rtpa_stepper_cli --calibration-json calibration_report.json status --json

./rtpa_stepper_cli move-rel turntable --mdeg 90000 --rpm 120 --timeout-ms 30000
./rtpa_stepper_cli --calibration-json calibration_report.json move-rel turntable --mdeg 90000 --rpm 120 --timeout-ms 30000
./rtpa_stepper_cli move-abs turntable --mdeg 0 --rpm 80

./rtpa_stepper_cli move-rel linear --um 1000 --rpm 120
./rtpa_stepper_cli move-abs linear --um 0 --rpm 80

./rtpa_stepper_cli home turntable --current-ma 800 --offset-counts 0 --timeout-ms 30000
./rtpa_stepper_cli set-zero turntable
./rtpa_stepper_cli read-pos linear

./rtpa_stepper_cli stop all
./rtpa_stepper_cli clear-error
```

For first power-on, run the no-motion smoke test before moving either axis:

```sh
sudo ./rtpa_mks_can_smoke_test.sh
```

Before smoke or motion tests, run the no-motion board preflight:

```sh
sudo ./rtpa_board_preflight.sh
sudo ./rtpa_board_preflight.sh --skip-daemon
sudo ./rtpa_board_preflight.sh --check-can-monitor --can-iface can0
```

The preflight reads RTPA status JSON twice, verifies heartbeat growth, MKS node
IDs, CAN transport, selected bitrate, `can_error_count`, `last_result`,
`last_error`, and the Linux motor daemon service/socket. Use `--skip-daemon`
only during early low-level bring-up before installing the daemon. Use
`--check-can-monitor` only when an external USB-CAN monitor such as `can0` is
connected.

Recommended team evidence collection entry point:

```sh
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --preflight
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-csv calibration_samples.csv
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-json calibration_report.json
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-csv calibration_samples.csv --hardware-record hardware_acceptance_record.md
```

The collector creates a timestamped evidence directory with optional `preflight_report.txt`, a smoke log, smoke analysis report, candump log, CAN capture report, JSON capture report, `acceptance_report.txt`, `acceptance_report.json`, and `manifest.txt`. Use `--preflight` to include the no-motion board preflight in the same acceptance bundle. Use `--hardware-record` after filling the hardware acceptance record so the evidence directory contains `hardware_acceptance_record.md` and the final report runs with `--require-hardware-record`. It prints `result=PASS` only when the preflight, smoke analysis, CAN capture analysis, and final acceptance summary all pass. Use `--dry-run` on a PC/WSL machine to verify the evidence pipeline with fixture logs.

Use the final acceptance report as the team sign-off entry point:

```sh
./rtpa_mks_can_acceptance_report.py evidence/rtpa_mks_can_YYYYMMDD_HHMMSS
./rtpa_mks_can_acceptance_report.py --json evidence/rtpa_mks_can_YYYYMMDD_HHMMSS
./rtpa_mks_can_acceptance_report.py --require-calibration --require-hardware-record evidence/rtpa_mks_can_YYYYMMDD_HHMMSS
```

For `move_test=1`, the acceptance report requires node `1/2`, zero CAN error frames, decoded `READ_POS` coverage for both nodes, `MOVE_REL`, `MOVE_ABS`, and `EMERGENCY_STOP` evidence.

For precision sign-off, pass measured samples with `--calibration-csv`. The collector then stores `calibration_samples.csv`, `calibration_report.txt`, and `calibration_report.json`; the final acceptance summary is run with `--require-calibration` and fails unless both `turntable` and `linear` axes have calibration evidence. Without this CSV, the evidence proves communication and motion only; it does not prove delivered mechanical precision.

For the calibrated retest, pass the generated JSON back into the evidence
collector with `--calibration-json calibration_report.json`. The collector
copies that file into the evidence directory as `calibration_loaded.json`,
passes it to `rtpa_mks_can_smoke_test.sh`, and records
`calibration_json_loaded=1` in `manifest.txt`. This is the proof that the
Linux command path loaded the same calibration JSON during the post-calibration
motion run.

For final team sign-off, fill `rtpa_mks_can_hardware_acceptance_record_zh.md`, set the `MACHINE_READABLE_SIGNOFF` block to PASS/YES/0 values after real evidence is attached, then pass it with `--hardware-record`. The final acceptance report fails with `--require-hardware-record` unless `MUST_FIX_CLEARED=YES`, `ADVERSARIAL_REVIEWER_SIGNED=YES`, `FINAL_DELIVERY_DECISION=PASS`, stop-all evidence, calibration evidence, and CAN error counters are all signed off.

For precision sign-off, the same hardware record must also set
`CALIBRATION_JSON_LOADED=PASS` and `CALIBRATION_RETEST_AFTER_JSON=PASS`.
This proves the Linux control path loaded `calibration_report.json` and that a
fresh measurement run was recorded after loading it. Calibration reports alone
are not enough for final precision acceptance.

`--can-iface` is the external CAN monitor interface, usually an external USB-CAN adapter such as `can0`. It is not the RT-Thread-owned `rk_can1` controller that drives the motors.

The smoke test saves a log under `smoke_logs/`. Analyze it before motion tests:

```sh
./rtpa_mks_can_analyze_log.py smoke_logs/rtpa_mks_can_smoke_YYYYMMDD_HHMMSS.log
```

The analyzer fails the log if heartbeat does not advance, node IDs do not match `1/2`, transport is not CAN value `1`, `last_result` or `last_error` is non-zero, or any motor reports a non-zero `can_error_count`. For motion acceptance, run it with `--require-motion`; both motor `move_count` values must increase and final status must be settled.

Capture and review CAN frames before trusting the MKS command path. Run this on an external CAN monitor host/interface, not on the RT-Thread-owned `rk_can1` controller:

```sh
candump can0 -L > can1_mks_bringup.log
./rtpa_can_capture_report.py can1_mks_bringup.log
./rtpa_can_capture_report.py --require-motion can1_mks_bringup.log
./rtpa_can_capture_report.py --json can1_mks_bringup.log
```

The capture report checks node IDs `1/2`, common MKS commands (`0x31`, `0xF3`, `0xF4`, `0xF5`, `0xF7`, `0x91`, `0x92`), per-frame checksum, decoded `READ_POS` coverage for both nodes, and CAN error frames. Use `--require-motion` for the motion acceptance run so missing `MOVE_REL`, `MOVE_ABS`, or `EMERGENCY_STOP` frames fail instead of being treated as a warning. `result=PASS` is required before motion acceptance.

`READ_POS` frames are treated as `cmd + signed 48-bit position + checksum`. The last byte is the checksum, not a motor status byte. The shared-memory `mks_status` field is therefore reserved and must not be used as a delivered MKS state until the exact SERVO42D/SERVO57D firmware protocol is confirmed.

After wiring, node IDs, and CAN capture are verified, enable tiny motion tests explicitly:

```sh
sudo ./rtpa_mks_can_smoke_test.sh --move-test
```

Use 1 Mbit/s only when the whole bus is configured for it:

```sh
./rtpa_stepper_cli --bitrate 1000000 move-rel turntable --mdeg 1000 --rpm 60
```

## C API

The tools build both `librtpa_motor.a` and `librtpa_motor.so`.

```c
#include "rtpa_motor.h"

int main(void)
{
    struct rtpa_motor_context *ctx = NULL;

    if (rtpa_motor_open(&ctx, NULL) != 0) {
        return 1;
    }

    rtpa_motor_set_can_bitrate(ctx, 500000);
    rtpa_motor_load_calibration_json(ctx, "calibration_report.json");
    rtpa_motor_enable(ctx, RTPA_STEPPER_MOTOR_TURNTABLE);
    rtpa_motor_move_rel_angle_mdeg(ctx, RTPA_STEPPER_MOTOR_TURNTABLE,
                                   90000, 120, 30000);
    rtpa_motor_move_rel_linear_um(ctx, RTPA_STEPPER_MOTOR_LINEAR,
                                  1000, 120, 30000);
    rtpa_motor_close(ctx);
    return 0;
}
```

Important calls:

| Call | Purpose |
| --- | --- |
| `rtpa_motor_open` / `rtpa_motor_close` | Map/unmap RTPA shared memory |
| `rtpa_motor_set_can_bitrate` | Select 500 kbit/s or 1 Mbit/s for later commands in this process |
| `rtpa_motor_set_calibration` | Apply explicit integer ppm calibration factors |
| `rtpa_motor_load_calibration_json` | Load `rtpa_calibration_report.py --json` output before precision moves |
| `rtpa_motor_move_rel_angle_mdeg` | Turntable relative move in millidegrees |
| `rtpa_motor_move_abs_angle_mdeg` | Turntable absolute move in millidegrees after zero is valid |
| `rtpa_motor_move_rel_linear_um` | Linear relative move in micrometers |
| `rtpa_motor_move_abs_linear_um` | Linear absolute move in micrometers after zero is valid |
| `rtpa_motor_home` | Start homing |
| `rtpa_motor_set_zero` | Set current position to zero |
| `rtpa_motor_read_pos` | Ask RT-Thread to refresh position from MKS driver |
| `rtpa_motor_stop` | Emergency stop one motor or all motors |
| `rtpa_motor_get_status` | Read heartbeat, position, result, and CAN error counters |
| `rtpa_gimbal_get_status` | Read pan/tilt target, actual angle, faults, and recovery counters |
| `rtpa_gimbal_move_abs_mdeg` / `rtpa_gimbal_move_rel_mdeg` | Move one gimbal axis in millidegrees |
| `rtpa_gimbal_stop` | Stop one gimbal axis |
| `rtpa_gimbal_read_angle` | Ask RT-Thread to refresh FSUS multi-turn angle |
| `rtpa_gimbal_clear_error` | Clear one gimbal axis error |

## Python API

`rtpa_motor.py` is a thin Python wrapper around `librtpa_motor.so`. Keep both files in the same directory, or pass an explicit library path. Run as root on the board because the C API maps `/dev/mem`.

No-motion status check:

```python
from rtpa_motor import RtpaMotor

with RtpaMotor(bitrate=500000) as motor:
    print(motor.status())
    print(motor.gimbal_status())
```

Small explicit motion example:

```python
from rtpa_motor import LINEAR, TURNTABLE, RtpaMotor

with RtpaMotor(bitrate=500000) as motor:
    motor.load_calibration_json("calibration_report.json")
    motor.clear_error()
    motor.read_pos(TURNTABLE)
    motor.read_pos(LINEAR)
    print(motor.status())

    motor.enable(TURNTABLE)
    motor.set_zero(TURNTABLE)
    motor.move_rel_turntable_mdeg(1000, rpm=60, timeout_ms=10000)
    motor.stop(TURNTABLE)

    motor.enable(LINEAR)
    motor.set_zero(LINEAR)
    motor.move_rel_linear_um(1000, rpm=60, timeout_ms=10000)
    motor.stop(LINEAR)

    motor.gimbal_read_angle(0)
    print(motor.gimbal_status())
    motor.gimbal_move_abs_mdeg(0, 90000, velocity_dps=120, timeout_ms=10000)
    motor.gimbal_move_abs_mdeg(1, 15000, velocity_dps=90, timeout_ms=10000)
```

The full example is `rtpa_motor_python_example.py`. Its default mode only reads status and positions; `--move-test` is required before it moves either axis.

For calibrated moves from Python, call either:

```python
motor.set_calibration(turntable_scale_ppm=1001335, linear_scale_ppm=1000667)
motor.load_calibration_json("calibration_report.json")
```

Both paths call the same C API underneath. `load_calibration_json` accepts the
full JSON generated by `rtpa_calibration_report.py --json`.

## Daemon Calibration

The recommended Qt/Linux deployment uses `rtpa_motor_daemon`. To apply measured
calibration to every socket command, start it with:

```sh
sudo ./rtpa_motor_daemon --calibration-json calibration_report.json
```

For systemd, set this in `/etc/default/rtpa-motor-daemon`:

```text
RTPA_MOTOR_DAEMON_CALIBRATION_JSON="/opt/rtpa/calibration_report.json"
```

The daemon reads `RTPA_MOTOR_DAEMON_CALIBRATION_JSON` when it is non-empty.
Qt/Python clients keep sending normal commands such as
`move-rel-turntable 1000 60 10000`; the daemon applies calibration before the
command reaches RT-Thread.

The C++/Qt sample also accepts:

```sh
sudo ./rtpa_motor_cpp_example --calibration-json calibration_report.json
sudo ./rtpa_motor_cpp_example --calibration-json calibration_report.json --move-test
```

## Validation Checklist

1. Confirm both MKS motors are configured for the same CAN bitrate as Linux/RT-Thread.
2. Confirm node IDs: SERVO42D turntable is 1, SERVO57D linear rail is 2.
3. Confirm CANH/CANL polarity, common ground, and 120-ohm termination at the bus ends.
4. Start with 500 kbit/s and short wires.
5. Run `status --json` and check heartbeat changes, `node_id`, `can_bitrate`, and `can_error_count`.
6. Test `enable`, `read-pos`, `set-zero`, a tiny relative move, then emergency `stop`.
7. Only try `--bitrate 1000000` after 500 kbit/s is stable and there is a real latency or bus-load reason.

## Known Hardware Review Items

- Verify the MKS CAN frame format against the exact SERVO42D/SERVO57D firmware revision. The code uses the common MKS command IDs, but hardware validation or a bus capture is required before declaring protocol final.
- If a motor does not answer, do not increase bitrate first. Check node ID, bitrate, termination, and CAN transceiver wiring.
- High precision needs calibration. Do not rely only on theoretical encoder counts.

For the full hardware acceptance record, use `rtpa_mks_can_bringup_checklist.md`.
