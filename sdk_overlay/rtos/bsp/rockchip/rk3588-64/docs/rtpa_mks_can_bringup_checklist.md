# RK3588 RTPA MKS CAN Bring-up Checklist

This checklist is the hardware-side acceptance record for the LubanCat 5 RK3588 AMP MKS CAN motor path. Use it after flashing an image that contains the matching RT-Thread firmware and Linux tools.

## Team Roles

| Role | Responsibility |
| --- | --- |
| Integration owner | Confirms image, board DTS, RT firmware, and Linux tool versions |
| RT-Thread engineer | Confirms RT boot, CAN1 device registration, and MKS command handling |
| Linux/Qt engineer | Confirms CLI/C API behavior and documents upper-layer usage |
| Motion engineer | Confirms axis direction, zero point, speed, stop, and repeatability |
| Test engineer | Records command output, CAN capture, and motion measurements |
| Adversarial reviewer | Checks wiring, pinmux, bitrate, protocol, and unsafe assumptions |

## 0. Image and Boot Record

| Item | Expected | Result | Notes |
| --- | --- | --- | --- |
| Board | LubanCat 5, not 5IO unless image explicitly matches 5IO |  |  |
| Linux image | Ubuntu 22.04 RK3588 AMP image |  |  |
| Kernel | 6.1 |  |  |
| RT CPU | A55 CPU3 / CPU_l3 |  |  |
| RT load memory | `0x01800000 / 0x00800000` |  |  |
| RTPA shared memory | `0x07800000 / 0x00400000` |  |  |
| RT console | UART3 unchanged |  |  |
| RT boot log | `Hello RK3588 RT-Thread! CPU_ID=3` |  |  |

## 1. Wiring and Pinmux

| Item | Expected | Result | Notes |
| --- | --- | --- | --- |
| CAN1 RX | 40pin pin 38, `GPIO4_B2 / CAN1_RX_M1` |  |  |
| CAN1 TX | 40pin pin 40, `GPIO4_B3 / CAN1_TX_M1` |  |  |
| GND | 40pin pin 39 preferred |  |  |
| Debug UART | Still usable and not moved onto CAN pins |  |  |
| I2S1_M0 | Not using GPIO4_B2/GPIO4_B3 |  |  |
| CAN transceiver | Correct voltage and RXD/TXD wiring |  |  |
| CAN termination | 120 ohm at both bus ends |  |  |
| CANH/CANL | Polarity checked |  |  |

## 2. Motor Configuration

| Item | Expected | Result | Notes |
| --- | --- | --- | --- |
| Turntable motor | MKS SERVO42D CAN |  |  |
| Turntable node ID | `1` |  |  |
| Linear motor | MKS SERVO57D CAN |  |  |
| Linear node ID | `2` |  |  |
| Default bitrate | `500000` on both motors |  |  |
| Optional bitrate | `1000000` only after 500K is stable |  |  |
| Driver firmware | Exact MKS firmware revision recorded |  |  |

## 2A. Safety Semantics Gate

These items are mandatory review anchors before motion and Qt integration:

| Item | Expected | Result | Notes |
| --- | --- | --- | --- |
| `in_position` meaning | `in_position requires last_result=OK and position error within tolerance`; not merely `!moving` |  |  |
| `CLEAR_ERROR` meaning | `CLEAR_ERROR clears software diagnostics only`; it does not stop, disable, or mark an axis in position |  |  |
| Feedback watchdog | `Three consecutive MKS READ_POS feedback failures` trigger RT watchdog and `EMERGENCY_STOP 0xF7` |  |  |
| Homing current | `home_current_ma is limited to 3000 mA`; larger values are rejected |  |  |
| CAN errors | If `can_error_count` increments, `do not raise bitrate to hide the issue`; inspect wiring, termination, node ID, bitrate, ground |  |  |
| Stop-all result | `stop all result is aggregated as a valid enum`; per-axis details stay in status |  |  |

## 3. Linux Tool Checks

Run from:

```sh
cd /home/xss/RK/YeHuo/Generic_SDK/rtos/bsp/rockchip/rk3588-64/tools
```

Recommended evidence collection:

```sh
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-csv calibration_samples.csv
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-json calibration_report.json
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-csv calibration_samples.csv --hardware-record hardware_acceptance_record.md
```

The collector stores smoke logs, candump logs, analysis reports, JSON reports, optional calibration reports, optional `hardware_acceptance_record.md`, `acceptance_report.txt`, `acceptance_report.json`, and `manifest.txt` in a timestamped directory. The run is not accepted unless the manifest, smoke report, CAN report, and final acceptance summary say `result=PASS`.

Use the final acceptance report as the team sign-off entry point:

```sh
./rtpa_mks_can_acceptance_report.py evidence/rtpa_mks_can_YYYYMMDD_HHMMSS
./rtpa_mks_can_acceptance_report.py --json evidence/rtpa_mks_can_YYYYMMDD_HHMMSS
./rtpa_mks_can_acceptance_report.py --require-calibration --require-hardware-record evidence/rtpa_mks_can_YYYYMMDD_HHMMSS
```

Use `--require-hardware-record` for final team delivery. The filled hardware record must contain the `MACHINE_READABLE_SIGNOFF` block with `MUST_FIX_CLEARED=YES`, `ADVERSARIAL_REVIEWER_SIGNED=YES`, `FINAL_DELIVERY_DECISION=PASS`, stop-all evidence, calibration evidence, and zero CAN errors.

The collector's `--can-iface` option is for an external CAN monitor interface, usually an external USB-CAN adapter such as `can0`. Do not use the RT-Thread-owned `rk_can1` controller for Linux-side candump.

| Command | Expected | Result | Notes |
| --- | --- | --- | --- |
| `sudo ./rtpa_board_preflight.sh` | No-motion preflight reports `result=PASS`; heartbeat advances, node IDs are `1/2`, motor daemon service and `/run/rtpa-motor.sock` are present |  |  |
| `sudo ./rtpa_board_preflight.sh --skip-daemon` | Early no-motion preflight can run before the motor daemon is installed |  |  |
| `sudo ./rtpa_board_preflight.sh --skip-daemon` | Temporary low-level bring-up only; final Qt/Linux acceptance must not skip daemon evidence |  |  |
| `sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --preflight` | Evidence directory includes `preflight_report.txt` and `daemon_report.txt`; final acceptance summary checks preflight result |  |  |
| `sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence` | No-motion evidence directory contains smoke/CAN logs, PASS reports, and acceptance summary |  |  |
| `./rtpa_mks_can_acceptance_report.py evidence/<run_dir>` | Final team summary reports `result=PASS`; motion run requires node 1/2, `READ_POS`, `MOVE_REL`, `MOVE_ABS`, and emergency stop evidence |  |  |
| `sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-csv calibration_samples.csv` | Precision sign-off run includes `calibration_report.txt/json`; final summary requires both `turntable` and `linear` calibration evidence |  |  |
| `sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-json calibration_report.json` | Post-calibration retest loads the generated JSON into the command path; `manifest.txt` records `calibration_json_loaded=1` |  |  |
| `sudo ./rtpa_mks_can_smoke_test.sh` | No-motion smoke test records status, heartbeat, clear-error, and read-position |  |  |
| `./rtpa_mks_can_analyze_log.py smoke_logs/<log>.log` | Analyzer reports `result=PASS`, heartbeat advances, node IDs are `1/2`, CAN error counters stay 0 |  |  |
| `./rtpa_mks_can_analyze_log.py --require-motion smoke_logs/<log>.log` | Motion analyzer reports `result=PASS`, both motor `move_count` values increase, final status is settled |  |  |
| `./rtpa_stepper_cli status --json` | JSON prints heartbeat and two motors |  |  |
| `./rtpa_stepper_cli enable turntable` | Command returns 0 |  |  |
| `./rtpa_stepper_cli read-pos turntable` | Position refresh command returns 0 |  |  |
| `./rtpa_stepper_cli set-zero turntable` | Zero becomes valid |  |  |
| `./rtpa_stepper_cli move-rel turntable --mdeg 1000 --rpm 60 --timeout-ms 10000` | Small turntable move succeeds |  |  |
| `./rtpa_stepper_cli stop all` | Motion stops |  |  |
| `./rtpa_stepper_cli clear-error` | Error counters clear |  |  |

Repeat the same sequence for `linear` using `--um 1000`.

Only after wiring, node IDs, and CAN capture are correct, run:

```sh
sudo ./rtpa_mks_can_smoke_test.sh --move-test
```

## 4. CAN Bus Capture

Record a candump log while running no-motion checks and the first tiny motion. Capture from an external CAN monitor host/interface, not from the RT-Thread-owned `rk_can1` controller:

```sh
candump can0 -L > can1_mks_bringup.log
./rtpa_can_capture_report.py can1_mks_bringup.log
./rtpa_can_capture_report.py --require-motion can1_mks_bringup.log
./rtpa_can_capture_report.py --json can1_mks_bringup.log
```

| Item | Expected | Result | Notes |
| --- | --- | --- | --- |
| Bitrate | 500 kbit/s for first bring-up |  |  |
| IDs | Node 1 and node 2 frames visible |  |  |
| Move command | MKS move frames visible for both `MOVE_REL` and `MOVE_ABS` |  |  |
| Read position | MKS position response visible |  |  |
| READ_POS decode | Report shows signed 48-bit `position_counts`; final byte is checksum, not status |  |  |
| Error frames | None during idle and small moves |  |  |
| ACK/response timing | Recorded at 500K |  |  |
| Capture analyzer | `rtpa_can_capture_report.py` reports `result=PASS` |  |  |
| Motion capture analyzer | `rtpa_can_capture_report.py --require-motion` reports `result=PASS` for the motion run and sees `MOVE_REL`, `MOVE_ABS`, and `EMERGENCY_STOP` |  |  |

Do not switch to 1 Mbit/s until this section passes at 500 kbit/s.

## 5. Motion Acceptance

| Item | Expected | Result | Notes |
| --- | --- | --- | --- |
| Turntable positive direction | Matches mechanical definition |  |  |
| Turntable negative direction | Matches mechanical definition |  |  |
| Linear positive direction | Matches mechanical definition |  |  |
| Linear negative direction | Matches mechanical definition |  |  |
| Busy behavior | New move while moving is rejected |  |  |
| Stop behavior | `stop all` stops both axes quickly |  |  |
| Set-zero behavior | Absolute moves require valid zero |  |  |
| Reboot behavior | Linux/RT restart state is understood |  |  |

## 6. Precision and Calibration

The theoretical command quantum is not the delivered mechanical precision.

| Axis | Theory | First measured repeatability | Calibrated factor | Notes |
| --- | --- | --- | --- | --- |
| Turntable | `0.000244 degree/count` |  |  |  |
| Linear | `0.000610 mm/count` |  |  |  |

Record measurement method:

- Instrument:
- Fixture:
- Move distance/angle:
- Number of repeats:
- Max error:
- Mean error:
- Backlash estimate:

Record raw samples in CSV form:

```csv
axis,command,expected,measured
turntable,move_abs_mdeg,1000,0.998
linear,move_abs_um,1000,0.997
```

Generate the review report:

```sh
./rtpa_calibration_report.py calibration_samples.csv
./rtpa_calibration_report.py --json calibration_samples.csv
```

Attach the report to this checklist, or pass the same CSV to `rtpa_mks_can_collect_evidence.sh --calibration-csv calibration_samples.csv` so the final acceptance summary enforces calibration evidence. The adversarial reviewer must reject any precision claim that is based only on theoretical count resolution.

Precision sign-off must also preserve the exact `calibration_report.json` used
by the Linux control path. Required gate:

1. Run `./rtpa_calibration_report.py --json calibration_samples.csv > calibration_report.json`.
2. Verify the JSON contains `calibration.turntable_scale_ppm` and `calibration.linear_scale_ppm`.
3. Load the same JSON through `rtpa_motor_load_calibration_json`,
   `RtpaMotor.load_calibration_json`, or `rtpa_motor_daemon --calibration-json`.
4. Repeat the measurement run after loading the JSON.
5. Archive both the raw CSV and `calibration_report.json` in the evidence directory.
6. For collector-based evidence, run
   `rtpa_mks_can_collect_evidence.sh --move-test --calibration-json calibration_report.json`
   and confirm `manifest.txt` contains `calibration_json_loaded=1`.

Do not mark a high-precision result as accepted if the Linux control path did
not load the calibration JSON used by the report.

The final hardware record must set both `CALIBRATION_JSON_LOADED=PASS` and
`CALIBRATION_RETEST_AFTER_JSON=PASS`. The first value proves the Linux control
path loaded `calibration_report.json`; the second proves a fresh measurement
run was taken after that load.

## 7. Adversarial Review

| Risk | Required decision |
| --- | --- |
| MKS CAN frame format differs from implementation | Capture bus frames or compare exact firmware manual before delivery |
| CAN works at 500K but fails at 1M | Keep production at 500K; 1M does not improve positioning precision |
| Motion direction differs from UI expectation | Fix direction mapping before Qt integration |
| Mechanical repeatability is worse than theory | Calibrate and document real accuracy; do not claim theoretical precision |
| `can_error_count` increments | Stop bring-up and inspect wiring/termination/bitrate |
| Emergency stop is too slow | Treat as must-fix before any automated motion |

## Sign-off

| Role | Name | Date | Pass/Fail | Notes |
| --- | --- | --- | --- | --- |
| Integration owner |  |  |  |  |
| RT-Thread engineer |  |  |  |  |
| Linux/Qt engineer |  |  |  |  |
| Motion engineer |  |  |  |  |
| Test engineer |  |  |  |  |
| Adversarial reviewer |  |  |  |  |
