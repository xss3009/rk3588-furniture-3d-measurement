# Motion Boundary and Acceptance Procedure

## Verified Status (2026-07-12)

The board under test is `192.168.3.156`. CAN ID 2 height feedback is available; height-dependent and four-angle tests are not blocked by the earlier ID 2 condition.

- The height axis passed its full commanded `0-399 mm` range.
- Three consecutive four-angle capture rounds passed.
- A fourth round started from an arbitrary pose at height `325 mm`, Tilt `50.7`, automatically preset to the calibrated capture pose at height `375 mm`, Pan `0`, Tilt `70`, and passed.
- The four-angle capture handshake reported `ready/done=4/4`.
- `turntable_roi.json` uses a `250 mm` turntable diameter.
- The stable camera mode is RGB `640x480@15` plus Depth `640x480@30`, with xHCI automatic recovery and capture-process isolation.
- The verified AMP image SHA256 is `d069487251e4b31e38d76fb0e6c63f631316b9dd318e7f2f335208c0f5d5b6f7`.

These are functional acceptance results for the tested configuration, not proof of complete system safety. The competition report was not changed by this verification update.

## Pass Definition

A test stage passes only when every planned command succeeds without hidden motion-command retry, skip, timeout, fault, or manual reinterpretation. A logged xHCI recovery is infrastructure recovery and must not synthesize motion or capture success. Every record must include the fixed random seed, requested target, confirmed target, actual position, error, elapsed time, busy/fault state, and stop reason.

Tolerances:

- Height: +/-0.1 mm
- Turntable: +/-0.3 degree
- Pan/Tilt: +/-0.5 degree

An accepted command is not a completed command. Completion requires valid feedback inside tolerance and a stable non-moving state.

## Staged Coverage

1. Read-only: 100 consecutive heartbeat and status reads per axis.
2. Small motion: turntable +/-2 and +/-5 degrees; gimbal +/-2 and +/-5 degrees; height only after confirmed HOME.
3. Conservative window: height 50-150 mm, turntable +/-10 and +/-30 degrees, Pan +/-20 degrees, Tilt 0-15 degrees.
4. Height layers: sample verified points in 5-20, 21-80, 81-160, 161-240, 241-320, 321-380, and 381-394 mm.
5. Boundary mapping: start at maximum verified clearance, then lower height in steps no larger than 5 mm.
6. Linkage: 50-100 fixed-seed safe poses, always returning through a neutral pose where required.
7. Endurance: 500-1000 moves selected only from the verified safe pose set.

The `0-399 mm` full commanded range passed on 2026-07-12. This does not require striking mechanical stops, and it does not establish every millimeter as collision-free under every payload and gimbal pose.

## Collision Mapping

- Start at Pan=0 and Tilt=0 at the highest confirmed safe height.
- Test positive and negative Pan separately; always return to zero before changing direction.
- Use no more than 5-degree steps in confirmed open space, 2-degree steps near an unknown boundary, and 1-degree Pan steps when Tilt is 70-90 degrees.
- Never move Pan while entering or remaining in the high-positive-Tilt risk region until that exact pose has been visually cleared.
- Never lower height while Pan or Tilt is moving.
- Before lowering toward 20 mm, return the gimbal to the confirmed neutral pose.
- Account for asymmetric brackets, cable sweep, feedback delay, overshoot, and loss-of-power droop.

Stop immediately on contact, visible clearance loss, cable tension, abnormal sound/current, structure deflection, wrong direction, stale feedback, or an error outside tolerance.

Real collision clearance and the final 3D envelope require direct visual or measured confirmation. Servo position feedback alone cannot prove that a camera bracket has not contacted the frame.

High-Tilt clearance now has a conservative RT + Dashboard interlock: at Tilt `>=65 degrees`, Pan must remain within `+/-1 degree` of center. Physical testing at Tilt `69.9 degrees` confirmed that a Pan `+5 degree` request was blocked without movement. This conservative gate does not prove the complete mechanical collision envelope, so an operator must still visually clear high-Tilt poses.

## HTTP Acceptance Harness

The board-side acceptance harness is `tests/motion_boundary_acceptance.py`. It uses only the Python standard library and defaults to a read-only preflight against `http://192.168.3.156:8088/api/status`:

```powershell
python tests\motion_boundary_acceptance.py
```

Selecting a motion suite without both action gates still produces only a plan and sends no POST requests:

```powershell
python tests\motion_boundary_acceptance.py --suite turntable
```

Motion is possible only when `--armed` and the exact independent confirmation token are both present:

```powershell
python tests\motion_boundary_acceptance.py --suite height --armed --confirm I_CONFIRM_OBSERVER_CLEAR_AND_ESTOP_READY
```

Do not run an armed command without a dedicated observer at the mechanism, a verified reachable E-stop, a cleared workspace, and permission to move the hardware. The harness has a second POST guard inside the HTTP client, so bypassing CLI selection alone cannot send an action.

### Fail-Closed Preflight

Two status snapshots must show an advancing RT heartbeat. Runtime ABI version/size, stepper ABI, gimbal ABI, and linkage ABI must be live and compatible. All requested axes must be enabled and fault-free. Required stepper axes must report `zero_valid=true` except for the first explicit recovery home/zero command.

The harness checks explicit emergency-stop aliases in `/api/status`, axis faults, `linkage.abort_requested`, and `linkage.fault_flags`. If `/api/status` does not expose a dedicated emergency-stop boolean, armed execution is blocked with `emergency-stop signal missing`. This is an intentional fail-closed limitation; do not weaken the harness to work around a missing safety signal.

This preflight proves only that the status/gate path is visible to the harness. The firmware now routes GPIO E-stop to CAN stop-all and a dedicated gimbal hold frame, but D7 was not physically asserted during this verification run. End-to-end GPIO timing and electrical behavior therefore remain unproven, and the system must not be represented as completely safe.

### Suites And Order

Run suites separately in this order. Do not use `all` to skip a failed stage.

1. `preflight`: two read-only status snapshots and all safety/ABI checks.
2. `can-probe`: 100 read-only status samples for CAN node 1 and 100 for node 2. No `--armed` is needed. Node identity, enabled/fault state, and `can_error_count` must remain stable.
3. `height`: one real `height-home`, then 0, 1, 5, 10, 20, 21 mm, every 25 mm from 25 through 375, 390, and 399 mm, followed by fixed-seed random round trips to 50 mm.
4. `turntable`: zero, then absolute targets +1, -1, +10, -10, +45, -45, +90, -90, and 0 degrees.
5. `gimbal`: Pan and Tilt targets 0, +5, -5, +10, -10, and 0 degrees. Negative Tilt is locally rejected unless actual height is greater than 20 mm.
6. `safety`: verifies the height/Tilt low-zone linkage, including local rejection without sending the unsafe request.
7. `boundary-plan`: emits manual-observation stages only. It never sends a motion command.
8. Production four-angle capture: run only after the lower-level motion checks and calibrated-pose preflight. The production linkage/capture path, rather than the generic motion suite, owns the `ready/done` handshake and capture artifacts.

Four-angle capture is an accepted production workflow, not a currently blocked capability. On 2026-07-12 it passed three consecutive rounds and a fourth auto-preset round with `ready/done=4/4`. Do not treat that result as permission for blind high-Tilt boundary exploration.

### Motion Semantics

Each planned move makes exactly one `POST /api/action`; polling uses only `GET /api/status`, and an unaccepted/busy response is never retried. A moving or homing axis is pending, not failed. Completion requires two idle samples inside the tolerance: height +/-0.1 mm, turntable +/-0.3 degree, and Pan/Tilt +/-0.5 degree.

The run stops immediately on a fault, target mismatch or command stacking, inactive-axis drift, out-of-range target, unsafe low-height command, rejected/skipped action, or idle false success. A timeout record includes requested target, reported target, actual, error, busy, fault, `last_result`, and `last_error`.

Collision-envelope exploration is not automated. `boundary-plan` requires an observer to clear each pose before the next stage, uses 5-degree steps in known open space, 2-degree steps near unknown clearance, 1-degree Pan planning at Tilt 70-90 degrees, and height reductions no larger than 5 mm. No automatic blind contact search is permitted.

### Artifacts And Tests

Each invocation writes a JSON record array, CSV table, and JSON summary under `tests/acceptance_logs` unless `--out-dir` is supplied. The summary records the POST count and stop reason. Keep all three files with the acceptance evidence.

Pure parsing, preflight, gate, target-decision, deterministic-plan, CAN-probe, and single-dispatch behavior is covered by:

```powershell
python tests\test_motion_boundary_acceptance.py -v
```
