# Motion acceptance tests

`motion_boundary_acceptance.py` is fail-closed. Without `--armed` it performs
read-only status and MSH diagnostics and sends no `/api/action` request.

## Height recovery

Read-only preflight:

```bash
python tests/motion_boundary_acceptance.py --suite height-recovery
```

The recovery suite checks:

- RT runtime, stepper ABI, gimbal ABI, linkage ABI, and emergency-stop state.
- A real height zero (`zero_valid=true`) after the first mechanical home.
- `mks_diag1` before and after every height action.
- A readable, clear `mks_stall1` / 3EH protection status before every action.
- MKS node 2 stopped, enabled, and within the 4096-count following-error gate.
- Two consecutive idle samples within `+/-0.1 mm` before accepting arrival.
- Final independent MKS samples with 39H following error at or below 512.
- One application-level dispatch per step.

The staged plan is:

```text
real mechanical home
+1 mm -> 0 mm, 3 rounds
+2 mm -> 0 mm, 3 rounds
+5 mm -> 0 mm, 3 rounds
+10 mm -> 0 mm, 3 rounds
+25 mm -> 0 mm, 3 rounds
+50 mm -> 0 mm, 3 rounds
+75 mm -> 0 mm, 3 rounds
+100 mm -> 0 mm, 3 rounds
```

Armed execution is permitted only after mechanical inspection and driver
recovery gates pass:

```bash
python tests/motion_boundary_acceptance.py \
  --suite height-recovery \
  --armed \
  --confirm I_CONFIRM_OBSERVER_CLEAR_AND_ESTOP_READY
```

The harness does not clear MKS protection. Driver recovery and the first real
home are separate supervised operations. Stop on the first failed gate; do not
skip levels or retry movement automatically. If a failure occurs after a
dispatch, armed mode sends exactly one confirmed `mks_stop1`, then monitors the
axis until it is idle. It never re-dispatches the failed movement.

`scan4` remains disabled until height, turntable, and gimbal acceptance passes.
