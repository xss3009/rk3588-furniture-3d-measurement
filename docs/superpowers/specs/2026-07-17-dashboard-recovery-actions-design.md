# Dashboard recovery actions

## Scope

- Replace the top-level `measure-refresh` button with `errors-clear`.
- Replace the top-level `merge-ply` button with `camera-reconnect`.
- Keep measurement refresh and PLY merge APIs available to capture/result flows.
- Wait for the AMP motion backend during Dashboard startup so the HTTP service does not advertise controls before the RT ABI is ready.

## Error clear behavior

- Reject while an axis, linkage task, or capture task is active.
- Clear only axes with a currently latched hardware error.
- Cover turntable, height, Pan, and Tilt independently and report partial failures.
- Do not move an axis, change targets or zero state, or clear the event log.

## Camera reconnect behavior

- Reject while capture owns the camera.
- Run the existing camera restart path in a background action.
- Report success only after RGB and depth frame counters are live again.

## Startup behavior

- Retry motion backend prewarm for a bounded interval before opening HTTP port 8088.
- Continue startup after the bounded wait so diagnostics remain available when AMP is genuinely unavailable.

## Verification

- Unit tests for action routing, selective fault clearing, camera recovery, and startup retry.
- Existing Dashboard motion and camera tests.
- Board deployment with idle-axis preflight, backup, restart, hash verification, and post-deploy status checks.
