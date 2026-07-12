# MKS SERVO42D/57D CAN v1.0.9 protocol audit

Source manual:

`I:\手册资料\模块资料\MKS D系列闭环步进驱动器\04_说明书\MKS SERVO42&57D 闭环步进电机_CAN使用说明 v1.0.9.pdf`

## Confirmed protocol

- Page 28: `39H` reads signed 32-bit position error. One degree is about
  `51200 / 360 = 142.22` counts.
- Page 46: `Wrong ...` means current-overload protection. `Wrong2 ...` means
  position-following-error protection.
- Page 47: `9DH` configures position-error protection. The manual example uses
  300 ms and 14000 counts (180 degrees).
- Page 48: `3EH` request is `[command, checksum]`; node 2 therefore sends
  `[0x3E, 0x40]`. The expected reply is `[0x3E, status, checksum]`.
- Page 48: `3DH` request is `[command, checksum]`; node 2 therefore sends
  `[0x3D, 0x3F]`. Reply status `1` means the stall/protection flag cleared.

The v1.0.8 manual does not contain `3DH` or `3EH`, so the commands must be
capability-gated by actual firmware version rather than assumed from the motor
model alone.

## Board evidence

Read-only `40H` query on 2026-07-12 returned:

```text
40 14 01 00 09 20 80
cal=1 hw=4 firmware=1.0.9 raw=0x010009
```

The installed node 2 therefore reports firmware v1.0.9 and should support
`3DH/3EH` according to the matching manual.

Current read-only diagnostics:

```text
39H error_raw=27436
3EH query timeout
run=1 (stopped)
enabled=false or enable-state query timeout
zero_valid=false
```

`27436` counts is about `192.91 degrees` of motor following error. It exceeds
both the manual's 14000-count example threshold and this project's 4096-count
movement gate. Do not clear, enable, home, or move until the vertical load and
mechanics are inspected.

## Diagnostic next step

`mks_stallraw1` sends one read-only node-2 request `[0x3E, 0x40]` and records
all CAN frames received for 300 ms. It does not clear protection, enable the
driver, reset CAN, or issue motion. Use it to distinguish no reply from a reply
with an unexpected ID, length, command byte, or checksum.
