# Height Axis Debug Notes - 2026-07-11

## Safe AMP baseline
- AMP image: H:\Linux\RK3588\20260710_2341-amp-linear-f5-absolute-id2-safe-01800000\images\amp.img
- RT load: 0x01800000
- Linux load: 0x02100000
- Board: 192.168.3.156:8088

## Passed
- RT runtime / stepper ABI / gimbal ABI / linkage ABI live after flash.
- Height ID2 initially passed +25/-25 and +50/-50 with final error < 0.1 mm.
- Low-height safety guard passed: at 0-20 mm, Tilt negative command is projected to 0 deg; above 20 mm negative Tilt is allowed.

## Reproduced failure
- After repeated tests, height +75 did not move from 0 mm and ended as RT result=5/error=5.
- Later even low-speed MSH mks_move1 10000 only moved from 0 to raw 0x255 (~0.364 mm), then stopped and result=5.
- mks_probe1 still receives CAN frames and reports position, so CAN node ID2 is online.
- mks_stall1 / homestat style reads time out repeatedly, increasing can_error_count.
- Stop + read can recover software state, but actual motion remains unreliable.

## Current inference
This is no longer a pure dashboard issue. The symptoms point to the MKS driver / motor / mechanical axis entering protection or not executing accepted move commands. Dashboard now avoids fake success and blocks repeated clicks, but the physical axis must be checked before more long-run tests.

## Do not do
- Do not flash boot/Linux images.
- Do not use 0x04000000 AMP image.
- Do not keep issuing long moves while the axis is mechanically stalled.
