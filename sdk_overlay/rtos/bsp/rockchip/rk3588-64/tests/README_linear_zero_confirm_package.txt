RK3588 AMP linear zero-confirm one-click package

Purpose
- Fixes the dashboard-side false home success path for the height axis.
- Height relative and absolute moves now confirm the height zero state before sending absolute motion.
- If the height axis is physically near 0 mm but zero_valid is false, the dashboard sends set_zero(1), waits for confirmation, then sends the move.
- If the axis is not near 0 mm and zero_valid is false, the dashboard rejects the move and asks for height home first.
- RT-Thread linear motion completion keeps using feedback verification; it no longer treats an estimated wait as a completed move.

Important flashing rule
- Flash images/amp.img to the AMP partition only.
- Do not flash images/rtt3.bin directly.
- This amp.img is generated from Image/amp_linux.its and contains the linux-os configuration node.

Expected web behavior
- Height buttons are laid out as three rows: home, up 25/50/75/100, down 25/50/75/100.
- Four-angle capture busy text shows animated dots during capture.
- A height move at 0 mm with zero_valid false should execute with one click: set_zero(1) first, then move_abs_linear_um().

Verification already run
- RT build: ./build.sh 3
- FIT packaging: ./mkimage.sh Image/amp_linux.its
- FIT check: dumpimage -l Image/amp.img and fdtget linux-os/load/load_c
- Dashboard regression: python3 bsp/rockchip/rk3588-64/tests/dashboard_height_zero_confirm_tests.py
- Dashboard Python compile and JS syntax check
