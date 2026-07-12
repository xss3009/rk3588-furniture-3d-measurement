#!/usr/bin/env python3
#
# Minimal Python example for the RK3588 RTPA MKS CAN motor wrapper.
#

import argparse
import json

from rtpa_motor import LINEAR, PAN, TILT, TURNTABLE, RtpaMotor


def main() -> int:
    parser = argparse.ArgumentParser(description="RK3588 RTPA MKS CAN Python example")
    parser.add_argument("--bitrate", type=int, default=500000, choices=(500000, 1000000))
    parser.add_argument("--move-test", action="store_true", help="Run tiny motion after status check")
    parser.add_argument("--turntable-mdeg", type=int, default=1000)
    parser.add_argument("--linear-um", type=int, default=1000)
    parser.add_argument("--rpm", type=int, default=60)
    parser.add_argument("--timeout-ms", type=int, default=10000)
    parser.add_argument("--gimbal-test", action="store_true", help="Run tiny gimbal motion after status check")
    parser.add_argument("--pan-mdeg", type=int, default=90000)
    parser.add_argument("--tilt-mdeg", type=int, default=15000)
    args = parser.parse_args()

    with RtpaMotor(bitrate=args.bitrate) as motor:
        print(json.dumps(motor.status(), sort_keys=True))
        print(json.dumps(motor.gimbal_status(), sort_keys=True))
        motor.clear_error()
        motor.read_pos(TURNTABLE)
        motor.read_pos(LINEAR)
        print(json.dumps(motor.status(), sort_keys=True))

        if not args.move_test and not args.gimbal_test:
            return 0

        if args.move_test:
            motor.enable(TURNTABLE)
            motor.set_zero(TURNTABLE)
            motor.move_rel_turntable_mdeg(args.turntable_mdeg, rpm=args.rpm, timeout_ms=args.timeout_ms)
            motor.stop(TURNTABLE)

            motor.enable(LINEAR)
            motor.set_zero(LINEAR)
            motor.move_rel_linear_um(args.linear_um, rpm=args.rpm, timeout_ms=args.timeout_ms)
            motor.stop(LINEAR)

        if args.gimbal_test:
            motor.gimbal_read_angle(PAN)
            motor.gimbal_read_angle(TILT)
            print(json.dumps(motor.gimbal_status(), sort_keys=True))
            motor.gimbal_move_abs_mdeg(PAN, args.pan_mdeg, velocity_dps=120, timeout_ms=args.timeout_ms)
            motor.gimbal_move_abs_mdeg(TILT, args.tilt_mdeg, velocity_dps=90, timeout_ms=args.timeout_ms)
            motor.gimbal_move_abs_mdeg(PAN, 0, velocity_dps=120, timeout_ms=args.timeout_ms)
            motor.gimbal_move_abs_mdeg(TILT, 0, velocity_dps=90, timeout_ms=args.timeout_ms)
            motor.gimbal_stop(PAN)
            motor.gimbal_stop(TILT)
            print(json.dumps(motor.gimbal_status(), sort_keys=True))

        print(json.dumps(motor.status(), sort_keys=True))

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
