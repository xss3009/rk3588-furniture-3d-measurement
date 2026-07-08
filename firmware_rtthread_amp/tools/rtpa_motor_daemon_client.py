#!/usr/bin/env python3
#
# Copyright (c) 2026
#
# SPDX-License-Identifier: Apache-2.0

"""Small client for the local RK3588 RTPA motor daemon."""

import argparse
import json
import socket
import sys
from typing import List


DEFAULT_SOCKET = "/run/rtpa-motor.sock"


def send_command(socket_path: str, words: List[str]) -> dict:
    command = " ".join(words).strip()
    if not command:
        raise ValueError("empty command")
    if "\n" in command or "\r" in command:
        raise ValueError("command must be one line")

    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.connect(socket_path)
        sock.sendall((command + "\n").encode("ascii"))
        data = bytearray()
        while not data.endswith(b"\n"):
            chunk = sock.recv(4096)
            if not chunk:
                break
            data.extend(chunk)

    if not data:
        raise RuntimeError("daemon returned no data")
    return json.loads(data.decode("utf-8"))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="RTPA motor daemon client")
    parser.add_argument("--socket", default=DEFAULT_SOCKET, help="daemon socket path")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("status")
    sub.add_parser("clear-error")
    sub.add_parser("stop-all")

    for name in ("enable", "disable", "set-zero", "read-pos", "stop"):
        p = sub.add_parser(name)
        p.add_argument("axis", choices=("turntable", "linear", "all") if name == "stop" else ("turntable", "linear"))

    p = sub.add_parser("move-rel-turntable")
    p.add_argument("mdeg", type=int)
    p.add_argument("--rpm", type=int, default=60)
    p.add_argument("--timeout-ms", type=int, default=30000)

    p = sub.add_parser("move-abs-turntable")
    p.add_argument("mdeg", type=int)
    p.add_argument("--rpm", type=int, default=60)
    p.add_argument("--timeout-ms", type=int, default=30000)

    p = sub.add_parser("move-rel-linear")
    p.add_argument("um", type=int)
    p.add_argument("--rpm", type=int, default=60)
    p.add_argument("--timeout-ms", type=int, default=30000)

    p = sub.add_parser("move-abs-linear")
    p.add_argument("um", type=int)
    p.add_argument("--rpm", type=int, default=60)
    p.add_argument("--timeout-ms", type=int, default=30000)

    return parser


def command_words(args: argparse.Namespace) -> List[str]:
    cmd = args.command
    if cmd in ("status", "clear-error", "stop-all"):
        return [cmd]
    if cmd in ("enable", "disable", "set-zero", "read-pos", "stop"):
        return [cmd, args.axis]
    if cmd in ("move-rel-turntable", "move-abs-turntable"):
        return [cmd, str(args.mdeg), str(args.rpm), str(args.timeout_ms)]
    if cmd in ("move-rel-linear", "move-abs-linear"):
        return [cmd, str(args.um), str(args.rpm), str(args.timeout_ms)]
    raise ValueError("unsupported command")


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    try:
        response = send_command(args.socket, command_words(args))
    except (OSError, ValueError, RuntimeError, json.JSONDecodeError) as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        return 1

    print(json.dumps(response, ensure_ascii=False, separators=(",", ":")))
    return 0 if response.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
