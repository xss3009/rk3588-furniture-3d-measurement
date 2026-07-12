#!/usr/bin/env python3
"""Read PrimeSense device, emitter, and projector status without starting streams."""

from __future__ import annotations

import argparse
import ctypes
import json
import sys
from pathlib import Path


DEFAULT_PRIMESENSE_SITE = Path("/home/cat/.local/lib/python3.10/site-packages")
DEFAULT_OPENNI_REDIST = Path("/usr/lib/aarch64-linux-gnu")


def _plain_ctypes(value: object) -> object:
    fields = getattr(value, "_fields_", None)
    if fields:
        return {name: getattr(value, name) for name, *_rest in fields}
    return getattr(value, "value", value)


def read_status(primesense_site: Path, openni_redist: Path) -> dict[str, object]:
    if str(primesense_site) not in sys.path:
        sys.path.insert(0, str(primesense_site))

    from primesense import _openni2 as c_api
    from primesense import openni2

    openni2.initialize(str(openni_redist))
    device = openni2.Device.open_any()
    try:
        properties: tuple[tuple[str, int, type[ctypes._SimpleCData] | type[ctypes.Structure]], ...] = (
            ("error_state", c_api.ONI_DEVICE_PROPERTY_ERROR_STATE, ctypes.c_int),
            ("emitter_state", c_api.XN_MODULE_PROPERTY_EMITTER_STATE, ctypes.c_int),
            ("emitter_status", c_api.XN_MODULE_PROPERTY_EMITTER_STATUS, c_api.XnEmitterData),
            ("projector_fault", c_api.XN_MODULE_PROPERTY_PROJECTOR_FAULT, c_api.XnProjectorFaultData),
        )
        result: dict[str, object] = {}
        for name, property_id, result_type in properties:
            supported = device.is_property_supported(property_id)
            entry: dict[str, object] = {"supported": supported}
            if supported:
                try:
                    entry["value"] = _plain_ctypes(device.get_property(property_id, result_type))
                except Exception as exc:
                    entry["error"] = f"{type(exc).__name__}: {exc}"
            result[name] = entry
        return result
    finally:
        openni2.unload()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--primesense-site", type=Path, default=DEFAULT_PRIMESENSE_SITE)
    parser.add_argument("--openni-redist", type=Path, default=DEFAULT_OPENNI_REDIST)
    args = parser.parse_args()
    print(json.dumps(read_status(args.primesense_site, args.openni_redist), ensure_ascii=True, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
