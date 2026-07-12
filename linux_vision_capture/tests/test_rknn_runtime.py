from __future__ import annotations

import os
from pathlib import Path
import subprocess
import unittest


ROOT = Path(__file__).resolve().parents[1]
RUNTIME = ROOT / "rknn_runtime"


def _host_test_command() -> list[str]:
    if os.name != "nt":
        return ["make", "-C", str(RUNTIME), "host-test"]
    drive = RUNTIME.drive.rstrip(":").lower()
    relative = RUNTIME.relative_to(RUNTIME.anchor).as_posix()
    wsl_path = f"/mnt/{drive}/{relative}"
    return ["wsl", "-d", "Ubuntu-20.04", "--", "make", "-C", wsl_path, "host-test"]


class RknnRuntimeHostTests(unittest.TestCase):
    def test_pure_cpp_postprocessing_suite(self) -> None:
        completed = subprocess.run(
            _host_test_command(),
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            check=False,
        )
        self.assertEqual(completed.returncode, 0, completed.stdout)

    def test_real_runtime_source_contract(self) -> None:
        runtime = (RUNTIME / "src" / "runtime.cpp").read_text(encoding="utf-8")
        main = (RUNTIME / "src" / "main.cpp").read_text(encoding="utf-8")
        preprocess = (RUNTIME / "src" / "preprocess.cpp").read_text(encoding="utf-8")

        for required_call in (
            "rknn_init",
            "RKNN_QUERY_IN_OUT_NUM",
            "RKNN_QUERY_INPUT_ATTR",
            "RKNN_QUERY_OUTPUT_ATTR",
            "RKNN_QUERY_NATIVE_INPUT_ATTR",
            "RKNN_QUERY_NATIVE_OUTPUT_ATTR",
            "RKNN_QUERY_SDK_VERSION",
            "rknn_inputs_set",
            "rknn_run",
            "rknn_outputs_get",
            "rknn_outputs_release",
            "rknn_destroy",
        ):
            self.assertIn(required_call, runtime)
        self.assertRegex(runtime, r"want_float\s*=\s*0")
        self.assertRegex(runtime, r"pass_through\s*=\s*1")
        self.assertIn("raw tensor declaration does not match queried input contract", runtime)

        for option in ("--raw-type", "--raw-layout", "--raw-shape", "--rgb", "--raw"):
            self.assertIn(option, main)
        for status_field in (
            "model_sha256",
            "inference_ms",
            "input_contract",
            "output_contract",
            "fallback_reason",
            "fallback_used",
        ):
            self.assertIn(status_field, main)
        self.assertNotIn('"fallback_used":true', main.replace(" ", ""))
        self.assertIn("return 2", main)

        self.assertIn("preprocess_rgb_rga", preprocess)
        self.assertIn("RGA preprocessing is not available", preprocess)

    def test_board_build_and_documented_smoke_contract(self) -> None:
        makefile = (RUNTIME / "Makefile").read_text(encoding="utf-8")
        readme = (RUNTIME / "README.md").read_text(encoding="utf-8")
        self.assertRegex(makefile, r"(?m)^board:")
        self.assertIn("-lrknnrt", makefile)
        self.assertIn("RKNN_INCLUDE_DIR", makefile)
        self.assertIn("RKNN_LIB_DIR", makefile)
        host_section = makefile.split("host-test:", 1)[1].split("\n\n", 1)[0]
        self.assertNotIn("rknnrt", host_section)

        self.assertIn("airockchip/rknn-toolkit2", readme)
        self.assertIn("v2.3.2", readme)
        self.assertIn("board-smoke", readme)
        self.assertIn("fallback_used", readme)
        self.assertIn("320x320", readme)


if __name__ == "__main__":
    unittest.main()
