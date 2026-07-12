# RKNN Runtime Implementation Plan

> **For agentic workers:** Implement task-by-task with test-driven development; each behavior is first observed failing, then implemented minimally.

**Goal:** Build a strict, real `librknnrt` Fast-SCNN runtime with host-testable postprocessing and honest board-only integration boundaries.

**Architecture:** Pure utilities and postprocessing have no RKNN dependency. A
separate session adapter directly calls official `rknn_api`; the CLI validates
arguments, drives inference, writes outputs, and serializes status.

**Tech Stack:** C++17, official RKNN Runtime API v2.3.2, GNU Make, Python
`unittest` source-contract checks.

---

### Task 1: Pure tensor contract and postprocessing

**Files:** `test_postprocess.cpp`, `include/rknn_runtime/postprocess.hpp`,
`src/postprocess.cpp`, `Makefile`, `tests/test_rknn_runtime.py`

- Write tests for exact shape/layout checks, FP32 and affine-quantized logits,
  stable two-class softmax, thresholded masks, and unsupported types.
- Run `python -m unittest tests.test_rknn_runtime -v`; verify failure because the
  headers/sources and host-test target do not exist.
- Implement the smallest pure C++ API that satisfies those tests.
- Re-run the command and require all pure tests to pass.

### Task 2: Integrity and status serialization

**Files:** `test_postprocess.cpp`, `include/rknn_runtime/io.hpp`, `src/io.cpp`

- Add failing tests for known SHA-256 vectors, JSON escaping, missing files, and
  exact-size binary reads.
- Implement SHA-256, JSON helpers, strict reads, and atomic binary writes.
- Re-run the complete host suite and require all tests to pass.

### Task 3: Real RKNN adapter and CLI source contract

**Files:** `tests/test_rknn_runtime.py`, `include/rknn_runtime/runtime.hpp`,
`src/runtime.cpp`, `src/main.cpp`, `include/rknn_runtime/preprocess.hpp`,
`src/preprocess.cpp`

- Add failing source checks for `rknn_init`, tensor queries, strict count/shape
  validation, `rknn_inputs_set`, `rknn_run`, native `rknn_outputs_get`, paired
  `rknn_outputs_release`, `rknn_destroy`, strict raw declarations, nonzero error
  return, and `fallback_used=false`.
- Implement RAII RKNN context/output ownership and the two input modes.
- Add the CPU packed-RGB preprocessor and explicit unavailable RGA hook.
- Re-run source-contract and pure tests.

### Task 4: Board build and operations documentation

**Files:** `tests/test_rknn_runtime.py`, `Makefile`, `README.md`

- Add failing checks for separate `host-test`/`board` targets, `-lrknnrt`, SDK
  include/library overrides, official header provenance, model-free host tests,
  JSON/output definitions, and a board smoke command.
- Implement Makefile and README, then run all host tests.
- Inspect `git diff -- rknn_runtime tests/*rknn_runtime*` and verify no file
  outside the assigned scope was changed.
