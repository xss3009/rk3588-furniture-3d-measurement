# RKNN Runtime Design

## Scope

This module is an independent C++17 CLI/library for real RK3588 Fast-SCNN
inference. It does not download or synthesize a model and does not access a
board during host tests.

## Runtime contract

- `rknn_query` is authoritative for every input/output type, format, rank,
  dimension, byte size, and quantization parameter.
- The model must expose exactly one input and one output. The input must
  describe one 320x320 RGB image and the output must describe one two-class
  320x320 segmentation tensor. Shape/layout mismatches are fatal.
- RGB mode accepts exactly 320x320 packed RGB24 bytes and submits them as
  `RKNN_TENSOR_UINT8`, `RKNN_TENSOR_NHWC`, `pass_through=0`; the conversion-time
  normalization embedded in the RKNN model remains responsible for input
  conversion.
- Raw mode requires explicit type, layout, and shape declarations. They must
  exactly match the queried input contract, and the input byte count must equal
  the queried native tensor size. Raw mode uses `pass_through=1`.
- Output acquisition requests native bytes (`want_float=0`). Postprocessing
  dequantizes affine or DFP INT8/UINT8 output using queried parameters, consumes
  native FP16/FP32 values, and understands NCHW/NHWC/NC1HWC2 layout. Unsupported
  output contracts fail.

## Outputs and status

Successful inference writes a 320x320 float32 foreground-probability file and
a 320x320 uint8 mask using values 0 and 255. The threshold is configurable and
defaults to 0.5. The CLI always emits one JSON object containing status,
model SHA-256, inference time, queried tensor contracts, output paths, and
`fallback_used=false`. Errors return nonzero, write no fabricated outputs, and
emit `status=error`, an error code, and a specific fallback reason.

## Boundaries

Pure code owns tensor shape validation, native-output decoding, stable softmax,
mask creation, JSON escaping, SHA-256, and atomic file writes. The RKNN session
owns model loading, context lifetime, queries, input submission, execution, and
output release. A preprocessing interface exposes a CPU packed-RGB
implementation and a compile-time RGA hook that returns an explicit
unsupported error until a board-specific RGA adapter is supplied.

## Verification

Host tests compile only pure C++ sources and exercise layout/type validation,
quantized and floating-point postprocessing, numerical stability, thresholding,
SHA-256, and JSON escaping. Python source-contract tests verify that the real
runtime uses the required RKNN API calls, no fallback success path exists, the
board target links `librknnrt`, and documentation contains a real smoke command.
The host suite never claims that RKNN linkage or board inference succeeded.
