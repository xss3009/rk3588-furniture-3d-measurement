# Fast-SCNN RKNN board runtime

This directory contains a real C++17 RKNN Runtime CLI/library for one-input,
one-output, two-class Fast-SCNN inference on an RK3588. It does not include or
download a model. Missing models, invalid model contracts, input size/type/
layout/shape mismatches, unsupported native output types, RKNN API failures,
and unavailable RGA preprocessing all fail with exit code 2. There is no fake
success or CPU inference fallback; every JSON result contains
`"fallback_used": false`.

## RKNN dependency

The API baseline is the official Rockchip repository
[`airockchip/rknn-toolkit2`](https://github.com/airockchip/rknn-toolkit2), tag
`v2.3.2`, commit `42aa1d426c0a9e0869b6374edba009f7208a1926`:

`rknpu2/runtime/Linux/librknn_api/include/rknn_api.h`

Use that header with the matching architecture-specific `librknnrt.so` from
the same SDK package. Do not mix header/runtime versions. Nothing in the host
test target substitutes for this library.

On the RK3588 board, either build natively with `g++` or set `CXX` to an
AArch64 cross compiler:

```sh
make board \
  RKNN_INCLUDE_DIR=/opt/rknpu2/runtime/Linux/librknn_api/include \
  RKNN_LIB_DIR=/opt/rknpu2/runtime/Linux/librknn_api/aarch64
```

## Inputs

The model is queried before inference. It must have one logical RGB input with
shape `1x3x320x320` (NCHW) or `1x320x320x3` (NHWC), and one logical two-class
320x320 output. The JSON reports both logical `RKNN_QUERY_*_ATTR` and hardware
`RKNN_QUERY_NATIVE_*_ATTR` contracts.

RGB mode reads exactly 320x320 packed RGB24 bytes. It submits UINT8/NHWC with
`pass_through=0`, so the normalization embedded by RKNN conversion is applied:

```sh
build/rknn_fast_scnn --model fast_scnn_320.rknn --rgb frame.rgb \
  --prob-out foreground.f32 --mask-out mask.u8
```

Raw mode is a native, `pass_through=1` path. `--raw-type`, `--raw-layout`, and
`--raw-shape` must exactly match `RKNN_QUERY_NATIVE_INPUT_ATTR`; file length
must equal `size_with_stride` when nonzero, otherwise `size`. Example values
must be replaced by the contract printed for the actual model:

```sh
build/rknn_fast_scnn --model fast_scnn_320.rknn --raw input.tensor \
  --raw-type int8 --raw-layout nc1hwc2 --raw-shape 1,2,320,320,2 \
  --prob-out foreground.f32 --mask-out mask.u8
```

`--preprocess rga` is a reserved integration hook and currently fails
explicitly. It never silently falls back to CPU. `--preprocess cpu` validates
and forwards already-sized packed RGB.

## Outputs and JSON

`--prob-out` is 320x320 little-endian float32 foreground probability in row
major order. `--mask-out` is 320x320 uint8, using 0 for background and 255 for
foreground. `--threshold` defaults to 0.5 and must be in `[0,1]`.

The CLI prints one JSON status object to stdout. Success includes
`model_sha256`, wall-clock `inference_ms` around `rknn_run` plus output wait,
logical/native `input_contract` and `output_contract`, RKNN API/driver versions,
output paths, and null error/fallback reason. Failure includes a concrete
`error`, `fallback_reason`, contracts from a completed session query, and
`fallback_used=false`; no probability or mask is fabricated.

## Tests and board smoke

Host tests compile only pure postprocessing/I/O code and inspect the real RKNN
source/build contract. They do not link `librknnrt` and do not claim board
inference succeeded:

```sh
make host-test
```

After placing a real model and a real 320x320 RGB24 frame on the board, run the
documented `board-smoke` command (it performs actual NPU inference):

```sh
make board-smoke \
  RKNN_INCLUDE_DIR=/opt/rknpu2/runtime/Linux/librknn_api/include \
  RKNN_LIB_DIR=/opt/rknpu2/runtime/Linux/librknn_api/aarch64 \
  MODEL=/data/fast_scnn_320.rknn RGB=/data/frame.rgb OUT_DIR=/data/rknn_smoke
```
