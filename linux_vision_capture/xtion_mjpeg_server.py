#!/usr/bin/env python3
"""Browser MJPEG preview for ASUS Xtion RGB frames via OpenNI2."""

from __future__ import annotations

import argparse
import signal
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
from typing import Sequence

import numpy as np
from PIL import Image


def resolve_bilinear_resample(image_module=Image):
    resampling = getattr(image_module, "Resampling", None)
    if resampling is not None and hasattr(resampling, "BILINEAR"):
        return resampling.BILINEAR
    return getattr(image_module, "BILINEAR")


def encode_rgb_to_jpeg(rgb: np.ndarray, *, quality: int) -> bytes:
    image = np.asarray(rgb)
    if image.ndim != 3 or image.shape[2] != 3:
        raise ValueError("rgb must be an HxWx3 image")
    if image.dtype != np.uint8:
        raise ValueError("rgb must use uint8 pixels")

    output = BytesIO()
    Image.fromarray(image, mode="RGB").save(output, format="JPEG", quality=quality, optimize=False)
    return output.getvalue()


def build_mjpeg_part(jpeg: bytes, *, boundary: str) -> bytes:
    headers = (
        f"--{boundary}\r\n"
        "Content-Type: image/jpeg\r\n"
        f"Content-Length: {len(jpeg)}\r\n"
        "\r\n"
    ).encode("ascii")
    return headers + jpeg + b"\r\n"


def render_index_page(stream_path: str) -> str:
    return f"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Xtion RGB Preview</title>
  <style>
    html, body {{
      margin: 0;
      height: 100%;
      background: #111;
      color: #eee;
      font-family: sans-serif;
    }}
    main {{
      min-height: 100%;
      display: grid;
      place-items: center;
      gap: 10px;
      padding: 14px;
      box-sizing: border-box;
    }}
    img {{
      max-width: 100%;
      max-height: calc(100vh - 70px);
      background: #000;
      object-fit: contain;
    }}
    .bar {{
      font-size: 14px;
      color: #bbb;
    }}
  </style>
</head>
<body>
  <main>
    <img id="preview" src="{stream_path}" alt="Xtion RGB preview">
    <div class="bar">Xtion RGB MJPEG preview</div>
  </main>
</body>
</html>
"""


class FrameStore:
    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._jpeg: bytes | None = None
        self._sequence = 0
        self._stopped = False

    def update(self, jpeg: bytes) -> None:
        with self._condition:
            self._jpeg = jpeg
            self._sequence += 1
            self._condition.notify_all()

    def stop(self) -> None:
        with self._condition:
            self._stopped = True
            self._condition.notify_all()

    def wait_next(self, last_sequence: int, timeout: float = 2.0) -> tuple[int, bytes | None, bool]:
        deadline = time.monotonic() + timeout
        with self._condition:
            while self._sequence == last_sequence and not self._stopped:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._condition.wait(remaining)
            return self._sequence, self._jpeg, self._stopped


class XtionColorCapture:
    def __init__(
        self,
        store: FrameStore,
        *,
        width: int,
        height: int,
        fps: int,
        preview_width: int,
        quality: int,
        flip_vertical: bool,
        openni_path: str,
    ) -> None:
        self.store = store
        self.width = width
        self.height = height
        self.fps = fps
        self.preview_width = preview_width
        self.quality = quality
        self.flip_vertical = flip_vertical
        self.openni_path = openni_path
        self.stop_event = threading.Event()

    def stop(self) -> None:
        self.stop_event.set()

    def serve_forever(self) -> None:
        from primesense import _openni2 as c_api
        from primesense import openni2

        openni2.initialize(self.openni_path)
        device = openni2.Device.open_any()
        stream = device.create_color_stream()
        mode = openni2.VideoMode(
            pixelFormat=c_api.OniPixelFormat.ONI_PIXEL_FORMAT_RGB888,
            resolutionX=self.width,
            resolutionY=self.height,
            fps=self.fps,
        )
        stream.set_video_mode(mode)
        stream.start()
        frame_count = 0
        try:
            while not self.stop_event.is_set():
                frame = stream.read_frame()
                rgb = np.frombuffer(frame.get_buffer_as_uint8(), dtype=np.uint8).reshape(frame.height, frame.width, 3)
                if self.flip_vertical:
                    rgb = np.flipud(rgb)
                if self.preview_width > 0 and frame.width > self.preview_width:
                    preview_height = max(1, round(frame.height * self.preview_width / frame.width))
                    image = Image.fromarray(rgb.copy(), mode="RGB")
                    image = image.resize((self.preview_width, preview_height), resolve_bilinear_resample())
                    rgb = np.asarray(image)
                jpeg = encode_rgb_to_jpeg(rgb.copy(), quality=self.quality)
                self.store.update(jpeg)
                frame_count += 1
                if frame_count % max(1, self.fps * 5) == 0:
                    print(f"mjpeg: frames={frame_count} source={frame.width}x{frame.height}", flush=True)
        finally:
            try:
                stream.stop()
            finally:
                stream.close()
                openni2.unload()
                self.store.stop()


def make_handler(store: FrameStore, *, boundary: str):
    class Handler(BaseHTTPRequestHandler):
        server_version = "XtionMJPEG/1.0"

        def log_message(self, fmt: str, *args) -> None:
            print(f"http: {self.address_string()} {fmt % args}", flush=True)

        def do_GET(self) -> None:
            if self.path in ("/", "/index.html"):
                payload = render_index_page("/stream.mjpg").encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)
                return

            if self.path != "/stream.mjpg":
                self.send_error(HTTPStatus.NOT_FOUND)
                return

            self.send_response(HTTPStatus.OK)
            self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
            self.send_header("Pragma", "no-cache")
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={boundary}")
            self.end_headers()

            sequence = 0
            try:
                while True:
                    sequence, jpeg, stopped = store.wait_next(sequence)
                    if stopped:
                        break
                    if jpeg is None:
                        continue
                    self.wfile.write(build_mjpeg_part(jpeg, boundary=boundary))
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                return

    return Handler


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Serve ASUS Xtion RGB preview as MJPEG.")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=1024)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--preview-width", type=int, default=640)
    parser.add_argument("--quality", type=int, default=65)
    parser.add_argument("--openni-path", default="/usr/lib/aarch64-linux-gnu")
    parser.add_argument("--flip-vertical", action="store_true", default=False)
    parser.add_argument("--no-flip-vertical", action="store_false", dest="flip_vertical")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    store = FrameStore()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(store, boundary="frame"))
    capture = XtionColorCapture(
        store,
        width=args.width,
        height=args.height,
        fps=args.fps,
        preview_width=args.preview_width,
        quality=args.quality,
        flip_vertical=args.flip_vertical,
        openni_path=args.openni_path,
    )

    print(f"mjpeg: open http://{args.host}:{args.port}/ source={args.width}x{args.height}@{args.fps}", flush=True)

    def shutdown(_signum, _frame) -> None:
        capture.stop()
        store.stop()
        server.shutdown()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()
    try:
        capture.serve_forever()
    finally:
        capture.stop()
        store.stop()
        server.shutdown()
        http_thread.join(timeout=5)
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
