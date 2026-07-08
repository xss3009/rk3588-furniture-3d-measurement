#!/usr/bin/env python3
"""Four-angle Xtion capture session orchestration."""

from __future__ import annotations

import json
import shutil
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable

from xtion_pointcloud_capture import capture_rgb_depth_ply

SCAN_ANGLES = (0.0, 90.0, 180.0, 270.0)
HEIGHT_LIMIT_MM = (0.0, 399.0)
TURNTABLE_RELATIVE_LIMIT_DEG = (-90.0, 90.0)

CaptureFunc = Callable[..., dict[str, Any]]
MergeFunc = Callable[[Path, Path], dict[str, Any]]


def timestamp_id() -> str:
    return time.strftime("%Y%m%d_%H%M%S")


class FourAngleCaptureService:
    def __init__(
        self,
        *,
        xtion_dir: Path,
        motion_backend: Any,
        capture_func: CaptureFunc | None = None,
        merge_func: MergeFunc | None = None,
        sleep_func: Callable[[float], None] = time.sleep,
        turntable_settle_s: float = 1.0,
    ) -> None:
        self.xtion_dir = Path(xtion_dir)
        self.sessions_dir = self.xtion_dir / "sessions"
        self.motion_backend = motion_backend
        self.capture_func = capture_func or self._capture_current_pose
        self.merge_func = merge_func or self._merge_session
        self.sleep_func = sleep_func
        self.turntable_settle_s = float(turntable_settle_s)
        self._lock = threading.RLock()
        self._busy = False
        self._state: dict[str, Any] = {
            "busy": False,
            "state": "idle",
            "step": "",
            "angle_deg": None,
            "session_dir": "",
            "error": "",
            "updated_at": "",
        }
        self.current_session_dir: Path | None = None

    def status(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._state)

    def _set_state(self, **updates: Any) -> None:
        self._state.update(updates)
        self._state["updated_at"] = time.strftime("%Y-%m-%d %H:%M:%S")

    def _new_session_dir(self) -> Path:
        base = self.sessions_dir / timestamp_id()
        candidate = base
        suffix = 1
        while candidate.exists():
            candidate = self.sessions_dir / f"{base.name}_{suffix:02d}"
            suffix += 1
        candidate.mkdir(parents=True, exist_ok=False)
        return candidate

    def _empty_session(self, session_dir: Path) -> dict[str, Any]:
        return {
            "session_id": session_dir.name,
            "started_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "scan_angles_deg": list(SCAN_ANGLES),
            "motion_limits": {
                "height_mm": list(HEIGHT_LIMIT_MM),
                "turntable_relative_deg": list(TURNTABLE_RELATIVE_LIMIT_DEG),
                "turntable_scan_angles_deg": list(SCAN_ANGLES),
            },
            "captures": [],
            "merged_ply": "",
            "merge": {},
            "npu": {
                "enabled": False,
                "reserved_for": "RKNN foreground segmentation/status recognition",
                "preprocess_backend": "opencv",
            },
        }

    def _write_session(self, session_dir: Path, session: dict[str, Any]) -> None:
        (session_dir / "session.json").write_text(
            json.dumps(session, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )

    def _read_session(self, session_dir: Path) -> dict[str, Any]:
        return json.loads((session_dir / "session.json").read_text(encoding="utf-8"))

    def _snapshot(self) -> dict[str, Any]:
        try:
            snapshot = self.motion_backend.snapshot()
            if isinstance(snapshot, dict):
                return snapshot
        except Exception as exc:
            return {"error": str(exc)}
        return {}

    def _software_zero_turntable(self) -> dict[str, Any]:
        targets = getattr(self.motion_backend, "targets", None)
        if targets is not None and hasattr(targets, "turntable_deg"):
            targets.turntable_deg = 0.0
            return {"ok": True, "results": {"turntable": {"ok": True, "mode": "software-zero"}}}
        home_axes = getattr(self.motion_backend, "home_axes", None)
        if callable(home_axes):
            return home_axes(("turntable",))
        return {"ok": True, "results": {"turntable": {"ok": True, "mode": "software-zero"}}}

    def _move_turntable_90(self) -> dict[str, Any]:
        move_turntable_relative = getattr(self.motion_backend, "move_turntable_relative", None)
        if not callable(move_turntable_relative):
            raise RuntimeError("turntable relative move backend unavailable")
        result = move_turntable_relative(90.0)
        if isinstance(result, dict) and result.get("ok") is False:
            raise RuntimeError("; ".join(str(x) for x in result.get("errors", []) or [result.get("error", "turntable move failed")]))
        return result if isinstance(result, dict) else {"ok": True}

    def _wait_turntable_stopped(self, timeout_s: float = 20.0, poll_s: float = 0.2) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            snapshot = self._snapshot()
            motion = snapshot.get("motion", {}) if isinstance(snapshot, dict) else {}
            turntable = motion.get("turntable", {}) if isinstance(motion, dict) else {}
            if not bool(turntable.get("moving", False)):
                return
            self.sleep_func(poll_s)
        raise TimeoutError("turntable did not stop before capture timeout")

    def _capture_current_pose(
        self,
        *,
        angle_deg: float,
        rgb_path: Path,
        depth_path: Path,
        depth_raw_path: Path,
        ply_path: Path,
    ) -> dict[str, Any]:
        return capture_rgb_depth_ply(
            rgb_path=rgb_path,
            depth_path=depth_path,
            depth_raw_path=depth_raw_path,
            ply_path=ply_path,
        )

    def _merge_session(self, session_dir: Path, output_path: Path) -> dict[str, Any]:
        script = self.xtion_dir / "turntable_scan.py"
        if not script.exists():
            script = Path(__file__).resolve().with_name("turntable_scan.py")
        captures = [f"{int(angle)}={session_dir / f'capture_{int(angle):03d}.ply'}" for angle in SCAN_ANGLES]
        command = ["python3", str(script)]
        for capture in captures:
            command.extend(["--capture", capture])
        command.extend(["--radius-mm", "0", "--output", str(output_path)])
        completed = subprocess.run(
            command,
            cwd=str(self.xtion_dir),
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=120.0,
        )
        if completed.returncode != 0:
            raise RuntimeError(completed.stdout.strip() or f"turntable_scan failed: {completed.returncode}")
        return {"ok": True, "output": str(output_path), "log": completed.stdout[-4000:]}

    def _copy_latest_media(self, capture: dict[str, Any]) -> None:
        pairs = (
            (capture.get("rgb_path"), self.xtion_dir / "xtion_color_1280x1024.png"),
            (capture.get("depth_path"), self.xtion_dir / "xtion_depth_640x480.png"),
        )
        for src, dst in pairs:
            if src:
                try:
                    shutil.copyfile(src, dst)
                except OSError:
                    pass

    def scan_four_angles(self) -> dict[str, Any]:
        with self._lock:
            if self._busy:
                return {"ok": False, "error": "four-angle capture already running", "capture": self.status()}
            self._busy = True
            self._set_state(busy=True, state="running", step="start", angle_deg=None, error="")
        session_dir = self._new_session_dir()
        self.current_session_dir = session_dir
        session = self._empty_session(session_dir)
        self._write_session(session_dir, session)

        try:
            self._set_state(step="software-zero", session_dir=str(session_dir))
            zero_result = self._software_zero_turntable()
            if isinstance(zero_result, dict) and zero_result.get("ok") is False:
                raise RuntimeError("; ".join(str(x) for x in zero_result.get("errors", []) or [zero_result.get("error", "turntable zero failed")]))

            captures: list[dict[str, Any]] = []
            for index, angle in enumerate(SCAN_ANGLES):
                if index > 0:
                    self._set_state(step="move-turntable", angle_deg=angle)
                    self._move_turntable_90()
                    self.sleep_func(0.3)
                    self._wait_turntable_stopped()
                    self.sleep_func(self.turntable_settle_s)

                self._set_state(step="capture", angle_deg=angle)
                suffix = f"{int(angle):03d}"
                rgb_path = session_dir / f"rgb_{suffix}.png"
                depth_path = session_dir / f"depth_{suffix}.png"
                depth_raw_path = session_dir / f"depth_raw_{suffix}.tiff"
                ply_path = session_dir / f"capture_{suffix}.ply"
                stats = self.capture_func(
                    angle_deg=angle,
                    rgb_path=rgb_path,
                    depth_path=depth_path,
                    depth_raw_path=depth_raw_path,
                    ply_path=ply_path,
                )
                capture = {
                    "angle_deg": angle,
                    "rgb_path": str(rgb_path),
                    "depth_path": str(depth_path),
                    "depth_raw_path": str(depth_raw_path),
                    "ply_path": str(ply_path),
                    "stats": stats,
                    "motion": self._snapshot(),
                    "captured_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                }
                captures.append(capture)
                session["captures"] = captures
                self._write_session(session_dir, session)
                self._copy_latest_media(capture)

            self._set_state(step="merge", angle_deg=None)
            merge = self.merge_func(session_dir, self.xtion_dir / "merged_turntable.ply")
            session["merged_ply"] = str(self.xtion_dir / "merged_turntable.ply")
            session["merge"] = merge
            session["finished_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
            self._write_session(session_dir, session)

            self._set_state(busy=False, state="complete", step="done", angle_deg=None, session_dir=str(session_dir))
            return {
                "ok": True,
                "session_dir": str(session_dir),
                "captures": [capture["angle_deg"] for capture in captures],
                "merged_ply": session["merged_ply"],
                "merge": merge,
            }
        except Exception as exc:
            session["error"] = str(exc)
            session["failed_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
            self._write_session(session_dir, session)
            self._set_state(busy=False, state="error", step="failed", angle_deg=None, error=str(exc), session_dir=str(session_dir))
            return {"ok": False, "error": str(exc), "session_dir": str(session_dir)}
        finally:
            with self._lock:
                self._busy = False
                self._state["busy"] = False

    def merge_current_session(self) -> dict[str, Any]:
        with self._lock:
            if self._busy:
                return {"ok": False, "error": "four-angle capture already running", "capture": self.status()}
            session_dir = self.current_session_dir or self._latest_session_dir()
            if session_dir is None:
                return {"ok": False, "error": "no capture session available"}
            self._busy = True
            self._set_state(busy=True, state="running", step="merge", session_dir=str(session_dir), error="")
        try:
            session = self._read_session(session_dir)
            merge = self.merge_func(session_dir, self.xtion_dir / "merged_turntable.ply")
            session["merged_ply"] = str(self.xtion_dir / "merged_turntable.ply")
            session["merge"] = merge
            self._write_session(session_dir, session)
            self._set_state(busy=False, state="complete", step="merge-done", session_dir=str(session_dir))
            return {"ok": True, "session_dir": str(session_dir), "merged_ply": session["merged_ply"], "merge": merge}
        except Exception as exc:
            self._set_state(busy=False, state="error", step="merge-failed", error=str(exc), session_dir=str(session_dir))
            return {"ok": False, "error": str(exc), "session_dir": str(session_dir)}
        finally:
            with self._lock:
                self._busy = False
                self._state["busy"] = False

    def _latest_session_dir(self) -> Path | None:
        if not self.sessions_dir.exists():
            return None
        candidates = [path for path in self.sessions_dir.iterdir() if (path / "session.json").exists()]
        if not candidates:
            return None
        return max(candidates, key=lambda path: path.stat().st_mtime)
