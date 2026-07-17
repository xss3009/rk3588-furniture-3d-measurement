from __future__ import annotations

from contextlib import redirect_stderr
import hashlib
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np
from PIL import Image


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from npu.model_toolchain import DEFAULT_CONFIG_PATH
from npu.split_dataset import main as split_dataset_main
from npu.train_fast_scnn import main as train_main


TRUSTED_REASON = "trusted production CLI motion and capture adapters"
MISSING = object()


def _write_session(root: Path, session_id: str) -> tuple[Path, Path]:
    session_dir = root / session_id
    session_dir.mkdir(parents=True)
    artifacts = {
        "image_path": "frame.png",
        "depth_path": "depth.tiff",
        "depth_preview_path": "depth.png",
        "ply_path": "frame.ply",
        "dense_npz_path": "dense.npz",
        "label_path": "label.npy",
        "calibration_path": "calibration.json",
    }
    color = tuple(hashlib.sha256(session_id.encode("utf-8")).digest()[:3])
    Image.new("RGB", (8, 8), color).save(session_dir / artifacts["image_path"])
    np.save(session_dir / artifacts["label_path"], np.zeros((8, 8), dtype=np.uint8))
    for field in (
        "depth_path",
        "depth_preview_path",
        "ply_path",
        "dense_npz_path",
        "calibration_path",
    ):
        (session_dir / artifacts[field]).write_bytes(f"{session_id}:{field}".encode("ascii"))

    record = {
        "session_id": session_id,
        "sequence_index": 0,
        **artifacts,
        "formal_training_eligible": True,
        "formal_training_eligibility_reason": TRUSTED_REASON,
        "evidence_trust": "trusted_production",
        "evidence_source": "production_cli",
        "dashboard_url": "http://127.0.0.1:8080",
        "dashboard_resolved_host": "127.0.0.1",
        "dashboard_source_mode": "trusted_loopback",
    }
    session = {
        "session_id": session_id,
        "state": "complete",
        "source": "formal_synchronized",
        "formal_training_eligible": True,
        "formal_training_eligibility_reason": TRUSTED_REASON,
        "evidence_trust": "trusted_production",
        "evidence_source": "production_cli",
        "dashboard_url": "http://127.0.0.1:8080",
        "dashboard_resolved_host": "127.0.0.1",
        "dashboard_source_mode": "trusted_loopback",
        "captures": [dict(record)],
    }
    manifest_path = session_dir / "manifest.jsonl"
    manifest_path.write_text(json.dumps(record) + "\n", encoding="utf-8")
    session_path = session_dir / "session.json"
    session_path.write_text(json.dumps(session), encoding="utf-8")
    return manifest_path, session_path


def _mutate_json(path: Path, scope: str, field: str, value: object) -> None:
    if scope == "session":
        payload = json.loads(path.read_text(encoding="utf-8"))
        if value is MISSING:
            payload.pop(field, None)
        else:
            payload[field] = value
        path.write_text(json.dumps(payload), encoding="utf-8")
        return

    manifest_path = path.with_name("manifest.jsonl")
    record = json.loads(manifest_path.read_text(encoding="utf-8"))
    if value is MISSING:
        record.pop(field, None)
    else:
        record[field] = value
    manifest_path.write_text(json.dumps(record) + "\n", encoding="utf-8")


class FormalTrainingTrustEntryTests(unittest.TestCase):
    INVALID_FIELDS = (
        ("formal_training_eligible", False),
        ("evidence_trust", "untrusted"),
        ("dashboard_source_mode", "unsafe_custom_host"),
        ("formal_training_eligibility_reason", MISSING),
        ("formal_training_eligibility_reason", "self-asserted trust"),
        ("evidence_source", MISSING),
        ("evidence_source", "callback_injection"),
        ("dashboard_url", MISSING),
        ("dashboard_resolved_host", "example.com"),
    )

    def _assert_split_rejects(self, scope: str, field: str, value: object) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifests = []
            for index in range(5):
                manifest, session_path = _write_session(root, f"formal-{index}")
                manifests.append(manifest)
                if index == 0:
                    _mutate_json(session_path, scope, field, value)
            output_dir = root / "splits"
            argv = ["--output-dir", str(output_dir)]
            for manifest in manifests:
                argv.extend(("--manifest", str(manifest)))

            errors = io.StringIO()
            with redirect_stderr(errors):
                result = split_dataset_main(argv)

            self.assertEqual(result, 2)
            self.assertRegex(errors.getvalue(), rf"formal-0.*{field}.*actual")
            self.assertFalse(output_dir.exists())

    def _assert_train_rejects(self, scope: str, field: str, value: object) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            train_manifest, train_session = _write_session(root, "formal-train")
            val_manifest, _ = _write_session(root, "formal-val")
            _mutate_json(train_session, scope, field, value)
            output_dir = root / "artifacts"
            errors = io.StringIO()
            with mock.patch("npu.quality_gates.validate_capture_records"), mock.patch(
                "torch.utils.data.DataLoader",
                side_effect=RuntimeError("DataLoader was constructed"),
            ), redirect_stderr(errors):
                result = train_main(
                    [
                        "--config",
                        str(DEFAULT_CONFIG_PATH),
                        "--train-manifest",
                        str(train_manifest),
                        "--val-manifest",
                        str(val_manifest),
                        "--output-dir",
                        str(output_dir),
                        "--device",
                        "cpu",
                        "--epochs",
                        "1",
                    ]
                )

            self.assertEqual(result, 2)
            self.assertRegex(errors.getvalue(), rf"formal-train.*{field}.*actual")
            self.assertNotIn("DataLoader was constructed", errors.getvalue())
            self.assertFalse(output_dir.exists())

    def _assert_train_manifests_rejected(
        self,
        root: Path,
        train_manifest: Path,
        val_manifest: Path,
        expected_error: str,
    ) -> None:
        output_dir = root / "artifacts"
        errors = io.StringIO()
        with mock.patch("npu.quality_gates.validate_capture_records"), mock.patch(
            "torch.utils.data.DataLoader",
            side_effect=RuntimeError("DataLoader was constructed"),
        ), redirect_stderr(errors):
            result = train_main(
                [
                    "--config",
                    str(DEFAULT_CONFIG_PATH),
                    "--train-manifest",
                    str(train_manifest),
                    "--val-manifest",
                    str(val_manifest),
                    "--output-dir",
                    str(output_dir),
                    "--device",
                    "cpu",
                    "--epochs",
                    "1",
                ]
            )

        self.assertEqual(result, 2)
        self.assertRegex(errors.getvalue(), expected_error)
        self.assertNotIn("DataLoader was constructed", errors.getvalue())
        self.assertFalse(output_dir.exists())

    def test_split_rejects_invalid_session_and_record_trust_before_output(self) -> None:
        for scope in ("session", "record"):
            for field, value in self.INVALID_FIELDS:
                with self.subTest(scope=scope, field=field):
                    self._assert_split_rejects(scope, field, value)

    def test_train_rejects_invalid_session_and_record_trust_before_dataloader(self) -> None:
        for scope in ("session", "record"):
            for field, value in self.INVALID_FIELDS:
                with self.subTest(scope=scope, field=field):
                    self._assert_train_rejects(scope, field, value)

    def test_callback_mock_contract_is_rejected_even_with_complete_artifacts(self) -> None:
        for entry in (self._assert_split_rejects, self._assert_train_rejects):
            with self.subTest(entry=entry.__name__):
                entry("session", "formal_training_eligible", False)

    def test_unsafe_dashboard_url_is_rejected_even_when_mode_claims_trusted(self) -> None:
        for scope in ("session", "record"):
            for entry in (self._assert_split_rejects, self._assert_train_rejects):
                with self.subTest(scope=scope, entry=entry.__name__):
                    entry(scope, "dashboard_url", "http://example.com")

    def test_project_dashboard_host_contract_is_accepted(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifests = []
            for index in range(5):
                manifest, session_path = _write_session(root, f"formal-{index}")
                manifests.append(manifest)
                if index == 0:
                    for scope in ("session", "record"):
                        _mutate_json(
                            session_path,
                            scope,
                            "dashboard_url",
                            "http://192.168.3.156:8088",
                        )
                        _mutate_json(
                            session_path,
                            scope,
                            "dashboard_resolved_host",
                            "192.168.3.156",
                        )
                        _mutate_json(
                            session_path,
                            scope,
                            "dashboard_source_mode",
                            "trusted_project_host",
                        )
            output_dir = root / "splits"
            argv = ["--output-dir", str(output_dir)]
            for manifest in manifests:
                argv.extend(("--manifest", str(manifest)))

            result = split_dataset_main(argv)

            self.assertEqual(result, 0)
            self.assertTrue((output_dir / "split_summary.json").is_file())

    def test_train_rejects_absolute_session_contract_path(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            root.mkdir()
            train_manifest, train_session = _write_session(root, "formal-train")
            val_manifest, _ = _write_session(root, "formal-val")
            _mutate_json(
                train_session,
                "record",
                "session_contract_path",
                str(train_session.resolve()),
            )

            self._assert_train_manifests_rejected(
                root,
                train_manifest,
                val_manifest,
                r"formal-train.*session_contract_path.*absolute",
            )

    def test_train_rejects_session_contract_path_escape(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            workspace = Path(tmp)
            root = workspace / "dataset"
            root.mkdir()
            outside = workspace / "outside"
            outside.mkdir()
            train_manifest, train_session = _write_session(root, "formal-train")
            val_manifest, _ = _write_session(root, "formal-val")
            escaped_contract = outside / "session.json"
            escaped_contract.write_bytes(train_session.read_bytes())
            _mutate_json(
                train_session,
                "record",
                "session_contract_path",
                Path(os.path.relpath(escaped_contract, train_manifest.parent)).as_posix(),
            )

            self._assert_train_manifests_rejected(
                root,
                train_manifest,
                val_manifest,
                r"formal-train.*session_contract_path.*outside.*dataset root",
            )

    def test_train_rejects_swapped_session_contract_paths(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            root.mkdir()
            train_manifest, train_session = _write_session(root, "formal-train")
            val_manifest, val_session = _write_session(root, "formal-val")
            _mutate_json(
                train_session,
                "record",
                "session_contract_path",
                "../formal-val/session.json",
            )
            _mutate_json(
                val_session,
                "record",
                "session_contract_path",
                "../formal-train/session.json",
            )

            self._assert_train_manifests_rejected(
                root,
                train_manifest,
                val_manifest,
                r"formal-train.*session_contract.*session_id.*actual='formal-val'",
            )

    def test_train_rejects_two_canonical_contracts_for_one_session(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            root.mkdir()
            train_manifest, train_session = _write_session(root, "formal-train")
            val_manifest, _ = _write_session(root, "formal-val")
            first = json.loads(train_manifest.read_text(encoding="utf-8"))
            first["session_contract_path"] = "session.json"
            second = dict(first)
            second["sequence_index"] = 1
            for field in (
                "image_path",
                "depth_path",
                "depth_preview_path",
                "ply_path",
                "dense_npz_path",
                "label_path",
                "calibration_path",
            ):
                original = train_manifest.parent / str(first[field])
                replacement = train_manifest.parent / f"second_{original.name}"
                replacement.write_bytes(original.read_bytes() + b":second")
                second[field] = replacement.name
            alternate_dir = root / "alternate-contract"
            alternate_dir.mkdir()
            alternate_contract = alternate_dir / "session.json"
            alternate_contract.write_bytes(train_session.read_bytes())
            second["session_contract_path"] = "../alternate-contract/session.json"
            train_manifest.write_text(
                json.dumps(first) + "\n" + json.dumps(second) + "\n",
                encoding="utf-8",
            )

            self._assert_train_manifests_rejected(
                root,
                train_manifest,
                val_manifest,
                r"formal-train.*session_contract_path.*same canonical contract",
            )

    def test_missing_session_contract_fails_closed_before_split_output(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifests = []
            for index in range(5):
                manifest, session_path = _write_session(root, f"formal-{index}")
                manifests.append(manifest)
                if index == 0:
                    session_path.unlink()
            output_dir = root / "splits"
            argv = ["--output-dir", str(output_dir)]
            for manifest in manifests:
                argv.extend(("--manifest", str(manifest)))
            errors = io.StringIO()

            with redirect_stderr(errors):
                result = split_dataset_main(argv)

            self.assertEqual(result, 2)
            self.assertRegex(
                errors.getvalue(),
                r"formal-0.*session_contract.*actual=<missing>",
            )
            self.assertFalse(output_dir.exists())

    def test_missing_session_contract_fails_closed_before_train_dataloader(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            train_manifest, train_session = _write_session(root, "formal-train")
            val_manifest, _ = _write_session(root, "formal-val")
            train_session.unlink()
            output_dir = root / "artifacts"
            errors = io.StringIO()

            with mock.patch("npu.quality_gates.validate_capture_records"), mock.patch(
                "torch.utils.data.DataLoader",
                side_effect=RuntimeError("DataLoader was constructed"),
            ), redirect_stderr(errors):
                result = train_main(
                    [
                        "--config",
                        str(DEFAULT_CONFIG_PATH),
                        "--train-manifest",
                        str(train_manifest),
                        "--val-manifest",
                        str(val_manifest),
                        "--output-dir",
                        str(output_dir),
                        "--device",
                        "cpu",
                        "--epochs",
                        "1",
                    ]
                )

            self.assertEqual(result, 2)
            self.assertRegex(
                errors.getvalue(),
                r"formal-train.*session_contract.*actual=<missing>",
            )
            self.assertNotIn("DataLoader was constructed", errors.getvalue())
            self.assertFalse(output_dir.exists())


if __name__ == "__main__":
    unittest.main()
