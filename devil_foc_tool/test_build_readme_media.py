"""Offline checks for the README media exporter; no transport is initialized."""

import csv
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import build_readme_media as media


class ImportRecordsTests(unittest.TestCase):
    def test_import_preserves_values_provenance_and_lf(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source, output = root / "source", root / "output"
            source.mkdir()
            sample = {field: 0 for field in media.FIELDS}
            sample.update(t=0.125, angle_mech=1.25, speed=-0.375, iq_a=0.0625)
            report = dict(completed=True, samples=[sample], info=dict(fw="1.9.0"))
            raw = json.dumps(report).encode("utf-8")
            for _name, filename, _title in media.RECORDS:
                (source / (filename + ".json")).write_bytes(raw)
            media.import_records(source, output)
            manifest_bytes = (output / "data/sources.json").read_bytes()
            self.assertNotIn(b"\r", manifest_bytes)
            manifest = json.loads(manifest_bytes)
            self.assertEqual(len(manifest), len(media.RECORDS))
            for entry in manifest:
                self.assertEqual(entry["source_sha256"], hashlib.sha256(raw).hexdigest())
                self.assertEqual(entry["info"], report["info"])
                self.assertEqual(entry["rows"], 1)
                path = output / "data" / entry["file"]
                self.assertNotIn(b"\r", path.read_bytes())
                with path.open(encoding="utf-8", newline="") as stream:
                    rows = list(csv.DictReader(stream))
                self.assertEqual(len(rows), 1)
                self.assertEqual({key: float(value) for key, value in rows[0].items()}, sample)

    def test_incomplete_recording_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            filename = media.RECORDS[0][1] + ".json"
            (root / filename).write_text('{"completed": false}', encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "Incomplete recording"):
                media.import_records(root, root / "output")


class ModeRenderingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = media.QApplication.instance() or media.QApplication([])
        media.theme.apply(cls.app)

    def test_every_frame_retains_source_and_offline_label(self):
        for mode in range(6):
            with self.subTest(mode=mode):
                frames = []

                def inspect_frame(app, view, _folder, index):
                    app.processEvents()
                    snapshot = view.current_snapshot()
                    self.assertEqual(snapshot["source"], 0, index)
                    self.assertFalse(snapshot["stale"], index)
                    self.assertIn("离线演示", view.source_badge.text())
                    frames.append(index)

                with patch.object(media, "save_frame", inspect_frame):
                    media.render_mode(self.app, str(mode), mode, Path("."))
                self.assertEqual(frames, list(range(40)))


if __name__ == "__main__":
    unittest.main()
