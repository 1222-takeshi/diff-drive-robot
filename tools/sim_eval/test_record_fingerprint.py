import hashlib
import io
import json
import os
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from tools.sim_eval import record_fingerprint


class RecordFingerprintTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.record = self.base / "record"
        self.record.mkdir()
        self.output = self.base / "fingerprint.json"

    def run_cli(self, command, *args, record=None, status=0):
        stdout, stderr = io.StringIO(), io.StringIO()
        with redirect_stdout(stdout), redirect_stderr(stderr):
            code = record_fingerprint.main([command, str(record or self.record), *map(str, args)])
        self.assertEqual(code, status, stderr.getvalue())
        if status == 2:
            self.assertTrue(stderr.getvalue())
            self.assertEqual(stdout.getvalue(), "")
        return stdout.getvalue()

    def create(self, output=None, **kwargs):
        self.run_cli("create", "--out", output or self.output, **kwargs)

    def test_deterministic_nested_and_large_files(self):
        (self.record / "a").mkdir()
        (self.record / "empty").mkdir()
        large = b"x" * (1024 * 1024) + b"tail"
        (self.record / "z").write_bytes(large)
        (self.record / "a" / "file").write_bytes(b"abc")
        self.create()
        another = self.base / "another.json"
        self.create(another)
        self.assertEqual(self.output.read_bytes(), another.read_bytes())
        raw = self.output.read_text(encoding="utf-8")
        self.assertNotIn(str(self.record), raw)
        self.assertEqual(json.loads(raw)["entries"], [
            {"path": "a/file", "type": "file", "size": 3, "sha256": hashlib.sha256(b"abc").hexdigest()},
            {"path": "z", "type": "file", "size": len(large), "sha256": hashlib.sha256(large).hexdigest()},
        ])

    def test_symlinks_and_output_safety(self):
        alias = self.base / "alias"
        alias.symlink_to(self.record, target_is_directory=True)
        (self.record / "link").symlink_to("../missing")
        (self.record / "loop").symlink_to(".")
        self.create(record=alias, status=2)
        for output in (self.record, self.record / "out.json", alias / "out.json"):
            self.create(output, status=2)
        self.create(self.base / "out.json", record=self.record / "..", status=2)
        self.assertFalse((self.base / "out.json").exists())
        self.assertFalse((self.record / "out.json").exists())
        self.create()
        original = self.output.read_bytes()
        self.create(status=2)
        self.assertEqual(self.output.read_bytes(), original)
        self.assertEqual(json.loads(original)["entries"], [
            {"path": "link", "type": "symlink", "target": "../missing"},
            {"path": "loop", "type": "symlink", "target": "."},
        ])

    def test_record_moved_into_output_parent_during_scan(self):
        moved = self.base / "moved"
        moved.mkdir()
        (self.record / "entry").write_bytes(b"x")
        original = hashlib.sha256

        def move_during_hash():
            self.record.rename(moved)
            return original()

        with patch.object(record_fingerprint.hashlib, "sha256", side_effect=move_during_hash):
            self.create(moved / "fingerprint.json", status=2)
        self.assertFalse((moved / "fingerprint.json").exists())

    def test_compare(self):
        for name in ("remove", "change"):
            (self.record / name).write_bytes(b"x")
        self.create()
        self.assertEqual(json.loads(self.run_cli("compare", self.output)),
                         {"added": [], "removed": [], "changed": []})
        (self.record / "remove").unlink()
        (self.record / "add").touch()
        (self.record / "change").write_bytes(b"y")
        diff = json.loads(self.run_cli("compare", self.output, status=1))
        self.assertEqual(diff["added"], ["add"])
        self.assertEqual(diff["removed"], ["remove"])
        self.assertEqual(diff["changed"], [{
            "path": "change",
            **{key: {"path": "change", "type": "file", "size": 1,
                     "sha256": hashlib.sha256(data).hexdigest()}
               for key, data in (("fingerprint", b"x"), ("current", b"y"))},
        }])

    def test_reject_invalid_fingerprints(self):
        self.create()
        valid = json.loads(self.output.read_bytes())
        entry = {"path": "link", "type": "symlink", "target": "file"}
        for update in ({"kind": "other"}, {"version": True}, {"algorithm": "md5"},
                       {"entries": [entry, entry]}, {"entries": [None]},
                       *({"entries": [dict(entry, path=path)]}
                         for path in ("/file", "../file", "a/../file"))):
            with self.subTest(update=update):
                self.output.write_text(json.dumps(dict(valid, **update)), encoding="utf-8")
                self.run_cli("compare", self.output, status=2)

    def test_special_file_and_concurrent_change(self):
        path = self.record / "entry"
        os.mkfifo(path)
        self.create(status=2)
        path.unlink()
        path.write_bytes(b"x")
        original = hashlib.sha256

        def change_during_hash():
            path.write_bytes(b"longer")
            return original()

        with patch.object(record_fingerprint.hashlib, "sha256", side_effect=change_during_hash):
            self.create(status=2)
        self.assertFalse(self.output.exists())
