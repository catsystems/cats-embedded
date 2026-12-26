# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import releases


class ReleaseChecks(unittest.TestCase):
    def test_public_assets_and_aliases(self):
        rows = releases.references()
        v302, = [r for r in rows if r["version"] == "3.0.2"]
        self.assertIn("2026.12", v302["tags"])
        self.assertIn("v3.0.2", v302["tags"])
        self.assertEqual(v302["size"], 234776)
        self.assertEqual(v302["sha256"], "9edbaf02d7bc24ca85a0047e8ae0888b4b177693cbc05dcc0686d1b86cf5329a")
        self.assertTrue(any(r["version"] == "3.0.0-RC2" and r["prerelease"] for r in rows))
        self.assertEqual(len(rows), len({r["sha256"] for r in rows}))

    def test_exact_bytes_required(self):
        image = b"reference"
        row = dict(size=len(image), sha256=hashlib.sha256(image).hexdigest())
        with patch.object(releases, "references", return_value=[row]):
            self.assertTrue(releases.compare(image)[0]["matches"])
            for candidate in [image[:-1], image + b"\xff", b"R" + image[1:]]:
                result = releases.compare(candidate)[0]
                self.assertFalse(result["matches"])
                self.assertEqual(result["delta"], len(candidate) - len(image))
            row["size"] += 1
            self.assertFalse(releases.compare(image)[0]["matches"])

    def test_reject_empty_invalid_and_duplicate_manifest(self):
        original = json.loads(releases.MANIFEST.read_bytes())["images"][0]
        with tempfile.TemporaryDirectory() as tmp:
            manifest = Path(tmp) / "releases.json"
            for images in [[], [dict(original, sha256="bad")], [original, original]]:
                manifest.write_text(json.dumps(dict(images=images)))
                with patch.object(releases, "MANIFEST", manifest), self.assertRaises(ValueError):
                    releases.compare(b"image")


if __name__ == "__main__":
    unittest.main()
