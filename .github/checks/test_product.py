"""Product checks that complement the reusable build workflow."""

import json
import os
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
TEMPLATE = Path(os.environ.get("CI_TEMPLATE_DIR", ROOT / "build/ci-template"))


def matrix(surface):
    output = subprocess.check_output([
        sys.executable, str(TEMPLATE / "ci/discover_examples.py"),
        "--repo", str(ROOT), "--surface", surface, "--selector", "all",
    ], text=True)
    return json.loads(output)["include"]


class ProductTests(unittest.TestCase):
    def test_full_matrix(self):
        projects = matrix("esp-idf")
        self.assertEqual(7, len(projects))
        self.assertEqual(7, len({item["path"] for item in projects}))
        sketches = matrix("arduino")
        self.assertEqual(23, len(sketches))
        names = {item["name"] for item in sketches}
        self.assertEqual(len(names), len(sketches), "duplicate firmware archive names")
        for revision, count in (("V1", 14), ("V2", 9)):
            self.assertEqual(count, sum(name.startswith(revision + "_") for name in names))
        for item in sketches:
            self.assertEqual(item["ino"], item["name"] + ".ino")

    def test_board_selection_and_shared_display_routing(self):
        projects = matrix("esp-idf")
        self.assertEqual({"esp32_c6_touch_amoled_1_8"}, {item.get("board") for item in projects})
        for item in projects:
            manifest = ROOT / item["path"] / "main/idf_component.yml"
            self.assertIn('waveshare/waveshare_boards: "0.4.1"', manifest.read_text(encoding="utf-8"))

        with tempfile.TemporaryDirectory() as tmp:
            changes = Path(tmp) / "changed.txt"
            changes.write_text("examples/esp-idf/common/example_display.c\n", encoding="utf-8")
            result = subprocess.check_output([
                sys.executable, str(TEMPLATE / "ci/classify_changes.py"),
                "--repo", str(ROOT), "--changed-files-from", str(changes),
            ], text=True)
        route = json.loads(result)
        self.assertEqual("all", route["esp_idf"]["mode"])
        self.assertEqual("none", route["arduino"]["mode"])

    def test_relative_component_override_paths_exist(self) -> None:
        """Every relative Component Manager override stays within this checkout."""
        override_path = re.compile(r"^\s*override_path:\s*[\"']?([^\"'#\s]+)")
        missing: list[str] = []
        for example in matrix("esp-idf"):
            project = ROOT / example["path"]
            for manifest in project.rglob("idf_component.yml"):
                for line_number, line in enumerate(manifest.read_text(encoding="utf-8").splitlines(), 1):
                    match = override_path.match(line)
                    if match:
                        value = Path(match.group(1))
                        target = (manifest.parent / value).resolve()
                        if value.is_absolute() or not target.is_relative_to(ROOT) or not target.exists():
                            missing.append(f"{manifest.relative_to(ROOT)}:{line_number}: {value}")
        self.assertEqual([], missing, "invalid relative override_path targets:\n" + "\n".join(missing))

    def test_test_app_component_paths_are_compatible_and_fail_fast(self) -> None:
        cmake = (ROOT / "examples/esp-idf/03_esp-brookesia/components/brookesia_core/test_apps/CMakeLists.txt").read_text(encoding="utf-8")
        self.assertIn('set(test_app_components "$ENV{IDF_PATH}/tools/test_apps/components")', cmake)
        self.assertIn('set(legacy_test_app_components "$ENV{IDF_PATH}/tools/unit-test-app/components")', cmake)
        self.assertIn('if(EXISTS "${test_app_components}")', cmake)
        self.assertIn('elseif(EXISTS "${legacy_test_app_components}")', cmake)
        self.assertIn('message(FATAL_ERROR', cmake)
