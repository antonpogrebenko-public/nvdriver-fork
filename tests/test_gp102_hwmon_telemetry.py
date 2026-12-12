"""Builds and runs the hwmon host fixture (tests/hwmon-mock/fixture.c).

The fixture includes the real kernel-open/nvidia/hwmon_adapter.c, so the GP10x
telemetry publisher is tested as compiled, with hwmon enabled and disabled.
"""

from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class HwmonFixtureTests(unittest.TestCase):
    def run_fixture(self, config_hwmon):
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "hwmon-fixture"
            subprocess.run(["cc", "-std=gnu11", f"-DCONFIG_HWMON={config_hwmon}",
                            f"-I{ROOT / 'tests/hwmon-mock'}",
                            str(ROOT / "tests/hwmon-mock/fixture.c"), "-o", str(binary)],
                           check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True)
        failed = [line for line in result.stdout.splitlines() if line.startswith("FAIL")]
        self.assertEqual((result.returncode, failed), (0, []))

    def test_fixture_passes_with_hwmon_enabled(self):
        self.run_fixture(1)

    def test_fixture_passes_with_hwmon_disabled(self):
        self.run_fixture(0)


if __name__ == "__main__":
    unittest.main()
