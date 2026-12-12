"""Host checks for GP107 CUDA control capture argument and empty-log handling."""
import importlib.util
import io
import json
import os
from contextlib import redirect_stderr
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

SCRIPT = Path(__file__).resolve().parents[1] / "hardware" / "gp107_cuda_controls.py"
SUCCESS = "GPU returned 42 (expected 42)"
PAYLOAD = r"\x01\x02\x03\x04\x05\x06\x07\x08"
EMPTY_LOG = f"attached\n{SUCCESS}\n"
NONEMPTY_LOG = (
    EMPTY_LOG
    + f"gp107-control request 7 0x2080200a group=0 {PAYLOAD}\n"
    + f"gp107-control reply 7 0x2080200a 0 0x0 {PAYLOAD}\n"
)


def load_controls():
    spec = importlib.util.spec_from_file_location("gp107_cuda_controls", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class _Finished:
    def __init__(self, returncode=0):
        self.returncode = returncode
        self.pid = 1

    def wait(self, timeout=None):
        return self.returncode


def popen_writing(text, returncode=0):
    def popen(argv, stdout=None, stderr=None, start_new_session=None):
        stdout.write(text)
        return _Finished(returncode)

    return popen


def run_main(module, argv):
    stderr = io.StringIO()
    code = 0
    with mock.patch.object(sys, "argv", argv), redirect_stderr(stderr):
        try:
            module.main()
        except SystemExit as exc:
            code = exc.code
    return code, stderr.getvalue()


class Gp107CudaControlsTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_controls()

    def test_capture_rejects_log_and_output_that_resolve_to_the_same_path(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            log = root / "trace.log"
            log.write_text("raw-log-keep\n")
            alias = root / "alias.log"
            alias.symlink_to(log.name)
            missing = root / "missing.log"
            cases = {
                "same": (str(log), str(log), None),
                "relative": ("trace.log", str(log.resolve()), root),
                "symlink": (str(alias), str(log), None),
                "missing": (str(missing), str(missing), None),
            }
            for name, (left, right, cwd) in cases.items():
                with self.subTest(name=name):
                    if name != "missing":
                        log.write_text("raw-log-keep\n")
                    argv = [str(SCRIPT), "capture", "--log", left, right, "--", "true"]
                    popen = mock.Mock(side_effect=popen_writing(NONEMPTY_LOG))
                    previous = os.getcwd()
                    if cwd is not None:
                        os.chdir(cwd)
                    try:
                        with mock.patch.object(self.mod.subprocess, "Popen", popen):
                            code, stderr = run_main(self.mod, argv)
                    finally:
                        os.chdir(previous)
                    self.assertEqual(code, 2, stderr)
                    self.assertIn("same path", stderr)
                    self.assertIn(str(log.resolve() if name != "missing" else missing.resolve()), stderr)
                    popen.assert_not_called()
                    if name == "missing":
                        self.assertFalse(missing.exists())
                    else:
                        self.assertEqual(log.read_text(), "raw-log-keep\n")

    def test_distinct_log_and_output_still_reach_capture(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            seen = []

            def capture(args):
                seen.append((args.log, args.output, args.comm))

            argv = [
                str(SCRIPT), "capture", "--comm", "gp107-clock",
                "--log", str(root / "trace.log"), str(root / "out.json"),
                "--", "true",
            ]
            with mock.patch.object(self.mod, "capture", capture):
                code, stderr = run_main(self.mod, argv)
            self.assertEqual(code, 0, stderr)
            self.assertEqual(
                seen, [(root / "trace.log", root / "out.json", "gp107-clock")],
            )

    def test_empty_capture_exits_nonzero_names_comm_and_keeps_the_log(self):
        cases = (
            ("default", [], "cuda-smoke"),
            ("explicit", ["--comm", "gp107-clock"], "gp107-clock"),
        )
        for name, extra, comm in cases:
            with self.subTest(name=name):
                with tempfile.TemporaryDirectory() as tmp:
                    root = Path(tmp)
                    log = root / "trace.log"
                    output = root / "out.json"
                    output.write_text("previous\n")
                    argv = [
                        str(SCRIPT), "capture", *extra,
                        "--log", str(log), str(output),
                        "--", "/tmp/gp107-clock",
                    ]
                    with mock.patch.object(
                        self.mod.subprocess, "Popen", popen_writing(EMPTY_LOG),
                    ):
                        code, stderr = run_main(self.mod, argv)
                    self.assertEqual(code, 1, stderr)
                    self.assertIn(f"--comm {comm}", stderr)
                    self.assertEqual(log.read_text(), EMPTY_LOG)
                    self.assertFalse(output.exists())

    def test_capture_with_records_still_writes_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            log = root / "trace.log"
            output = root / "out.json"
            argv = [
                str(SCRIPT), "capture", "--comm", "gp107-clock",
                "--log", str(log), str(output), "--", "true",
            ]
            with mock.patch.object(
                self.mod.subprocess, "Popen", popen_writing(NONEMPTY_LOG),
            ):
                code, stderr = run_main(self.mod, argv)
            self.assertEqual(code, 0, stderr)
            self.assertEqual(log.read_text(), NONEMPTY_LOG)
            records = json.loads(output.read_text())
            self.assertEqual(records["0x2080200a"][0]["request"], "0102030405060708")
            self.assertEqual(records["0x2080200a"][0]["result"], 0)


if __name__ == "__main__":
    unittest.main()
