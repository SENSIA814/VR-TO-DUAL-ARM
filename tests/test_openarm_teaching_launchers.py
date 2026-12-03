"""Each operator shortcut must select its own backend and preserve --simulate."""
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path


class TeachingLauncherTests(unittest.TestCase):
    def test_each_entry_dispatches_exactly_its_own_mode(self):
        root = Path(__file__).resolve().parents[1]
        record = '启动机械臂重力拖动.sh'
        execute = '启动机械臂Pinocchio规划.sh'
        entries = {
            '启动单点示教录制.sh': (record, []),
            '启动连续示教录制.sh': (record, ['--continuous']),
            '启动单点示教执行.sh': (execute, ['--gravity']),
            '启动连续示教执行.sh': (execute, ['--gravity', '--continuous-playback']),
        }
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for backend in (record, execute):
                (folder / backend).write_text('echo "${0##*/}"; for arg do echo "$arg"; done\n')
            for name, (backend, flags) in entries.items():
                entry = shutil.copy2(root / name, folder / name)
                for options in ([], ['--simulate']):
                    with self.subTest(entry=name, options=options):
                        run = subprocess.run([entry, *options], capture_output=True, text=True, check=True)
                        self.assertEqual(run.stdout.splitlines(), [backend, *flags, *options])
                rejected = subprocess.run([entry, '--vr'], capture_output=True)
                self.assertEqual(rejected.returncode, 2)
                self.assertFalse(rejected.stdout)
