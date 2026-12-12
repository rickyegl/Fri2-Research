"""Check Colab bootstrap and archive recovery without a live session."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile
from train import colab_runtime as runtime


class ColabRuntime(unittest.TestCase):
    def test_bootstrap(self):
        with patch.object(runtime.importlib.util,'find_spec',return_value=True):
            self.assertEqual(runtime.environment('env'),[sys.executable,'-m','venv','env'])
        with patch.object(runtime.importlib.util,'find_spec',return_value=None):
            with patch.object(runtime.shutil,'which',return_value='/bin/uv'):
                self.assertEqual(runtime.environment('env'),
                                 ['uv','venv','--seed','--python',sys.executable,'env'])
            with patch.object(runtime.shutil,'which',return_value=None):
                cmd=runtime.environment('env')
                self.assertIn('--without-pip',cmd[2])
                self.assertIn('--python',cmd[2])
                compile(cmd[2],'pip-fallback','exec')

    def test_recovery_is_incomplete(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'out'
            archive=Path(tmp)/'results.zip'
            (out/'training').mkdir(parents=True)
            (out/'training/checkpoint.npz').write_bytes(b'checkpoint')
            (out/'training/checkpoint.tmp').write_bytes(b'partial write')
            runtime.recovery(out,archive,dict(complete=True,source='local'))
            with zipfile.ZipFile(archive) as z:
                self.assertFalse(json.loads(z.read('status.json'))['complete'])
                self.assertEqual(z.read('training/checkpoint.npz'),b'checkpoint')
                self.assertNotIn('training/checkpoint.tmp',z.namelist())
            (out/'training/checkpoint.tmp').unlink()
            (out/'status.json').write_text('{"complete": true}')
            runtime.publish(out,archive)
            with zipfile.ZipFile(archive) as z:
                self.assertTrue(json.loads(z.read('status.json'))['complete'])
                self.assertIsNone(z.testzip())
