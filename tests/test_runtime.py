import unittest
from unittest.mock import patch

from opendm import concurrency, system


class TestRuntime(unittest.TestCase):
    def test_parallel_retry(self):
        seen = []
        def work(x):
            seen.append(x)
            if x % 2 == 0 and seen.count(x) == 1:
                raise RuntimeError('retry')
        concurrency.parallel_map(work, range(10), max_workers=2)
        self.assertCountEqual(seen, list(range(10)) + list(range(0, 10, 2)))
        with self.assertRaises(ValueError):
            concurrency.parallel_map(int, ['x'] * 10, max_workers=2, single_thread_fallback=False)

    def test_signal_status(self):
        import io
        with patch.object(system.subprocess, "Popen") as proc:
            proc.return_value.stdout = io.BytesIO(b"binary \xff")
            proc.return_value.wait.return_value = -9
            with self.assertRaises(system.SubprocessException) as ctx:
                system.run("test", quiet=True)
            self.assertEqual(ctx.exception.errorCode, 137)
