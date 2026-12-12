import unittest
import weakref
from threading import current_thread
from unittest.mock import Mock, patch

from opendm import concurrency, system
from stages import odm_app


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
        for status, expected in ((-9, 137), (-15, 143), (143, 143)):
            with self.subTest(status=status), patch.object(system.subprocess, "Popen") as proc:
                proc.return_value.stdout = io.BytesIO(b"binary \xff")
                proc.return_value.wait.return_value = status
                with self.assertRaises(system.SubprocessException) as ctx:
                    system.run("test", quiet=True)
                self.assertEqual(ctx.exception.errorCode, expected)

    def test_worker_temporaries_released_before_retries(self):
        class Buffer:
            pass

        refs = []
        caller = current_thread()
        retried = []

        def process(item):
            if current_thread() is caller:
                self.assertTrue(all(ref() is None for ref in refs))
                retried.append(item)
                return
            image = Buffer()
            refs.append(weakref.ref(image))
            if item % 2:
                raise MemoryError("retry")
            return image

        concurrency.parallel_map(process, iter(range(8)), max_workers=2)
        self.assertEqual(len(refs), 8)
        self.assertEqual(retried, [1, 3, 5, 7])

    def test_cancellation_is_reported_without_retry(self):
        app = odm_app.ODMApp.__new__(odm_app.ODMApp)
        for code, signal_name in ((143, "SIGTERM"), (130, "SIGINT")):
            with self.subTest(code=code), patch.object(odm_app.log, "logger") as logger, \
                    patch.object(odm_app.log, "ODM_ERROR") as error:
                app.first_stage = Mock()
                app.first_stage.run.side_effect = system.SubprocessException("interrupted", code)
                self.assertEqual(app.execute(), code)
                app.first_stage.run.assert_called_once()
                self.assertIn(signal_name, error.call_args.args[0])
                self.assertEqual(logger.log_json_stage_error.call_args.args[1], code)
                logger.close.assert_called_once()
