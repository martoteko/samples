import ctypes as ct
import unittest
from unittest.mock import patch

import wmx3c as wmx


class RecordingTests(unittest.TestCase):
    def setUp(self):
        def opened(path, flags, timeout, out):
            ct.cast(out, ct.POINTER(ct.c_void_p))[0] = 42
            return 0

        mock = patch.object(wmx, "_lib")
        self.lib = mock.start()
        self.addCleanup(mock.stop)
        self.lib.wmx3c_open.side_effect = opened
        self.lib.wmx3c_error_message.return_value = -1
        for name in ("close", "log_start", "log_stop", "log_close", "stop_communication"):
            getattr(self.lib, "wmx3c_" + name).return_value = 0
        self.dev = wmx.Device("mock")
        self.addCleanup(self.dev.close)

    def test_wait(self):
        self.lib.wmx3c_wait.side_effect = [wmx.WAIT_TIMEOUT, 0, -1]
        self.assertFalse(self.dev.wait_for_idle(1))
        self.assertTrue(self.dev.wait_for_idle(1))
        with self.assertRaises(wmx.WmxError) as exc:
            self.dev.wait_for_idle(1)
        self.assertEqual(exc.exception.code, -1)

    def test_read_after_stop_and_overflow(self):
        sample = wmx.LogSample(cycle=15)
        with self.dev.recording(0, 1) as log, patch.object(self.dev, "log_read") as read:
            read.side_effect = [wmx.LogBatch([], False), wmx.LogBatch([sample], False),
                                wmx.LogBatch([], False), wmx.LogBatch([], True)]
            self.assertEqual(list(log.batches()), [])
            log.stop()
            self.assertEqual(list(log.batches()), [[sample]])
            with self.assertRaises(wmx.LogOverflowError):
                list(log.batches())
        self.lib.wmx3c_log_close.assert_called_once()

    def test_stale_iterator_cannot_read_next_log(self):
        with self.dev.recording(0, 1) as old:
            it = old.batches()
        with self.dev.recording(0, 1):
            old.close()
            with self.assertRaises(RuntimeError):
                next(it)
            self.lib.wmx3c_log_read.assert_not_called()
            self.lib.wmx3c_log_close.assert_called_once()
        self.assertEqual(self.lib.wmx3c_log_close.call_count, 2)

    def test_failed_start_leaves_active_log_intact(self):
        self.lib.wmx3c_log_start.side_effect = [0, -3]
        with self.dev.recording(0, 1) as active:
            with self.assertRaises(wmx.WmxError), self.dev.recording(0, 1):
                self.fail("unexpected second log")
            active.stop()
        self.lib.wmx3c_log_close.assert_called_once()

    def test_shutdown_invalidates_log(self):
        with self.dev.recording(0, 1):
            self.dev.stop_communication()
        self.lib.wmx3c_log_close.assert_not_called()

    def test_exception_chain(self):
        self.lib.wmx3c_log_close.return_value = -3
        self.lib.wmx3c_close.return_value = -5
        body = ValueError("consumer failed")
        with self.assertRaises(wmx.WmxError) as exc:
            with self.dev, self.dev.recording(0, 1):
                raise body
        self.assertEqual(exc.exception.code, -5)
        self.assertEqual(exc.exception.__context__.code, -3)
        self.assertIs(exc.exception.__context__.__context__, body)
