import ast
import ctypes as ct
import re
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import patch

import wmx3c as wmx

ROOT = Path(__file__).resolve().parents[1]


class Contract(unittest.TestCase):
    def test_layout(self):
        self.assertEqual(wmx.abi_version(), 1)
        self.assertEqual(ct.sizeof(wmx.Profile), 24)
        self.assertEqual(ct.sizeof(wmx.Status), 24)
        self.assertEqual(ct.sizeof(wmx.AxisStatus), 96)
        self.assertEqual(ct.sizeof(wmx.LogSample), 48)
        self.assertEqual(wmx.AxisStatus.servo_on.offset, 44)
        self.assertEqual(wmx.AxisStatus.motion_paused.offset, 92)
        self.assertEqual(wmx.LogSample.op_state.offset, 40)

    def test_coverage(self):
        header = (ROOT / "../../include/wmx3c.h").read_text(encoding="utf-8")
        names = re.findall(r"WMX3C_CALL\s+wmx3c_(\w+)\s*\(", header)
        self.assertGreaterEqual(len(names), 29)
        tree = ast.parse((ROOT / "examples/all_apis.py").read_text(encoding="utf-8"))
        used = {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
        # Device and recording acquire/release their handles at scope boundaries.
        aliases = {"open": "Device", "close": "Device", "log_start": "recording",
                   "log_close": "recording", "log_stop": "stop", "log_read": "batches"}
        for name in names:
            function = getattr(wmx._lib, "wmx3c_" + name)
            self.assertIsNotNone(function.argtypes)
            self.assertIn(aliases.get(name, name), used)

    def test_invalid_arguments(self):
        with self.assertRaises(wmx.WmxError) as error:
            wmx.Device("")
        self.assertEqual(error.exception.code, -1)
        self.assertIn(wmx.error_message(-1), str(error.exception))
        with self.assertRaises(ValueError):
            wmx.Device("bad\0path")
        with self.assertRaises(TypeError):
            wmx.Device("unused", allow_hardware="false")
        with self.assertRaises(ValueError):
            wmx.Device("unused", 2**32 + 1)

    def test_ownership(self):
        def opened(path, flags, timeout, out):
            ct.cast(out, ct.POINTER(ct.c_void_p))[0] = 42
            return 0

        with patch.object(wmx._lib, "wmx3c_open", opened), \
             patch.object(wmx._lib, "wmx3c_close", return_value=-5) as close:
            with self.assertRaises(wmx.WmxError):
                with wmx.Device("mock") as dev:
                    with ThreadPoolExecutor(1) as pool:
                        with self.assertRaises(RuntimeError):
                            pool.submit(dev.close).result()
                    with self.assertRaises(ValueError):
                        dev.write_output_byte(0, 256)
            dev.close()
            close.assert_called_once_with(42)
            with self.assertRaises(RuntimeError):
                dev.get_status()
