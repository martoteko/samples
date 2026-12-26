"""Thread-bound Python interface to WMX3 C ABI v1. Timeouts use milliseconds."""

from collections.abc import Iterator
import ctypes as ct
import os
from pathlib import Path
import threading
from typing import NamedTuple

ABI_VERSION = 1
WAIT_TIMEOUT = 65616
ENGINE_COMMUNICATING = 2
AXIS_IDLE = 0


def _load():
    windows = os.name == "nt"
    name = "wmx3c.dll" if windows else "libwmx3c.so.1"
    directory = os.environ.get("WMX3C_LIB_DIR")
    if directory:
        return ct.CDLL(str(Path(directory).resolve() / name))
    source = Path(__file__).resolve().parent
    build = source.parent.parent / "build"
    local = (build / "Release" if windows else build) / name
    if source.name == "python" and source.parent.name == "bindings" and local.exists():
        return ct.CDLL(str(local))
    return ct.CDLL(name)


_lib = _load()


def abi_version() -> int:
    return _lib.wmx3c_abi_version()


_lib.wmx3c_abi_version.argtypes = []
_lib.wmx3c_abi_version.restype = ct.c_uint32
if abi_version() != ABI_VERSION:
    raise ImportError(f"expected wmx3c ABI {ABI_VERSION}, loaded {abi_version()}")


class Profile(ct.Structure):
    _fields_ = [
        ("velocity", ct.c_double),
        ("acceleration", ct.c_double),
        ("deceleration", ct.c_double),
    ]


class Status(ct.Structure):
    _fields_ = [
        ("cycle", ct.c_int64),
        ("cycle_time_ms", ct.c_double),
        ("engine_state", ct.c_int32),
        ("emergency_stop", ct.c_uint32),
    ]


class AxisStatus(ct.Structure):
    _fields_ = [
        ("command_position", ct.c_double),
        ("actual_position", ct.c_double),
        ("command_velocity", ct.c_double),
        ("actual_velocity", ct.c_double),
        ("op_state", ct.c_int32),
        ("detail_op_state", ct.c_int32),
        ("amp_alarm_code", ct.c_int32),
        ("servo_on", ct.c_uint32),
        ("servo_offline", ct.c_uint32),
        ("amp_alarm", ct.c_uint32),
        ("following_error_alarm", ct.c_uint32),
        ("encoder_delta_overflow_alarm", ct.c_uint32),
        ("home_state", ct.c_int32),
        ("home_error", ct.c_int32),
        ("home_done", ct.c_uint32),
        ("in_position", ct.c_uint32),
        ("command_distribution_end", ct.c_uint32),
        ("position_set", ct.c_uint32),
        ("motion_complete", ct.c_uint32),
        ("motion_paused", ct.c_uint32),
    ]


class LogSample(ct.Structure):
    _fields_ = [
        ("cycle", ct.c_int64),
        ("command_position", ct.c_double),
        ("actual_position", ct.c_double),
        ("command_velocity", ct.c_double),
        ("actual_velocity", ct.c_double),
        ("op_state", ct.c_int32),
        ("detail_op_state", ct.c_int32),
    ]


def _bind(function, *args):
    function.argtypes = args
    function.restype = ct.c_int32


_bind(_lib.wmx3c_error_message, ct.c_int32, ct.POINTER(ct.c_char), ct.c_uint32)
_bind(_lib.wmx3c_open, ct.c_char_p, ct.c_uint32, ct.c_uint32, ct.POINTER(ct.c_void_p))
_bind(_lib.wmx3c_close, ct.c_void_p)
_bind(_lib.wmx3c_start_communication, ct.c_void_p, ct.c_uint32)
_bind(_lib.wmx3c_stop_communication, ct.c_void_p, ct.c_uint32)
_bind(_lib.wmx3c_get_status,
      ct.c_void_p, ct.POINTER(Status), ct.POINTER(ct.c_uint32), ct.c_uint32, ct.POINTER(AxisStatus))
_bind(_lib.wmx3c_get_axis_status, ct.c_void_p, ct.c_uint32, ct.POINTER(AxisStatus))
_bind(_lib.wmx3c_set_servo, ct.c_void_p, ct.c_uint32, ct.c_uint32, ct.c_uint32)
_bind(_lib.wmx3c_clear_axis_alarm, ct.c_void_p, ct.c_uint32)
_bind(_lib.wmx3c_clear_amp_alarm, ct.c_void_p, ct.c_uint32)
_bind(_lib.wmx3c_home, ct.c_void_p, ct.c_uint32)
_bind(_lib.wmx3c_move_absolute, ct.c_void_p, ct.c_uint32, ct.c_double, ct.POINTER(Profile))
_bind(_lib.wmx3c_move_relative, ct.c_void_p, ct.c_uint32, ct.c_double, ct.POINTER(Profile))
_bind(_lib.wmx3c_jog, ct.c_void_p, ct.c_uint32, ct.POINTER(Profile))
_bind(_lib.wmx3c_pause, ct.c_void_p, ct.c_uint32)
_bind(_lib.wmx3c_resume, ct.c_void_p, ct.c_uint32)
_bind(_lib.wmx3c_stop, ct.c_void_p, ct.c_uint32)
_bind(_lib.wmx3c_wait, ct.c_void_p, ct.c_uint32, ct.c_uint32)
_bind(_lib.wmx3c_read_input_bit, ct.c_void_p, ct.c_uint32, ct.c_uint32, ct.POINTER(ct.c_uint8))
_bind(_lib.wmx3c_read_output_bit, ct.c_void_p, ct.c_uint32, ct.c_uint32, ct.POINTER(ct.c_uint8))
_bind(_lib.wmx3c_write_output_bit, ct.c_void_p, ct.c_uint32, ct.c_uint32, ct.c_uint8)
_bind(_lib.wmx3c_read_input_byte, ct.c_void_p, ct.c_uint32, ct.POINTER(ct.c_uint8))
_bind(_lib.wmx3c_read_output_byte, ct.c_void_p, ct.c_uint32, ct.POINTER(ct.c_uint8))
_bind(_lib.wmx3c_write_output_byte, ct.c_void_p, ct.c_uint32, ct.c_uint8)
_bind(_lib.wmx3c_log_start, ct.c_void_p, ct.c_uint32, ct.c_uint32)
_bind(_lib.wmx3c_log_read,
      ct.c_void_p, ct.POINTER(LogSample), ct.c_uint32, ct.POINTER(ct.c_uint32), ct.POINTER(ct.c_uint32))
_bind(_lib.wmx3c_log_stop, ct.c_void_p)
_bind(_lib.wmx3c_log_close, ct.c_void_p)


def error_message(code: int) -> str:
    if type(code) is not int or not -(2**31) <= code < 2**31:
        raise ValueError("expected a signed 32-bit error code")
    text = ct.create_string_buffer(256)
    if _lib.wmx3c_error_message(code, text, len(text)):
        return f"unknown error {code}"
    return text.value.decode("utf-8", errors="replace")


class WmxError(RuntimeError):
    def __init__(self, code: int):
        self.code = code
        super().__init__(f"wmx3c error {code}: {error_message(code)}")


def _check(code):
    if code:
        raise WmxError(code)


def _uint(value, maximum=0xffffffff):
    # ctypes silently truncates integers outside the destination type.
    if type(value) is not int or not 0 <= value <= maximum:
        raise ValueError(f"expected integer in [0, {maximum}]")
    return value


def _flag(value):
    if type(value) is not bool:
        raise TypeError("expected bool")
    return int(value)


class LogBatch(NamedTuple):
    samples: list[LogSample]
    overflow: bool


class LogOverflowError(RuntimeError):
    """At least one sample was lost while draining the log."""


class Device:
    """Use with Device(path) as dev on a single thread. Simulation by default."""

    def __init__(self, sdk_dir: str | os.PathLike, timeout_ms: int = 5000, *,
                 allow_hardware: bool = False, keep_engine: bool = False):
        path = os.fspath(sdk_dir).encode("utf-8")
        if b"\0" in path:
            raise ValueError("embedded NUL in SDK path")
        flags = _flag(allow_hardware) | (_flag(keep_engine) << 1)
        self._owner = threading.current_thread()
        self._log_token = None
        self._handle = ct.c_void_p()
        _check(_lib.wmx3c_open(path, flags, _uint(timeout_ms), ct.byref(self._handle)))

    def _device(self):
        if threading.current_thread() is not self._owner:
            raise RuntimeError("device belongs to another thread")
        if not self._handle.value:
            raise RuntimeError("device is closed")
        return self._handle

    def __enter__(self):
        self._device()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close()

    def close(self):
        if self._handle.value:
            handle = self._device().value
            self._handle.value = None
            self._log_token = None
            _check(_lib.wmx3c_close(handle))

    def start_communication(self, timeout_ms=5000):
        _check(_lib.wmx3c_start_communication(self._device(), _uint(timeout_ms)))

    def stop_communication(self, timeout_ms=5000):
        _check(_lib.wmx3c_stop_communication(self._device(), _uint(timeout_ms)))
        self._log_token = None

    def get_status(self, axes=()) -> tuple[Status, list[AxisStatus]]:
        """Return engine status and axis snapshots in request order."""
        ids = tuple(_uint(axis) for axis in axes)
        count = _uint(len(ids), 128)
        selection = (ct.c_uint32 * count)(*ids)
        states = (AxisStatus * count)()
        status = Status()
        _check(_lib.wmx3c_get_status(self._device(), ct.byref(status), selection, count, states))
        return status, list(states)

    def get_axis_status(self, axis: int) -> AxisStatus:
        state = AxisStatus()
        _check(_lib.wmx3c_get_axis_status(self._device(), _uint(axis), ct.byref(state)))
        return state

    def set_servo(self, axis, on, timeout_ms=5000):
        _check(_lib.wmx3c_set_servo(self._device(), _uint(axis), _flag(on), _uint(timeout_ms)))

    def move_absolute(self, axis, target, profile: Profile):
        _check(_lib.wmx3c_move_absolute(self._device(), _uint(axis), target, ct.byref(profile)))

    def move_relative(self, axis, distance, profile: Profile):
        _check(_lib.wmx3c_move_relative(self._device(), _uint(axis), distance, ct.byref(profile)))

    def jog(self, axis, profile: Profile):
        _check(_lib.wmx3c_jog(self._device(), _uint(axis), ct.byref(profile)))

    def wait(self, axis, timeout_ms=5000):
        """Wait for Idle. A WAIT_TIMEOUT error leaves motion active."""
        _check(_lib.wmx3c_wait(self._device(), _uint(axis), _uint(timeout_ms)))

    def wait_for_idle(self, axis: int, timeout_ms: int = 5000) -> bool:
        """Return False only on a native wait timeout. Motion continues."""
        try:
            self.wait(axis, timeout_ms)
        except WmxError as exc:
            if exc.code != WAIT_TIMEOUT:
                raise
            return False
        return True

    def clear_axis_alarm(self, axis):
        _check(_lib.wmx3c_clear_axis_alarm(self._device(), _uint(axis)))

    def clear_amp_alarm(self, axis):
        _check(_lib.wmx3c_clear_amp_alarm(self._device(), _uint(axis)))

    def home(self, axis):
        _check(_lib.wmx3c_home(self._device(), _uint(axis)))

    def pause(self, axis):
        _check(_lib.wmx3c_pause(self._device(), _uint(axis)))

    def resume(self, axis):
        _check(_lib.wmx3c_resume(self._device(), _uint(axis)))

    def stop(self, axis):
        _check(_lib.wmx3c_stop(self._device(), _uint(axis)))

    def read_input_bit(self, address, bit) -> bool:
        value = ct.c_uint8()
        _check(_lib.wmx3c_read_input_bit(self._device(), _uint(address), _uint(bit), ct.byref(value)))
        return bool(value.value)

    def read_output_bit(self, address, bit) -> bool:
        value = ct.c_uint8()
        _check(_lib.wmx3c_read_output_bit(self._device(), _uint(address), _uint(bit), ct.byref(value)))
        return bool(value.value)

    def write_output_bit(self, address, bit, value: bool):
        _check(_lib.wmx3c_write_output_bit(self._device(), _uint(address), _uint(bit), _flag(value)))

    def read_input_byte(self, address) -> int:
        value = ct.c_uint8()
        _check(_lib.wmx3c_read_input_byte(self._device(), _uint(address), ct.byref(value)))
        return value.value

    def read_output_byte(self, address) -> int:
        value = ct.c_uint8()
        _check(_lib.wmx3c_read_output_byte(self._device(), _uint(address), ct.byref(value)))
        return value.value

    def write_output_byte(self, address, value: int):
        _check(_lib.wmx3c_write_output_byte(self._device(), _uint(address), _uint(value, 255)))

    def recording(self, channel: int, axis: int) -> "Recording":
        """Start logging on entering a with block, close it on exit."""
        return Recording(self, channel, axis)

    def log_start(self, channel, axis):
        token = object()
        _check(_lib.wmx3c_log_start(self._device(), _uint(channel), _uint(axis)))
        self._log_token = token

    def log_read(self, capacity=100) -> LogBatch:
        capacity = min(_uint(capacity), 100)
        samples = (LogSample * capacity)()
        count = ct.c_uint32()
        overflow = ct.c_uint32()
        _check(_lib.wmx3c_log_read(self._device(), samples, capacity,
                                   ct.byref(count), ct.byref(overflow)))
        return LogBatch(samples[:count.value], bool(overflow.value))

    def log_stop(self):
        _check(_lib.wmx3c_log_stop(self._device()))

    def log_close(self):
        _check(_lib.wmx3c_log_close(self._device()))
        self._log_token = None


class Recording:
    """A scoped log. Closing the log never stops the axis."""

    def __init__(self, device: Device, channel: int, axis: int):
        self._dev = device
        self._channel = channel
        self._axis = axis
        self._token = None

    def __enter__(self) -> "Recording":
        if self._token is not None:
            raise RuntimeError("recording already used")
        self._dev.log_start(self._channel, self._axis)
        self._token = self._dev._log_token
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()

    def _active(self) -> Device:
        self._dev._device()
        if self._token is None or self._token is not self._dev._log_token:
            raise RuntimeError("recording is not active")
        return self._dev

    def close(self) -> None:
        # A delayed exit must never release a newer recording.
        if self._token is not None and self._token is self._dev._log_token:
            self._dev.log_close()

    def stop(self) -> None:
        """Stop collecting. Buffered samples remain available."""
        self._active().log_stop()

    def read(self, capacity: int = 100) -> LogBatch:
        return self._active().log_read(capacity)

    def batches(self, capacity: int = 100) -> Iterator[list[LogSample]]:
        """Yield available batches through the first empty read."""
        while True:
            samples, overflow = self.read(capacity)
            if overflow:
                raise LogOverflowError("log overflow")
            if not samples:
                return
            yield samples
