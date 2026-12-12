"""Control white balance and exposure on the capture device selected by Qt on Windows."""

from contextlib import contextmanager
import ctypes
from ctypes import wintypes
from math import log2
import re
from struct import Struct
from uuid import UUID


_IOCTL_KS_PROPERTY = 0x002F0003
_VIDEOPROCAMP_GUID = UUID("c6e13360-30ac-11d0-a18c-00a0c9118956").bytes_le
_WHITEBALANCE_PROPERTY = 7
_CAMERACONTROL_GUID = UUID("c6e13370-30ac-11d0-a18c-00a0c9118956").bytes_le
_EXPOSURE_PROPERTY = 4
_KSPROPERTY_TYPE_GET = 1
_KSPROPERTY_TYPE_SET = 2
_CONTROL_AUTO = 1
_CONTROL_MANUAL = 2
_CONTROL_MODE = _CONTROL_AUTO | _CONTROL_MANUAL
# KSPROPERTY_VIDEOPROCAMP_S and KSPROPERTY_CAMERACONTROL_S share this layout.
_REQUEST = Struct("<16sIIiII4x")

_GENERIC_READ_WRITE = 0xC0000000
_FILE_SHARE_READ_WRITE = 3
_OPEN_EXISTING = 3
_INVALID_HANDLE = ctypes.c_void_p(-1).value
_DEVICE_PATH = re.compile(
    r"\\\\\?\\[^\\/#\x00]+#[^\\/#\x00]+#[^\\/#\x00]+#"
    r"\{[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}\}(?:\\[\w-]+)?",
    re.IGNORECASE,
)


@contextmanager
def _camera_handle(device_id: bytes):
    path = device_id.decode("utf-8")
    if not _DEVICE_PATH.fullmatch(path):
        raise ValueError("Камера не предоставила Windows-путь для управления настройками.")

    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel.CreateFileW.argtypes = (
        wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
        wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
    )
    kernel.CreateFileW.restype = wintypes.HANDLE
    kernel.DeviceIoControl.argtypes = (
        wintypes.HANDLE, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD,
        ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
    )
    kernel.DeviceIoControl.restype = wintypes.BOOL
    kernel.CloseHandle.argtypes = (wintypes.HANDLE,)
    kernel.CloseHandle.restype = wintypes.BOOL

    handle = kernel.CreateFileW(path, _GENERIC_READ_WRITE, _FILE_SHARE_READ_WRITE, None, _OPEN_EXISTING, 0, None)
    if handle == _INVALID_HANDLE:
        raise ctypes.WinError(ctypes.get_last_error())
    try:
        yield kernel, handle
    finally:
        kernel.CloseHandle(handle)


def _property_request(device, property_set: bytes, property_id: int, operation: int, value: int = 0,
                      flags: int = 0) -> tuple[int, int]:
    kernel, handle = device
    request = _REQUEST.pack(property_set, property_id, operation, value, flags, 0)
    buffer = ctypes.create_string_buffer(request, _REQUEST.size)
    returned = wintypes.DWORD()
    # KS receives the property descriptor as input and the complete property value as output.
    if not kernel.DeviceIoControl(
        handle, _IOCTL_KS_PROPERTY, buffer, _REQUEST.size, buffer, _REQUEST.size, ctypes.byref(returned), None,
    ):
        raise ctypes.WinError(ctypes.get_last_error())
    _, _, _, value, applied_flags, _ = _REQUEST.unpack(buffer.raw)
    return value, applied_flags


def lock_white_balance(device_id: bytes, temperature: int) -> int:
    """Set manual mode using the Media Foundation device path and read it back."""
    if not 0 < temperature <= 2**31 - 1:
        raise ValueError("Цветовая температура должна быть положительным числом.")
    with _camera_handle(device_id) as device:
        prop = (device, _VIDEOPROCAMP_GUID, _WHITEBALANCE_PROPERTY)
        actual, flags = _property_request(*prop, _KSPROPERTY_TYPE_GET)
        if flags not in (_CONTROL_AUTO, _CONTROL_MANUAL):
            raise OSError("Драйвер Windows не сообщил режим баланса белого.")
        if actual != temperature or flags != _CONTROL_MANUAL:
            _property_request(*prop, _KSPROPERTY_TYPE_SET, temperature, _CONTROL_MANUAL)
            actual, flags = _property_request(*prop, _KSPROPERTY_TYPE_GET)
        if actual <= 0 or flags != _CONTROL_MANUAL:
            raise OSError("Драйвер Windows не подтвердил ручной баланс белого.")
        return actual


def set_windows_exposure(device_id: bytes, milliseconds: float) -> float | None:
    """Set exposure via Kernel Streaming and read back the current mode and time."""
    mode = _CONTROL_MANUAL if milliseconds > 0 else _CONTROL_AUTO
    with _camera_handle(device_id) as device:
        prop = (device, _CAMERACONTROL_GUID, _EXPOSURE_PROPERTY)
        actual, flags = _property_request(*prop, _KSPROPERTY_TYPE_GET)
        requested = round(log2(milliseconds / 1000)) if mode == _CONTROL_MANUAL else actual
        if actual != requested or flags & _CONTROL_MODE != mode:
            _property_request(*prop, _KSPROPERTY_TYPE_SET, requested, mode)
            actual, flags = _property_request(*prop, _KSPROPERTY_TYPE_GET)
        if flags & _CONTROL_MODE != mode:
            raise OSError("Драйвер Windows не подтвердил режим выдержки.")
        if mode == _CONTROL_AUTO:
            return None
        if not -32 <= actual <= 20:
            raise OSError("Драйвер Windows вернул неверную выдержку.")
        return 1000 * 2.0**actual
