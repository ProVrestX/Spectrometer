"""Фиксация ручного баланса белого на выбранной камере в Windows через Media Foundation / KS."""

import ctypes
from ctypes import wintypes
import re
from struct import Struct
from uuid import UUID


_IOCTL_KS_PROPERTY = 0x002F0003
_VIDEOPROCAMP_GUID = UUID("c6e13360-30ac-11d0-a18c-00a0c9118956").bytes_le
_WHITEBALANCE_PROPERTY = 7
_KSPROPERTY_TYPE_GET = 1
_KSPROPERTY_TYPE_SET = 2
_VIDEOPROCAMP_AUTO = 1
_VIDEOPROCAMP_MANUAL = 2
# Структура KSPROPERTY_VIDEOPROCAMP_S с учётом 8-байтового выравнивания KSPROPERTY.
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


def lock_white_balance(device_id: bytes, temperature: int) -> int:
    """Включает ручной режим ББ по пути устройства Windows и проверяет применённую температуру."""
    path = device_id.decode("utf-8")
    if not _DEVICE_PATH.fullmatch(path):
        raise ValueError("Камера не предоставила Windows-путь для управления балансом белого.")
    if not 0 < temperature <= 2**31 - 1:
        raise ValueError("Цветовая температура должна быть положительным числом.")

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
        actual, flags = _white_balance_request(kernel, handle, _KSPROPERTY_TYPE_GET)
        if flags not in (_VIDEOPROCAMP_AUTO, _VIDEOPROCAMP_MANUAL):
            raise OSError("Драйвер Windows не сообщил режим баланса белого.")
        if actual != temperature or flags != _VIDEOPROCAMP_MANUAL:
            _white_balance_request(kernel, handle, _KSPROPERTY_TYPE_SET, temperature, _VIDEOPROCAMP_MANUAL)
            actual, flags = _white_balance_request(kernel, handle, _KSPROPERTY_TYPE_GET)
        if actual <= 0 or flags != _VIDEOPROCAMP_MANUAL:
            raise OSError("Драйвер Windows не подтвердил ручной баланс белого.")
        return actual
    finally:
        kernel.CloseHandle(handle)


def _white_balance_request(kernel, handle, operation: int, temperature: int = 0, flags: int = 0) -> tuple[int, int]:
    """Отправляет один KSPROPERTY-запрос GET или SET к драйверу видеоустройства."""
    request = _REQUEST.pack(_VIDEOPROCAMP_GUID, _WHITEBALANCE_PROPERTY, operation, temperature, flags, 0)
    buffer = ctypes.create_string_buffer(request, _REQUEST.size)
    returned = wintypes.DWORD()
    if not kernel.DeviceIoControl(
        handle, _IOCTL_KS_PROPERTY, buffer, _REQUEST.size, buffer, _REQUEST.size, ctypes.byref(returned), None,
    ):
        raise ctypes.WinError(ctypes.get_last_error())
    _, _, _, value, applied_flags, _ = _REQUEST.unpack(buffer.raw)
    return value, applied_flags
