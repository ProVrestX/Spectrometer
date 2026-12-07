"""Настройка UVC-камеры напрямую по USB через libuvc (минуя V4L2-блокировки uvcvideo).

В отличие от v4l2-ctl, libuvc обращается к UVC-контролам камеры напрямую через
libusb (при открытии временно отключает драйвер ядра uvcvideo и возвращает его
при uvc_close). Это позволяет задавать uvc_set_exposure_abs() в режиме
Shutter Priority (AE_MODE = 4), если сама прошивка камеры это поддерживает.
"""

from __future__ import annotations

import argparse
import ctypes
import ctypes.util
import sys
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, field

# USB-идентификаторы камеры (lsusb -> 1d6c:0103 Creality 3D Technology CREALITY CAM)
VENDOR_ID = 0x1D6C
PRODUCT_ID = 0x0103
SERIAL_NUMBER: str | None = None

# --- Этап 1: отключение автоматики и разблокировка ручных настроек (UVC 1.1) ---
# Битовая маска режима автоэкспозиции UVC:
#   1 = Manual Mode, 2 = Auto Mode, 4 = Shutter Priority Mode, 8 = Aperture Priority Mode.
# У CREALITY CAM поддерживаются режимы 2 (Auto) и 4 (Shutter Priority).
AE_MODE = 4

# Динамическое снижение FPS при нехватке света (0 = фиксированный FPS, 1 = динамический).
AE_PRIORITY = 1

# Автоматический баланс белого по температуре (0 = выкл, 1 = вкл).
WHITE_BALANCE_TEMPERATURE_AUTO = 0

# Антимерцание сети питания (0 = Disabled, 1 = 50 Hz, 2 = 60 Hz).
POWER_LINE_FREQUENCY = 1

# --- Этап 2: ручная выдержка, фиксированный ББ и минимум постобработки ---
# Абсолютное время выдержки (5..2500, шаг 1, ~0.1 мс/ед.; 500 ≈ 50 мс).
EXPOSURE_ABS = 500

# Цветовая температура ББ в К (2800..6500, по умолчанию 4650).
WHITE_BALANCE_TEMPERATURE = 4000

# Усиление сенсора (1..100, по умолчанию 50). 1 — минимальный шум при стекинге.
GAIN = 1

# Яркость (int16, 1..255, по умолчанию 128).
BRIGHTNESS = 128

# Контраст (uint16, 1..255, по умолчанию 128).
CONTRAST = 128

# Насыщенность (uint16, 1..255, по умолчанию 128).
SATURATION = 128

# Гамма (uint16, 1..255, по умолчанию 128).
GAMMA = 128

# Резкость (uint16, 1..255, по умолчанию 128). 1 — отключает/минимизирует контурное усиление.
SHARPNESS = 1

RAW_CONTROLS: tuple[tuple[str, int], ...] = (
    ("ae_mode", AE_MODE),
    ("ae_priority", AE_PRIORITY),
    ("white_balance_temperature_auto", WHITE_BALANCE_TEMPERATURE_AUTO),
    ("power_line_frequency", POWER_LINE_FREQUENCY),
    ("exposure_abs", EXPOSURE_ABS),
    ("white_balance_temperature", WHITE_BALANCE_TEMPERATURE),
    ("gain", GAIN),
    ("brightness", BRIGHTNESS),
    ("contrast", CONTRAST),
    ("saturation", SATURATION),
    ("gamma", GAMMA),
    ("sharpness", SHARPNESS),
)

DEFAULT_CONTROLS: tuple[tuple[str, int], ...] = (
    ("ae_mode", 4),
    ("white_balance_temperature_auto", 0),
    ("exposure_abs", 5),
    ("white_balance_temperature", 4650),
    ("ae_priority", 0),
    ("power_line_frequency", 1),
    ("brightness", 128),
    ("contrast", 128),
    ("saturation", 128),
    ("gamma", 128),
    ("gain", 50),
    ("sharpness", 128),
    ("ae_mode", 2),
    ("white_balance_temperature_auto", 1),
)

_UVC_GET_CUR = 0x81
_UVC_SUCCESS = 0
_UVC_ERROR_ACCESS = -3
_UVC_ERROR_NO_DEVICE = -4

# (имя, uvc_get_*, uvc_set_*, ctype)
_CONTROL_SPECS: dict[str, tuple[str, str, type[ctypes._SimpleCData]]] = {
    "ae_mode": ("uvc_get_ae_mode", "uvc_set_ae_mode", ctypes.c_uint8),
    "ae_priority": ("uvc_get_ae_priority", "uvc_set_ae_priority", ctypes.c_uint8),
    "white_balance_temperature_auto": (
        "uvc_get_white_balance_temperature_auto",
        "uvc_set_white_balance_temperature_auto",
        ctypes.c_uint8,
    ),
    "power_line_frequency": ("uvc_get_power_line_frequency", "uvc_set_power_line_frequency", ctypes.c_uint8),
    "exposure_abs": ("uvc_get_exposure_abs", "uvc_set_exposure_abs", ctypes.c_uint32),
    "white_balance_temperature": (
        "uvc_get_white_balance_temperature",
        "uvc_set_white_balance_temperature",
        ctypes.c_uint16,
    ),
    "gain": ("uvc_get_gain", "uvc_set_gain", ctypes.c_uint16),
    "brightness": ("uvc_get_brightness", "uvc_set_brightness", ctypes.c_int16),
    "contrast": ("uvc_get_contrast", "uvc_set_contrast", ctypes.c_uint16),
    "saturation": ("uvc_get_saturation", "uvc_set_saturation", ctypes.c_uint16),
    "gamma": ("uvc_get_gamma", "uvc_set_gamma", ctypes.c_uint16),
    "sharpness": ("uvc_get_sharpness", "uvc_set_sharpness", ctypes.c_uint16),
}

CONTROL_NAMES: tuple[str, ...] = tuple(_CONTROL_SPECS)


@dataclass(frozen=True)
class ApplyResult:
    """Result of applying UVC controls via libuvc."""

    commands: list[str]
    skipped: list[tuple[str, int, str]]
    values: dict[str, int | str] = field(default_factory=dict)


def load_libusb() -> ctypes.CDLL:
    """Load libusb-1.0 shared library for re-attaching uvcvideo after libuvc closes."""
    lib_path = ctypes.util.find_library("usb-1.0") or "libusb-1.0.so.0"
    try:
        lib = ctypes.CDLL(lib_path)
    except OSError as error:
        raise RuntimeError(f"Не удалось загрузить libusb-1.0 ({lib_path}): {error}") from error

    c_void_p = ctypes.c_void_p
    c_int = ctypes.c_int
    c_uint16 = ctypes.c_uint16

    lib.libusb_init.argtypes = [ctypes.POINTER(c_void_p)]
    lib.libusb_init.restype = c_int
    lib.libusb_exit.argtypes = [c_void_p]
    lib.libusb_exit.restype = None
    lib.libusb_open_device_with_vid_pid.argtypes = [c_void_p, c_uint16, c_uint16]
    lib.libusb_open_device_with_vid_pid.restype = c_void_p
    lib.libusb_close.argtypes = [c_void_p]
    lib.libusb_close.restype = None
    lib.libusb_kernel_driver_active.argtypes = [c_void_p, c_int]
    lib.libusb_kernel_driver_active.restype = c_int
    lib.libusb_attach_kernel_driver.argtypes = [c_void_p, c_int]
    lib.libusb_attach_kernel_driver.restype = c_int
    return lib


def reattach_kernel_driver(
    vid: int = VENDOR_ID,
    pid: int = PRODUCT_ID,
    interfaces: Sequence[int] = (0, 1),
) -> None:
    """Re-attach the kernel uvcvideo driver on video USB interfaces detached by libuvc."""
    usb = load_libusb()
    ctx = ctypes.c_void_p()
    if usb.libusb_init(ctypes.byref(ctx)) != 0:
        return
    handle = ctypes.c_void_p()
    try:
        raw_handle = usb.libusb_open_device_with_vid_pid(ctx, vid, pid)
        if not raw_handle:
            return
        handle = ctypes.c_void_p(raw_handle)
        for iface in interfaces:
            if usb.libusb_kernel_driver_active(handle, iface) == 0:
                usb.libusb_attach_kernel_driver(handle, iface)
    finally:
        if handle.value:
            usb.libusb_close(handle)
        if ctx.value:
            usb.libusb_exit(ctx)


def load_libuvc() -> ctypes.CDLL:
    """Load libuvc shared library and bind required C signatures."""
    lib_path = ctypes.util.find_library("uvc") or "libuvc.so.0"
    try:
        lib = ctypes.CDLL(lib_path)
    except OSError as error:
        raise RuntimeError(f"Не удалось загрузить libuvc ({lib_path}): {error}") from error

    c_void_p = ctypes.c_void_p
    c_int = ctypes.c_int

    lib.uvc_init.argtypes = [ctypes.POINTER(c_void_p), c_void_p]
    lib.uvc_init.restype = c_int
    lib.uvc_exit.argtypes = [c_void_p]
    lib.uvc_exit.restype = None
    lib.uvc_find_device.argtypes = [c_void_p, ctypes.POINTER(c_void_p), c_int, c_int, ctypes.c_char_p]
    lib.uvc_find_device.restype = c_int
    lib.uvc_open.argtypes = [c_void_p, ctypes.POINTER(c_void_p)]
    lib.uvc_open.restype = c_int
    lib.uvc_close.argtypes = [c_void_p]
    lib.uvc_close.restype = None
    lib.uvc_unref_device.argtypes = [c_void_p]
    lib.uvc_unref_device.restype = None
    lib.uvc_strerror.argtypes = [c_int]
    lib.uvc_strerror.restype = ctypes.c_char_p

    for getter_name, setter_name, ctype in _CONTROL_SPECS.values():
        getter = getattr(lib, getter_name)
        getter.argtypes = [c_void_p, ctypes.POINTER(ctype), c_int]
        getter.restype = c_int

        setter = getattr(lib, setter_name)
        setter.argtypes = [c_void_p, ctype]
        setter.restype = c_int

    return lib


def _err_text(lib: ctypes.CDLL, code: int) -> str:
    raw = lib.uvc_strerror(code)
    text = raw.decode("utf-8", errors="replace") if raw else "unknown error"
    return f"{text} ({code})"


@contextmanager
def _open_device(
    lib: ctypes.CDLL,
    vid: int,
    pid: int,
    serial: str | None = None,
) -> Iterator[ctypes.c_void_p]:
    """Open UVC device and always close/release it back to uvcvideo on exit."""
    ctx = ctypes.c_void_p()
    dev = ctypes.c_void_p()
    devh = ctypes.c_void_p()
    opened = False

    err = lib.uvc_init(ctypes.byref(ctx), None)
    if err != _UVC_SUCCESS:
        raise RuntimeError(f"uvc_init: {_err_text(lib, err)}")

    try:
        sn_bytes = serial.encode("utf-8") if serial else None
        err = lib.uvc_find_device(ctx, ctypes.byref(dev), vid, pid, sn_bytes)
        if err != _UVC_SUCCESS:
            if err == _UVC_ERROR_NO_DEVICE:
                raise RuntimeError(f"Камера {vid:04x}:{pid:04x} не найдена.")
            raise RuntimeError(f"uvc_find_device: {_err_text(lib, err)}")

        err = lib.uvc_open(dev, ctypes.byref(devh))
        if err != _UVC_SUCCESS:
            if err == _UVC_ERROR_ACCESS:
                raise RuntimeError(
                    f"Нет прав на USB-устройство {vid:04x}:{pid:04x} ({_err_text(lib, err)}). "
                    f"Запустите с sudo или добавьте udev-правило: "
                    f'SUBSYSTEM=="usb", ATTR{{idVendor}}=="{vid:04x}", '
                    f'ATTR{{idProduct}}=="{pid:04x}", MODE="0666"'
                )
            raise RuntimeError(f"uvc_open: {_err_text(lib, err)}")

        opened = True
        yield devh
    finally:
        if devh.value:
            lib.uvc_close(devh)
        if dev.value:
            lib.uvc_unref_device(dev)
        if ctx.value:
            lib.uvc_exit(ctx)
        if opened:
            reattach_kernel_driver(vid, pid)


def _read_from_handle(
    lib: ctypes.CDLL,
    devh: ctypes.c_void_p,
    names: Sequence[str],
) -> dict[str, int | str]:
    values: dict[str, int | str] = {}
    for name in names:
        getter_name, _, ctype = _CONTROL_SPECS[name]
        out = ctype()
        err = getattr(lib, getter_name)(devh, ctypes.byref(out), _UVC_GET_CUR)
        values[name] = int(out.value) if err == _UVC_SUCCESS else f"ERR: {_err_text(lib, err)}"
    return values


def read_camera_settings(
    vid: int = VENDOR_ID,
    pid: int = PRODUCT_ID,
    serial: str | None = SERIAL_NUMBER,
    names: Sequence[str] = CONTROL_NAMES,
) -> dict[str, int | str]:
    """Read current UVC control values directly from the camera."""
    lib = load_libuvc()
    with _open_device(lib, vid, pid, serial) as devh:
        return _read_from_handle(lib, devh, names)


def apply_camera_settings(
    vid: int = VENDOR_ID,
    pid: int = PRODUCT_ID,
    serial: str | None = SERIAL_NUMBER,
    controls: Sequence[tuple[str, int]] = RAW_CONTROLS,
    *,
    dry_run: bool = False,
) -> ApplyResult:
    """Apply UVC controls in order via libuvc."""
    commands = [f"{_CONTROL_SPECS[name][1]}(devh, {value})" for name, value in controls]
    if dry_run:
        return ApplyResult(commands=commands, skipped=[])

    lib = load_libuvc()
    skipped: list[tuple[str, int, str]] = []
    with _open_device(lib, vid, pid, serial) as devh:
        for name, value in controls:
            _, setter_name, ctype = _CONTROL_SPECS[name]
            err = getattr(lib, setter_name)(devh, ctype(value))
            if err != _UVC_SUCCESS:
                skipped.append((name, value, _err_text(lib, err)))
        values = _read_from_handle(lib, devh, CONTROL_NAMES)

    return ApplyResult(commands=commands, skipped=skipped, values=values)


def _format_values(values: dict[str, int | str]) -> str:
    return "\n".join(f"{name}: {val}" for name, val in values.items())


def _parse_usb_id(text: str) -> int:
    return int(text, 16) if text.lower().startswith("0x") else int(text, 16)


def _parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Применить сырые UVC-настройки камеры напрямую по USB через libuvc."
    )
    parser.add_argument(
        "--vid",
        type=_parse_usb_id,
        default=VENDOR_ID,
        help=f"USB Vendor ID в hex (по умолчанию {VENDOR_ID:04x}).",
    )
    parser.add_argument(
        "--pid",
        type=_parse_usb_id,
        default=PRODUCT_ID,
        help=f"USB Product ID в hex (по умолчанию {PRODUCT_ID:04x}).",
    )
    parser.add_argument(
        "--serial",
        default=SERIAL_NUMBER,
        help="Серийный номер камеры (опционально).",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--show", action="store_true", help="Только прочитать текущие значения по libuvc.")
    mode.add_argument("--reset", action="store_true", help="Сбросить настройки камеры на заводские значения.")
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Вывести последовательность вызовов libuvc без обращения к USB.",
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = _parse_args(argv)
    try:
        if args.show:
            print(_format_values(read_camera_settings(args.vid, args.pid, args.serial)))
            return 0

        controls = DEFAULT_CONTROLS if args.reset else RAW_CONTROLS
        result = apply_camera_settings(
            args.vid,
            args.pid,
            args.serial,
            controls,
            dry_run=args.dry_run,
        )
        if args.dry_run:
            for line in result.commands:
                print(line)
            return 0

        for name, value, detail in result.skipped:
            print(f"Предупреждение: пропущен {name}={value} ({detail})", file=sys.stderr)

        label = "Сброшены заводские настройки" if args.reset else "Применены сырые настройки"
        print(f"{label} через libuvc для {args.vid:04x}:{args.pid:04x}:")
        print(_format_values(result.values))
        return 0
    except RuntimeError as error:
        print(f"Ошибка: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
