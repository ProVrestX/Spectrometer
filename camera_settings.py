"""Настройка UVC-камеры напрямую по USB через libuvc (минуя V4L2-блокировки uvcvideo)."""

from __future__ import annotations

import argparse
from array import array
import ctypes
import ctypes.util
import errno
import os
import sys
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, field

# --- Константы камеры (lsusb -> 1d6c:0103 CREALITY CAM) ---

VENDOR_ID = 0x1D6C
PRODUCT_ID = 0x0103
SERIAL_NUMBER: str | None = None

# Этап 1: отключение автоматики и разблокировка ручных настроек (UVC 1.1)
AE_MODE = 4                       # 1=Manual, 2=Auto, 4=Shutter Priority, 8=Aperture Priority
AE_PRIORITY = 0                   # 0=фиксированный FPS, 1=динамический FPS
WHITE_BALANCE_TEMPERATURE_AUTO = 0  # 0=ручной ББ, 1=авто
POWER_LINE_FREQUENCY = 1          # 0=выкл, 1=50 Гц, 2=60 Гц

# Этап 2: выдержка, фиксированный ББ и минимум постобработки
EXPOSURE_ABS = 5                # 5..2500 (~0.1 мс/ед.; 500 ≈ 50 мс)
WHITE_BALANCE_TEMPERATURE = 6000  # 2800..6500 К
GAIN = 1                          # 1..100 (1 — минимальный шум при стекинге)
BRIGHTNESS = 128                  # 1..255
CONTRAST = 128                    # 1..255
SATURATION = 128                  # 1..255
GAMMA = 128                       # 1..255
SHARPNESS = 1                     # 1..255 (1 — без искусственной резкости)

# # Этап 1: отключение автоматики и разблокировка ручных настроек (UVC 1.1)
# AE_MODE = 2                       # 1=Manual, 2=Auto, 4=Shutter Priority, 8=Aperture Priority
# AE_PRIORITY = 1                   # 0=фиксированный FPS, 1=динамический FPS
# WHITE_BALANCE_TEMPERATURE_AUTO = 0  # 0=ручной ББ, 1=авто
# POWER_LINE_FREQUENCY = 1          # 0=выкл, 1=50 Гц, 2=60 Гц

# # Этап 2: выдержка, фиксированный ББ и минимум постобработки
# EXPOSURE_ABS = 5                # 5..2500 (~0.1 мс/ед.; 500 ≈ 50 мс)
# WHITE_BALANCE_TEMPERATURE = 4650  # 2800..6500 К
# GAIN = 50                          # 1..100 (1 — минимальный шум при стекинге)
# BRIGHTNESS = 128                  # 1..255
# CONTRAST = 128                    # 1..255
# SATURATION = 128                  # 1..255
# GAMMA = 128                       # 1..255
# SHARPNESS = 128                     # 1..255 (1 — без искусственной резкости)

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

# Имя контрола -> тип C в libuvc (функции называются uvc_get_<name> / uvc_set_<name>)
_CONTROL_TYPES: dict[str, type[ctypes._SimpleCData]] = {
    "ae_mode": ctypes.c_uint8,
    "ae_priority": ctypes.c_uint8,
    "white_balance_temperature_auto": ctypes.c_uint8,
    "power_line_frequency": ctypes.c_uint8,
    "exposure_abs": ctypes.c_uint32,
    "white_balance_temperature": ctypes.c_uint16,
    "gain": ctypes.c_uint16,
    "brightness": ctypes.c_int16,
    "contrast": ctypes.c_uint16,
    "saturation": ctypes.c_uint16,
    "gamma": ctypes.c_uint16,
    "sharpness": ctypes.c_uint16,
}
CONTROL_NAMES: tuple[str, ...] = tuple(_CONTROL_TYPES)

_V4L2_CID_AUTO_WHITE_BALANCE = 0x0098090C
_V4L2_CID_WHITE_BALANCE_TEMPERATURE = 0x0098091A
_V4L2_CID_EXPOSURE_AUTO = 0x009A0901
_V4L2_CID_EXPOSURE_ABSOLUTE = 0x009A0902
_VIDIOC_G_CTRL = 0xC008561B
_VIDIOC_S_CTRL = 0xC008561C


@contextmanager
def _v4l2_controls(device_id: bytes):
    import fcntl

    fd = os.open(device_id, os.O_RDWR | os.O_NONBLOCK)
    try:
        def control(request: int, control_id: int, value: int = 0) -> int:
            data = array("i", [control_id, value])
            fcntl.ioctl(fd, request, data, True)
            return data[1]

        yield control
    finally:
        os.close(fd)


def lock_v4l2_white_balance(device_id: bytes, temperature: int) -> int:
    """Set and verify white balance while the selected V4L2 camera streams."""
    with _v4l2_controls(device_id) as control:
        auto = _V4L2_CID_AUTO_WHITE_BALANCE
        kelvin = _V4L2_CID_WHITE_BALANCE_TEMPERATURE
        if control(_VIDIOC_G_CTRL, auto) != 0:
            control(_VIDIOC_S_CTRL, auto, 0)
        if control(_VIDIOC_G_CTRL, auto) != 0:
            raise OSError("камера оставила включённым автоматический режим")
        if control(_VIDIOC_G_CTRL, kelvin) != temperature:
            control(_VIDIOC_S_CTRL, kelvin, temperature)
        actual = control(_VIDIOC_G_CTRL, kelvin)
        if control(_VIDIOC_G_CTRL, auto) != 0 or actual <= 0:
            raise OSError("камера не подтвердила ручной режим и температуру")
        return actual


def set_v4l2_exposure(device_id: bytes, milliseconds: float) -> float | None:
    """Apply exposure through the driver and read back the active setting."""
    with _v4l2_controls(device_id) as control:
        mode = _V4L2_CID_EXPOSURE_AUTO
        if milliseconds == 0:
            if control(_VIDIOC_G_CTRL, mode) not in (0, 3):
                try:
                    control(_VIDIOC_S_CTRL, mode, 3)  # Aperture priority sets exposure time automatically.
                except OSError as error:
                    if error.errno != errno.EINVAL:
                        raise
                    control(_VIDIOC_S_CTRL, mode, 0)
            if control(_VIDIOC_G_CTRL, mode) not in (0, 3):
                raise OSError("камера не подтвердила автоматическую выдержку")
            return None

        control(_VIDIOC_S_CTRL, mode, 1)
        if control(_VIDIOC_G_CTRL, mode) != 1:
            raise OSError("камера не подтвердила ручную выдержку")
        control(_VIDIOC_S_CTRL, _V4L2_CID_EXPOSURE_ABSOLUTE, round(milliseconds * 10))
        actual = control(_VIDIOC_G_CTRL, _V4L2_CID_EXPOSURE_ABSOLUTE)
        if actual <= 0 or control(_VIDIOC_G_CTRL, mode) != 1:
            raise OSError("камера не подтвердила заданную выдержку")
        return actual / 10


@dataclass(frozen=True)
class ApplyResult:
    commands: list[str]
    skipped: list[tuple[str, int, str]]
    values: dict[str, int | str] = field(default_factory=dict)


# --- Загрузка libuvc и libusb ---

def _load_cdll(name: str, fallback: str) -> ctypes.CDLL:
    path = ctypes.util.find_library(name) or fallback
    try:
        return ctypes.CDLL(path)
    except OSError as error:
        raise RuntimeError(f"Не удалось загрузить {fallback} ({path}): {error}") from error


def _bind(lib: ctypes.CDLL, specs: dict[str, tuple[list, object]]) -> ctypes.CDLL:
    for fn_name, (argtypes, restype) in specs.items():
        fn = getattr(lib, fn_name)
        fn.argtypes = argtypes
        fn.restype = restype
    return lib


def load_libusb() -> ctypes.CDLL:
    vp, i32, u16 = ctypes.c_void_p, ctypes.c_int, ctypes.c_uint16
    return _bind(_load_cdll("usb-1.0", "libusb-1.0.so.0"), {
        "libusb_init": ([ctypes.POINTER(vp)], i32),
        "libusb_exit": ([vp], None),
        "libusb_open_device_with_vid_pid": ([vp, u16, u16], vp),
        "libusb_close": ([vp], None),
        "libusb_kernel_driver_active": ([vp, i32], i32),
        "libusb_attach_kernel_driver": ([vp, i32], i32),
    })


def load_libuvc() -> ctypes.CDLL:
    vp, i32 = ctypes.c_void_p, ctypes.c_int
    specs: dict[str, tuple[list, object]] = {
        "uvc_init": ([ctypes.POINTER(vp), vp], i32),
        "uvc_exit": ([vp], None),
        "uvc_find_device": ([vp, ctypes.POINTER(vp), i32, i32, ctypes.c_char_p], i32),
        "uvc_open": ([vp, ctypes.POINTER(vp)], i32),
        "uvc_close": ([vp], None),
        "uvc_unref_device": ([vp], None),
        "uvc_strerror": ([i32], ctypes.c_char_p),
    }
    for name, ctype in _CONTROL_TYPES.items():
        specs[f"uvc_get_{name}"] = ([vp, ctypes.POINTER(ctype), i32], i32)
        specs[f"uvc_set_{name}"] = ([vp, ctype], i32)
    return _bind(_load_cdll("uvc", "libuvc.so.0"), specs)


def reattach_kernel_driver(vid: int = VENDOR_ID, pid: int = PRODUCT_ID, interfaces: Sequence[int] = (0, 1)) -> None:
    """Возвращает драйвер uvcvideo на видеоинтерфейсы после закрытия libuvc."""
    usb = load_libusb()
    ctx = ctypes.c_void_p()
    if usb.libusb_init(ctypes.byref(ctx)) != 0:
        return
    handle = ctypes.c_void_p()
    try:
        raw = usb.libusb_open_device_with_vid_pid(ctx, vid, pid)
        if not raw:
            return
        handle = ctypes.c_void_p(raw)
        for iface in interfaces:
            if usb.libusb_kernel_driver_active(handle, iface) == 0:
                usb.libusb_attach_kernel_driver(handle, iface)
    finally:
        if handle.value:
            usb.libusb_close(handle)
        if ctx.value:
            usb.libusb_exit(ctx)


# --- Работа с устройством ---

def _err_text(lib: ctypes.CDLL, code: int) -> str:
    raw = lib.uvc_strerror(code)
    return f"{raw.decode('utf-8', errors='replace') if raw else 'unknown error'} ({code})"


@contextmanager
def _open_device(lib: ctypes.CDLL, vid: int, pid: int, serial: str | None = None) -> Iterator[ctypes.c_void_p]:
    ctx, dev, devh = ctypes.c_void_p(), ctypes.c_void_p(), ctypes.c_void_p()
    opened = False

    err = lib.uvc_init(ctypes.byref(ctx), None)
    if err != _UVC_SUCCESS:
        raise RuntimeError(f"uvc_init: {_err_text(lib, err)}")

    try:
        sn = serial.encode("utf-8") if serial else None
        err = lib.uvc_find_device(ctx, ctypes.byref(dev), vid, pid, sn)
        if err != _UVC_SUCCESS:
            if err == _UVC_ERROR_NO_DEVICE:
                raise RuntimeError(f"Камера {vid:04x}:{pid:04x} не найдена.")
            raise RuntimeError(f"uvc_find_device: {_err_text(lib, err)}")

        err = lib.uvc_open(dev, ctypes.byref(devh))
        if err != _UVC_SUCCESS:
            if err == _UVC_ERROR_ACCESS:
                raise RuntimeError(
                    f"Нет прав на USB-устройство {vid:04x}:{pid:04x} ({_err_text(lib, err)}). "
                    f"Запустите с sudo или добавьте udev-правило для {vid:04x}:{pid:04x}."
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


def _read_from_handle(lib: ctypes.CDLL, devh: ctypes.c_void_p, names: Sequence[str]) -> dict[str, int | str]:
    values: dict[str, int | str] = {}
    for name in names:
        out = _CONTROL_TYPES[name]()
        err = getattr(lib, f"uvc_get_{name}")(devh, ctypes.byref(out), _UVC_GET_CUR)
        values[name] = int(out.value) if err == _UVC_SUCCESS else f"ERR: {_err_text(lib, err)}"
    return values


def read_camera_settings(
    vid: int = VENDOR_ID,
    pid: int = PRODUCT_ID,
    serial: str | None = SERIAL_NUMBER,
    names: Sequence[str] = CONTROL_NAMES,
) -> dict[str, int | str]:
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
    commands = [f"uvc_set_{name}(devh, {value})" for name, value in controls]
    if dry_run:
        return ApplyResult(commands=commands, skipped=[])

    lib = load_libuvc()
    skipped: list[tuple[str, int, str]] = []
    with _open_device(lib, vid, pid, serial) as devh:
        for name, value in controls:
            err = getattr(lib, f"uvc_set_{name}")(devh, _CONTROL_TYPES[name](value))
            if err != _UVC_SUCCESS:
                skipped.append((name, value, _err_text(lib, err)))
        values = _read_from_handle(lib, devh, CONTROL_NAMES)

    return ApplyResult(commands=commands, skipped=skipped, values=values)


# --- CLI ---

def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Настройка UVC-камеры напрямую по USB через libuvc.")
    parser.add_argument("--vid", type=lambda s: int(s, 16), default=VENDOR_ID, help=f"USB VID (по умолч. {VENDOR_ID:04x}).")
    parser.add_argument("--pid", type=lambda s: int(s, 16), default=PRODUCT_ID, help=f"USB PID (по умолч. {PRODUCT_ID:04x}).")
    parser.add_argument("--serial", default=SERIAL_NUMBER, help="Серийный номер камеры.")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--show", action="store_true", help="Показать текущие значения.")
    mode.add_argument("--reset", action="store_true", help="Сбросить на заводские значения.")
    parser.add_argument("--dry-run", action="store_true", help="Вывести вызовы без обращения к USB.")
    args = parser.parse_args(argv)

    try:
        if args.show:
            values = read_camera_settings(args.vid, args.pid, args.serial)
            print("\n".join(f"{k}: {v}" for k, v in values.items()))
            return 0

        controls = DEFAULT_CONTROLS if args.reset else RAW_CONTROLS
        result = apply_camera_settings(args.vid, args.pid, args.serial, controls, dry_run=args.dry_run)
        if args.dry_run:
            print("\n".join(result.commands))
            return 0

        for name, value, detail in result.skipped:
            print(f"Предупреждение: пропущен {name}={value} ({detail})", file=sys.stderr)
        label = "Сброшены заводские настройки" if args.reset else "Применены сырые настройки"
        print(f"{label} через libuvc для {args.vid:04x}:{args.pid:04x}:")
        print("\n".join(f"{k}: {v}" for k, v in result.values.items()))
        return 0
    except RuntimeError as error:
        print(f"Ошибка: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
