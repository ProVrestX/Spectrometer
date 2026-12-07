"""Настройка UVC-камеры для получения максимально сырых кадров при съёмке спектров.

Утилита `ffmpeg` управляет только форматом потока, но не экспозицией, усилением и
постобработкой сенсора, поэтому параметры V4L2 задаются напрямую через `v4l2-ctl`.
Значения подобраны для серии (стекинга) слабых спектральных линий с минимальным
цифровым вмешательством камеры.
"""

from __future__ import annotations

import argparse
import shlex
import shutil
import subprocess
import sys
from collections.abc import Sequence
from dataclasses import dataclass

# Путь к видеоустройству камеры (V4L2)
DEVICE = "/dev/video2"

# --- Этап 1: отключение автоматики и разблокировка ручных настроек ---
# Режим экспозиции: 0 = Auto Mode, 2 = Shutter Priority Mode (ручная выдержка).
# Должен применяться до exposure_time_absolute, иначе контрол неактивен (inactive).
AUTO_EXPOSURE = 2

# Динамическое снижение FPS при нехватке света (0..1, по умолчанию 0).
# 0 — стабильный интервал между кадрами без автоматического удлинения выдержки.
EXPOSURE_DYNAMIC_FRAMERATE = 0

# Автоматический баланс белого (0..1, по умолчанию 1).
# 0 — отключает ББ и разблокирует white_balance_temperature, чтобы каналы R/G/B не плавали между кадрами.
WHITE_BALANCE_AUTOMATIC = 0

# Антимерцание сети питания (0 = Disabled, 1 = 50 Hz, 2 = 60 Hz, по умолчанию 1).
# 0 — не привязывает выдержку к частоте сети и не режет произвольные времена экспозиции.
POWER_LINE_FREQUENCY = 1

# --- Этап 2: ручная выдержка, фиксированный ББ и минимум постобработки ---
# Время экспозиции (5..2500, шаг 1, ~0.1 мс/ед.; по умолчанию 5).
# 500 ≈ 50 мс — базовая точка; для очень тусклых линий увеличивайте вплоть до 2500 (без пересвета ярких пиков).
EXPOSURE_TIME_ABSOLUTE = 500

# Цветовая температура ББ в К (2800..6500, шаг 1, по умолчанию 4650).
# Фиксируется на нейтральном заводском значении, чтобы веса каналов оставались постоянными при стекинге.
WHITE_BALANCE_TEMPERATURE = 4650

# Аналоговое/цифровое усиление (1..100, шаг 1, по умолчанию 50).
# 1 — минимальный шум считывания и максимум динамического диапазона при сложении множества кадров;
# поднимайте только если слабый сигнал на максимальной выдержке тонет ниже 1 LSB (квантуется в ноль).
GAIN = 80

# Смещение чёрного/яркости (1..255, шаг 1, по умолчанию 128).
# 128 — нейтральное положение без искусственного обрезания теней и сдвига нуля.
BRIGHTNESS = 128

# Контраст (1..255, шаг 1, по умолчанию 128).
# 128 — линейная передача без растяжения кривой и клиппинга слабых/ярких деталей.
CONTRAST = 128

# Насыщенность (1..255, шаг 1, по умолчанию 128).
# 128 — нейтральная цветопередача без дополнительного усиления цветового шума.
SATURATION = 128

# Гамма (1..255, шаг 1, по умолчанию 128).
# 128 — заводская кривая без дополнительного нелинейного сжатия; линейность при необходимости калибруется отдельно.
GAMMA = 128

# Контурная резкость (1..255, шаг 1, по умолчанию 128).
# 1 — отключает/минимизирует фильтр повышения резкости, чтобы избежать ореолов вокруг линий и усиления шума.
SHARPNESS = 1

# Порядок важен: сначала отключается автоматика (Этап 1), затем задаются зависимые параметры (Этап 2).
RAW_CONTROLS: tuple[tuple[str, int], ...] = (
    ("auto_exposure", AUTO_EXPOSURE),
    ("exposure_dynamic_framerate", EXPOSURE_DYNAMIC_FRAMERATE),
    ("white_balance_automatic", WHITE_BALANCE_AUTOMATIC),
    ("power_line_frequency", POWER_LINE_FREQUENCY),
    ("exposure_time_absolute", EXPOSURE_TIME_ABSOLUTE),
    ("white_balance_temperature", WHITE_BALANCE_TEMPERATURE),
    ("gain", GAIN),
    ("brightness", BRIGHTNESS),
    ("contrast", CONTRAST),
    ("saturation", SATURATION),
    ("gamma", GAMMA),
    ("sharpness", SHARPNESS),
)

# Заводские значения по умолчанию (для --reset).
# Перед сбросом ручных значений принудительно разблокируются зависимые контролы, затем возвращается авторежим.
DEFAULT_CONTROLS: tuple[tuple[str, int], ...] = (
    ("auto_exposure", 2),
    ("white_balance_automatic", 0),
    ("exposure_time_absolute", 5),
    ("white_balance_temperature", 4650),
    ("exposure_dynamic_framerate", 0),
    ("power_line_frequency", 1),
    ("brightness", 128),
    ("contrast", 128),
    ("saturation", 128),
    ("gamma", 128),
    ("gain", 50),
    ("sharpness", 128),
    ("auto_exposure", 0),
    ("white_balance_automatic", 1),
)

CONTROL_NAMES: tuple[str, ...] = tuple(dict.fromkeys(name for name, _ in RAW_CONTROLS))


@dataclass(frozen=True)
class ApplyResult:
    """Result of applying V4L2 controls: executed commands and skipped inactive controls."""

    commands: list[str]
    skipped: list[tuple[str, int, str]]


def _ensure_v4l2_ctl() -> str:
    """Return path to v4l2-ctl or raise a clear error if v4l-utils is missing."""
    binary = shutil.which("v4l2-ctl")
    if binary is None:
        raise RuntimeError("Утилита v4l2-ctl не найдена в PATH. Установите пакет v4l-utils.")
    return binary


def apply_camera_settings(
    device: str = DEVICE,
    controls: Sequence[tuple[str, int]] = RAW_CONTROLS,
    *,
    dry_run: bool = False,
) -> ApplyResult:
    """Apply V4L2 controls in order via v4l2-ctl, skipping driver-locked inactive controls."""
    binary = "v4l2-ctl" if dry_run else _ensure_v4l2_ctl()
    executed: list[str] = []
    skipped: list[tuple[str, int, str]] = []

    for name, value in controls:
        cmd = [binary, "-d", device, "-c", f"{name}={value}"]
        executed.append(shlex.join(cmd))
        if dry_run:
            continue
        result = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if result.returncode != 0:
            detail = (result.stderr or result.stdout).strip() or f"код возврата {result.returncode}"
            if "Permission denied" in detail and "Cannot open device" not in detail:
                skipped.append((name, value, detail))
                continue
            raise RuntimeError(f"Не удалось задать {name}={value} на {device}: {detail}")

    return ApplyResult(commands=executed, skipped=skipped)


def read_camera_settings(device: str = DEVICE, names: Sequence[str] = CONTROL_NAMES) -> str:
    """Read back current values of V4L2 controls from the camera."""
    binary = _ensure_v4l2_ctl()
    cmd = [binary, "-d", device, "-C", ",".join(names)]
    result = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip() or f"код возврата {result.returncode}"
        raise RuntimeError(f"Не удалось прочитать настройки {device}: {detail}")
    return result.stdout.strip()


def _parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Применить сырые V4L2-настройки камеры для съёмки слабых спектральных линий."
    )
    parser.add_argument(
        "device",
        nargs="?",
        default=DEVICE,
        help=f"Путь к устройству V4L2 (по умолчанию {DEVICE}).",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--show", action="store_true", help="Только показать текущие значения контролов.")
    mode.add_argument("--reset", action="store_true", help="Сбросить настройки камеры на заводские значения.")
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Вывести команды v4l2-ctl без выполнения.",
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = _parse_args(argv)
    try:
        if args.show:
            print(read_camera_settings(args.device))
            return 0

        controls = DEFAULT_CONTROLS if args.reset else RAW_CONTROLS
        apply_result = apply_camera_settings(args.device, controls, dry_run=args.dry_run)
        if args.dry_run:
            for line in apply_result.commands:
                print(line)
            return 0

        for name, value, detail in apply_result.skipped:
            print(
                f"Предупреждение: пропущен {name}={value} (контрол помечен драйвером как inactive "
                f"и заблокирован с EACCES: {detail})",
                file=sys.stderr,
            )

        label = "Сброшены заводские настройки" if args.reset else "Применены сырые настройки"
        print(f"{label} для {args.device}:")
        print(read_camera_settings(args.device))
        return 0
    except RuntimeError as error:
        print(f"Ошибка: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
