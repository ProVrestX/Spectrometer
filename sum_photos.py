"""Сложение (стекинг) изображений из папки с необязательным вычитанием фона.

Поддерживает режимы:
- `sum` — сумма пикселей с отсечкой 0..255;
- `mean` — среднее арифметическое кадров (0..255);
- `normalize` — масштабирование так, чтобы максимум попал в 255;
- `sum16` — сумма без потерь в 16-битном RGB PNG (0..65535).
"""

from __future__ import annotations

import argparse
import struct
import sys
import zlib
from pathlib import Path

import numpy as np
from PIL import Image

IMAGE_EXTENSIONS = frozenset({".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff", ".webp"})
MODES = ("sum", "mean", "normalize", "sum16")


# --- Поиск файлов ---

def _collect_images(folder: Path) -> list[Path]:
    """Возвращает отсортированный список изображений из каталога `folder`."""
    if not folder.exists():
        raise FileNotFoundError(f"Папка не найдена: {folder}")
    if not folder.is_dir():
        raise NotADirectoryError(f"Указан не каталог: {folder}")

    files = sorted(
        p for p in folder.iterdir()
        if p.is_file() and p.suffix.lower() in IMAGE_EXTENSIONS
    )
    if not files:
        raise ValueError(f"В папке {folder} нет поддерживаемых изображений.")
    return files


def _collect_background(background: Path) -> list[Path]:
    """Принимает один файл фона или папку с темновыми кадрами."""
    if not background.exists():
        raise FileNotFoundError(f"Фон не найден: {background}")
    if background.is_dir():
        return _collect_images(background)
    if not background.is_file():
        raise ValueError(f"Указан некорректный путь для фона: {background}")
    return [background]


# --- Чтение, накопление и сохранение ---

def _accumulate(files: list[Path], expected_size: tuple[int, int] | None = None) -> tuple[np.ndarray, tuple[int, int]]:
    """Поочерёдно читает кадры в RGB и суммирует их в `uint32` с проверкой совпадения размеров."""
    # Складываем RGB в uint32, чтобы избежать переполнения 8-битных каналов при стекинге.
    acc: np.ndarray | None = None
    for path in files:
        with Image.open(path) as img:
            rgb = img.convert("RGB")
            if expected_size is None:
                expected_size = rgb.size
            elif rgb.size != expected_size:
                raise ValueError(
                    f"Размер {path.name} ({rgb.size[0]}x{rgb.size[1]}) отличается от "
                    f"ожидаемого ({expected_size[0]}x{expected_size[1]})."
                )
            if acc is None:
                w, h = expected_size
                acc = np.zeros((h, w, 3), dtype=np.uint32)
            acc += np.asarray(rgb, dtype=np.uint32)

    assert acc is not None and expected_size is not None
    return acc, expected_size


def _png_chunk(chunk_type: bytes, data: bytes) -> bytes:
    """Формирует один PNG-чанк формата `[длина][тип][данные][CRC32]`."""
    crc = zlib.crc32(chunk_type + data) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + chunk_type + data + struct.pack(">I", crc)


def _write_png_rgb16(path: Path, width: int, height: int, rgb16_be: bytes) -> None:
    """Записывает 16-битный RGB PNG напрямую из буфера big-endian RRGGBB (без потерь).

    Перед каждой строкой добавляется байт фильтра PNG `0` (None).
    """
    stride = width * 6
    raw = bytearray((stride + 1) * height)
    src = memoryview(rgb16_be)
    for y in range(height):
        dst_off = y * (stride + 1) + 1
        src_off = y * stride
        raw[dst_off : dst_off + stride] = src[src_off : src_off + stride]

    ihdr = struct.pack(">IIBBBBB", width, height, 16, 2, 0, 0, 0)
    png = (
        b"\x89PNG\r\n\x1a\n"
        + _png_chunk(b"IHDR", ihdr)
        + _png_chunk(b"IDAT", zlib.compress(bytes(raw), level=6))
        + _png_chunk(b"IEND", b"")
    )
    path.write_bytes(png)


def sum_photos(
    folder: str | Path,
    *,
    output: str | Path | None = None,
    mode: str = "sum",
    background: str | Path | None = None,
) -> tuple[Path, int]:
    """Складывает все кадры из *folder* (опционально вычитая *background*) и сохраняет результат."""
    if mode not in MODES:
        raise ValueError(f"Неизвестный режим '{mode}'. Допустимо: {', '.join(MODES)}.")

    folder_path = Path(folder)
    files = _collect_images(folder_path)
    bg_files = _collect_background(Path(background)) if background is not None else None

    if output is not None:
        out_path = Path(output)
    else:
        resolved = folder_path.expanduser().resolve()
        out_path = resolved.parent / f"photo_{resolved.name}.png"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    acc, (width, height) = _accumulate(files)
    net = acc.astype(np.float64)
    if bg_files:
        bg_acc, _ = _accumulate(bg_files, expected_size=(width, height))
        # Масштабируем сумму фона под число кадров серии, если количество файлов отличается.
        net = np.maximum(net - bg_acc.astype(np.float64) * (len(files) / len(bg_files)), 0.0)

    if mode == "sum16":
        _write_png_rgb16(out_path, width, height, np.rint(net).clip(0, 65535).astype(">u2").tobytes())
        return out_path, len(files)

    if mode == "sum":
        result = np.rint(net).clip(0, 255).astype(np.uint8)
    elif mode == "mean":
        result = np.rint(net / len(files)).clip(0, 255).astype(np.uint8)
    else:
        peak = float(net.max())
        result = np.rint(net * (255.0 / peak)).clip(0, 255).astype(np.uint8) if peak > 0 else np.zeros((height, width, 3), dtype=np.uint8)

    Image.fromarray(result, mode="RGB").save(out_path)
    return out_path, len(files)


# --- CLI ---

def main(argv: list[str] | None = None) -> int:
    """Точка входа CLI для сложения папки с кадрами."""
    parser = argparse.ArgumentParser(
        description="Суммировать все фото в указанной папке и сохранить как photo_<папка>.png."
    )
    parser.add_argument("folder", help="Путь к папке с фотографиями.")
    parser.add_argument("-o", "--output", default=None, help="Путь сохранения (по умолчанию photo_<папка>.png рядом).")
    parser.add_argument("-b", "--background", "--dark", dest="background", default=None, help="Фото фона или папка с фоном.")
    parser.add_argument(
        "-m", "--mode", choices=MODES, default="sum",
        help="Режим: sum (0..255), mean (среднее), normalize (нормировка к 255), sum16 (16-бит PNG).",
    )
    args = parser.parse_args(argv)

    try:
        out_path, count = sum_photos(args.folder, output=args.output, mode=args.mode, background=args.background)
    except (OSError, ValueError) as error:
        print(f"Ошибка: {error}", file=sys.stderr)
        return 1

    bg_note = f" (фон вычтен: {args.background})" if args.background is not None else ""
    print(f"Просуммировано фото: {count}{bg_note} -> {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
