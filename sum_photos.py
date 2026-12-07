"""Сложение (стекинг) всех изображений из указанной папки в один файл photo_<папка>.png."""

from __future__ import annotations

import argparse
import struct
import sys
import zlib
from array import array
from pathlib import Path

IMAGE_EXTENSIONS = frozenset({".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff", ".webp"})
MODES = ("sum", "mean", "normalize", "sum16")


def _collect_images(folder: Path) -> list[Path]:
    if not folder.exists():
        raise FileNotFoundError(f"Папка не найдена: {folder}")
    if not folder.is_dir():
        raise NotADirectoryError(f"Указан не каталог: {folder}")

    files = sorted(
        path
        for path in folder.iterdir()
        if path.is_file() and path.suffix.lower() in IMAGE_EXTENSIONS
    )
    if not files:
        raise ValueError(f"В папке {folder} нет поддерживаемых изображений.")
    return files


def _collect_background_images(background: Path) -> list[Path]:
    if not background.exists():
        raise FileNotFoundError(f"Фон не найден: {background}")
    if background.is_dir():
        return _collect_images(background)
    if not background.is_file():
        raise ValueError(f"Указан некорректный путь для фона: {background}")
    return [background]


def _default_output_path(folder: Path) -> Path:
    resolved = folder.expanduser().resolve()
    return resolved.parent / f"photo_{resolved.name}.png"


def _png_chunk(chunk_type: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(chunk_type + data) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + chunk_type + data + struct.pack(">I", crc)


def _write_png_rgb16(path: Path, width: int, height: int, rgb16_be: bytes) -> None:
    """Write an uncompressed-filter 16-bit RGB PNG from big-endian RRGGBB scanlines."""
    stride = width * 6
    raw = bytearray((stride + 1) * height)
    src_view = memoryview(rgb16_be)
    dst_stride = stride + 1
    for y in range(height):
        dst_off = y * dst_stride + 1
        src_off = y * stride
        raw[dst_off : dst_off + stride] = src_view[src_off : src_off + stride]

    ihdr = struct.pack(">IIBBBBB", width, height, 16, 2, 0, 0, 0)
    png_data = (
        b"\x89PNG\r\n\x1a\n"
        + _png_chunk(b"IHDR", ihdr)
        + _png_chunk(b"IDAT", zlib.compress(bytes(raw), level=6))
        + _png_chunk(b"IEND", b"")
    )
    path.write_bytes(png_data)


def _accumulate_numpy(
    files: list[Path],
    expected_size: tuple[int, int] | None = None,
):
    import numpy as np
    from PIL import Image

    acc: np.ndarray | None = None
    for path in files:
        with Image.open(path) as img:
            rgb = img.convert("RGB")
            if expected_size is None:
                expected_size = rgb.size
                width, height = expected_size
                acc = np.zeros((height, width, 3), dtype=np.uint32)
            elif rgb.size != expected_size:
                raise ValueError(
                    f"Размер {path.name} ({rgb.size[0]}x{rgb.size[1]}) отличается от "
                    f"ожидаемого ({expected_size[0]}x{expected_size[1]})."
                )
            elif acc is None:
                width, height = expected_size
                acc = np.zeros((height, width, 3), dtype=np.uint32)
            acc += np.asarray(rgb, dtype=np.uint32)

    assert acc is not None and expected_size is not None
    return acc, expected_size


def _sum_with_numpy(
    files: list[Path],
    output: Path,
    mode: str,
    bg_files: list[Path] | None = None,
) -> None:
    import numpy as np
    from PIL import Image

    acc, expected_size = _accumulate_numpy(files)
    width, height = expected_size

    net = acc.astype(np.float64)
    if bg_files:
        bg_acc, _ = _accumulate_numpy(bg_files, expected_size=expected_size)
        net = np.maximum(net - bg_acc.astype(np.float64) * (len(files) / len(bg_files)), 0.0)

    if mode == "sum16":
        clipped16 = np.rint(net).clip(0, 65535).astype(">u2")
        _write_png_rgb16(output, width, height, clipped16.tobytes())
        return

    if mode == "sum":
        result = np.rint(net).clip(0, 255).astype(np.uint8)
    elif mode == "mean":
        result = np.rint(net / len(files)).clip(0, 255).astype(np.uint8)
    else:  # normalize
        peak = float(net.max())
        if peak > 0:
            result = np.rint(net * (255.0 / peak)).clip(0, 255).astype(np.uint8)
        else:
            result = np.zeros((height, width, 3), dtype=np.uint8)

    Image.fromarray(result, mode="RGB").save(output)


def _sum_with_qt(
    files: list[Path],
    output: Path,
    mode: str,
    bg_files: list[Path] | None = None,
) -> None:
    from PySide6.QtCore import Qt
    from PySide6.QtGui import QImage, QPainter

    def load_rgb(path: Path, expected: tuple[int, int] | None) -> QImage:
        image = QImage(str(path))
        if image.isNull():
            raise ValueError(f"Не удалось прочитать изображение: {path}")
        size = (image.width(), image.height())
        if expected is not None and size != expected:
            raise ValueError(
                f"Размер {path.name} ({size[0]}x{size[1]}) отличается от "
                f"ожидаемого ({expected[0]}x{expected[1]})."
            )
        return image

    first = load_rgb(files[0], None)
    width, height = first.width(), first.height()
    expected = (width, height)

    if mode == "sum" and not bg_files:
        canvas = QImage(width, height, QImage.Format.Format_RGB32)
        canvas.fill(Qt.GlobalColor.black)
        painter = QPainter(canvas)
        painter.setCompositionMode(QPainter.CompositionMode.CompositionMode_Plus)
        try:
            painter.drawImage(0, 0, first)
            for path in files[1:]:
                painter.drawImage(0, 0, load_rgb(path, expected))
        finally:
            painter.end()
        if not canvas.save(str(output)):
            raise OSError(f"Не удалось сохранить файл: {output}")
        return

    total = width * height * 3
    row_bytes = width * 3

    def accumulate_images(paths: list[Path], preloaded_first: QImage | None = None) -> array:
        acc = array("I", [0]) * total

        def add_image(image: QImage) -> None:
            rgb = image.convertToFormat(QImage.Format.Format_RGB888)
            bpl = rgb.bytesPerLine()
            bits = memoryview(rgb.constBits())
            for y in range(height):
                src_off = y * bpl
                dst_off = y * row_bytes
                row = bits[src_off : src_off + row_bytes]
                for i in range(row_bytes):
                    acc[dst_off + i] += row[i]

        start = 0
        if preloaded_first is not None:
            add_image(preloaded_first)
            start = 1
        for path in paths[start:]:
            add_image(load_rgb(path, expected))
        return acc

    acc = accumulate_images(files, first)
    if bg_files:
        bg_acc = accumulate_images(bg_files)
        factor = len(files) / len(bg_files)
        net = [max(0.0, acc[i] - bg_acc[i] * factor) for i in range(total)]
    else:
        net = [float(v) for v in acc]

    if mode == "sum16":
        out16 = array("H", (min(65535, int(round(v))) for v in net))
        if sys.byteorder == "little":
            out16.byteswap()
        _write_png_rgb16(output, width, height, out16.tobytes())
        return

    count = len(files)
    if mode == "sum":
        out8 = bytes(min(255, int(round(v))) for v in net)
    elif mode == "mean":
        out8 = bytes(min(255, int(round(v / count))) for v in net)
    else:  # normalize
        peak = max(net)
        if peak > 0:
            scale = 255.0 / peak
            out8 = bytes(min(255, int(round(v * scale))) for v in net)
        else:
            out8 = bytes(total)

    out_image = QImage(out8, width, height, row_bytes, QImage.Format.Format_RGB888)
    if not out_image.save(str(output)):
        raise OSError(f"Не удалось сохранить файл: {output}")


def sum_photos(
    folder: str | Path,
    *,
    output: str | Path | None = None,
    mode: str = "sum",
    background: str | Path | None = None,
) -> tuple[Path, int]:
    """Sum all images in *folder*, optionally subtracting *background*, and save to *output*."""
    if mode not in MODES:
        raise ValueError(f"Неизвестный режим '{mode}'. Допустимо: {', '.join(MODES)}.")

    folder_path = Path(folder)
    files = _collect_images(folder_path)
    bg_files = _collect_background_images(Path(background)) if background is not None else None
    out_path = Path(output) if output is not None else _default_output_path(folder_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    try:
        import numpy  # noqa: F401
        from PIL import Image  # noqa: F401
    except ImportError:
        _sum_with_qt(files, out_path, mode, bg_files)
    else:
        _sum_with_numpy(files, out_path, mode, bg_files)

    return out_path, len(files)


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Суммировать все фото в указанной папке и сохранить как photo_<папка>.png."
    )
    parser.add_argument("folder", help="Путь к папке с фотографиями.")
    parser.add_argument(
        "-o",
        "--output",
        default=None,
        help="Путь для сохранения результата (по умолчанию photo_<название_папки>.png рядом с папкой).",
    )
    parser.add_argument(
        "-b",
        "--background",
        "--dark",
        dest="background",
        default=None,
        help="Путь к фото темнового фона или папке с фоновыми кадрами для вычитания.",
    )
    parser.add_argument(
        "-m",
        "--mode",
        choices=MODES,
        default="sum",
        help=(
            "Режим сложения: sum (сумма 0..255, по умолчанию), "
            "mean (усреднение), normalize (нормировка максимума к 255), "
            "sum16 (точная сумма в 16-битный PNG)."
        ),
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    try:
        out_path, count = sum_photos(
            args.folder,
            output=args.output,
            mode=args.mode,
            background=args.background,
        )
    except (OSError, ValueError) as error:
        print(f"Ошибка: {error}", file=sys.stderr)
        return 1

    bg_note = f" (фон вычтен: {args.background})" if args.background is not None else ""
    print(f"Просуммировано фото: {count}{bg_note} -> {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
