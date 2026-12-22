"""Чтение серий снимков и метаданных энкодера из папок и ZIP-архивов."""

import json
import math
from contextlib import contextmanager
from io import BytesIO
from pathlib import Path, PurePosixPath
from zipfile import BadZipFile, ZipFile

import numpy as np
from PIL import Image
from PySide6.QtGui import QImage


_SUFFIXES = {".png", ".jpg", ".jpeg", ".tif", ".tiff", ".bmp"}
_MANIFEST = "positions.json"
_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


# --- Группировка кадров по позициям энкодера ---


def _groups_from_manifest(names, read, manifest):
    """Группирует файлы кадров по фактической позиции энкодера из `positions.json`."""
    groups = {}
    try:
        data = json.loads(read(manifest).decode("utf-8-sig"))
        if data["format_version"] != 1 or not isinstance(data["positions"], list):
            raise ValueError(f"{manifest}: unsupported position manifest")
        prefix = PurePosixPath(manifest).parent
        available = set(names)
        used = set()
        for entry in data["positions"]:
            name = entry["file"]
            if name is None:
                continue
            p = float(entry["actual_encoder_ticks"])
            if (
                not isinstance(name, str) or not name or "/" in name or "\\" in name
                or PurePosixPath(name).suffix.lower() not in _SUFFIXES
            ):
                raise ValueError(f"{manifest}: invalid frame filename")
            filename = str(prefix / name)
            if not math.isfinite(p) or filename not in available or filename in used:
                raise ValueError(f"{manifest}: invalid position or missing or repeated file {name}")
            groups.setdefault(p, []).append(filename)
            used.add(filename)
    except (KeyError, TypeError, OverflowError) as error:
        raise ValueError(f"{manifest}: invalid position manifest") from error
    return groups


def _groups_from_filenames(names):
    """Резервный режим для старых серий без `positions.json`: позиция берётся из имени файла."""
    groups = {}
    for name in sorted(names):
        file = PurePosixPath(name)
        if file.suffix.lower() not in _SUFFIXES:
            continue
        try:
            p = float(file.stem)
        except ValueError:
            # В той же папке может лежать уже собранное изображение спектра.
            continue
        if not math.isfinite(p) or p in groups:
            raise ValueError(f"{name}: position must be finite and unique")
        groups[p] = [name]
    return groups


def _groups(names, read, manifest=None):
    """Возвращает отсортированный словарь `{позиция_энкодера: [имена_файлов]}`."""
    groups = _groups_from_manifest(names, read, manifest) if manifest is not None else _groups_from_filenames(names)
    if not groups:
        raise ValueError("No spectral frames found")
    return dict(sorted(groups.items()))


# --- Доступ к папке или ZIP-архиву ---


def _zip_entries(archive: ZipFile) -> tuple[list[str], list[str]]:
    """Возвращает список файлов архива (без каталогов и `__MACOSX`) и найденные `positions.json`."""
    names = [
        member.filename for member in archive.infolist()
        if not member.is_dir() and "__MACOSX" not in PurePosixPath(member.filename).parts
    ]
    manifests = [name for name in names if PurePosixPath(name).name == _MANIFEST]
    if len(manifests) > 1:
        raise ValueError("Select an archive with a single scan manifest")
    return names, manifests


@contextmanager
def scan_sources(path):
    """Открывает папку или ZIP без распаковки и отдаёт `(groups, read_bytes)`."""
    path = Path(path)
    if path.is_dir():
        names = [entry.name for entry in path.iterdir() if entry.is_file()]
        manifest = _MANIFEST if _MANIFEST in names else None

        def read(name):
            return (path / name).read_bytes()

        yield _groups(names, read, manifest), read
        return
    try:
        with ZipFile(path) as archive:
            names, manifests = _zip_entries(archive)
            yield _groups(names, archive.read, manifests[0] if manifests else None), archive.read
    except BadZipFile as error:
        raise ValueError(f"{path.name}: invalid ZIP archive") from error


def _read_manifest_bytes(path: Path) -> bytes | None:
    """Читает байты `positions.json` из папки или ZIP-архива, если манифест присутствует."""
    if path.is_dir():
        manifest_path = path / _MANIFEST
        return manifest_path.read_bytes() if manifest_path.is_file() else None
    try:
        with ZipFile(path) as archive:
            _, manifests = _zip_entries(archive)
            return archive.read(manifests[0]) if manifests else None
    except BadZipFile as error:
        raise ValueError(f"{path.name}: invalid ZIP archive") from error


def scan_metadata(path):
    """Возвращает `image_format` и `frames_per_position` из `positions.json` (или значения по умолчанию)."""
    defaults = {"image_format": None, "frames_per_position": 1}
    raw = _read_manifest_bytes(Path(path))
    if raw is None:
        return defaults
    try:
        data = json.loads(raw.decode("utf-8-sig"))
    except (UnicodeDecodeError, json.JSONDecodeError):
        return defaults
    if not isinstance(data, dict):
        return defaults
    return {
        "image_format": data.get("image_format"),
        "frames_per_position": data.get("frames_per_position", 1),
    }


# --- Декодирование изображений ---


def read_rgb(name, data, *, image_format=None):
    """Декодирует изображение в массив `float32` (H, W, 3) в единицах камеры DN.

    Для 16-битных PNG используется `QImage`, чтобы не терять точность:
    - при `image_format == 'sum_rgb_uint16'` значения сохраняются как сумма без масштабирования;
    - для обычных 16-битных PNG (диапазон 0..65535) значения приводятся к 0..255 делением на `257`.
    """
    if data.startswith(_PNG_SIGNATURE) and data[24:25] == b"\x10":
        image = QImage.fromData(data, "PNG")
        if image.isNull() or image.depth() not in (16, 64):
            raise ValueError(f"{name}: cannot read 16-bit PNG without loss")
        image = image.convertToFormat(QImage.Format.Format_RGBX64)
        pixels = np.ndarray(
            (image.height(), image.width(), 4),
            dtype=np.uint16,
            buffer=image.constBits(),
            strides=(image.bytesPerLine(), 8, 2),
        )
        if image_format == "sum_rgb_uint16":
            return pixels[:, :, :3].astype(np.float32)
        return pixels[:, :, :3].astype(np.float32) / 257
    try:
        with Image.open(BytesIO(data)) as image:
            return np.asarray(image.convert("RGB"), dtype=np.float32)
    except OSError as error:
        raise ValueError(f"{name}: cannot decode image") from error
