"""Decode image series using the recorded encoder positions from the instrument."""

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


def _groups(names, read, manifest=None):
    groups = {}
    if manifest is not None:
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
    else:
        for name in sorted(names):
            file = PurePosixPath(name)
            if file.suffix.lower() not in _SUFFIXES:
                continue
            try:
                p = float(file.stem)
            except ValueError:
                # The same directory may contain a previously assembled spectrum.
                continue
            if not math.isfinite(p) or p in groups:
                raise ValueError(f"{name}: position must be finite and unique")
            groups[p] = [name]
    if not groups:
        raise ValueError("No spectral frames found")
    return dict(sorted(groups.items()))


@contextmanager
def scan_sources(path):
    """Keep the original image payloads accessible without extracting ZIP archives."""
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
            names = [
                member.filename for member in archive.infolist()
                if not member.is_dir() and "__MACOSX" not in PurePosixPath(member.filename).parts
            ]
            manifests = [name for name in names if PurePosixPath(name).name == _MANIFEST]
            if len(manifests) > 1:
                raise ValueError("Select an archive with a single scan manifest")
            yield _groups(names, archive.read, manifests[0] if manifests else None), archive.read
    except BadZipFile as error:
        raise ValueError(f"{path.name}: invalid ZIP archive") from error


def scan_metadata(path):
    """Return image_format and frames_per_position recorded in the scan manifest, if any."""
    defaults = {"image_format": None, "frames_per_position": 1}
    path = Path(path)
    raw = None
    if path.is_dir():
        manifest_path = path / _MANIFEST
        if manifest_path.is_file():
            raw = manifest_path.read_bytes()
    else:
        try:
            with ZipFile(path) as archive:
                manifests = [
                    member.filename for member in archive.infolist()
                    if not member.is_dir()
                    and "__MACOSX" not in PurePosixPath(member.filename).parts
                    and PurePosixPath(member.filename).name == _MANIFEST
                ]
                if len(manifests) > 1:
                    raise ValueError("Select an archive with a single scan manifest")
                if manifests:
                    raw = archive.read(manifests[0])
        except BadZipFile as error:
            raise ValueError(f"{path.name}: invalid ZIP archive") from error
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


def read_rgb(name, data, *, image_format=None):
    """Read RGB as floating-point camera DN (or unscaled sum DN when image_format == 'sum_rgb_uint16')."""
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
