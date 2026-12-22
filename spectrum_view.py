"""Вкладка обработки и предпросмотра спектров для настольного приложения.

Тяжёлые расчёты (сшивка спектра и построение калибровки) выполняются в фоновом
потоке через `ThreadPoolExecutor`, а готовность результата опрашивается таймером Qt.
"""

from concurrent.futures import Future, ThreadPoolExecutor
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory

from PySide6.QtCore import QRect, Qt, QTimer, QUrl, Signal
from PySide6.QtGui import QDesktopServices, QImage, QPainter
from PySide6.QtWidgets import (
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QMenu,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


# --- Фоновые задачи обработки ---


def _process_series(series: Path, calibration: Path) -> Path:
    """Собирает спектр из папки/ZIP, атомарно сохраняет `spectrum.png` и `spectrum.csv`."""
    from spectral_pipeline.calibrate import load_calibration
    from spectral_pipeline.spectrum import build_spectrum, draw_spectrum, write_spectrum_csv

    model = load_calibration(calibration)
    spectrum = build_spectrum(series, model, extrapolate=True)
    output = series / "spectrum_result" if series.is_dir() else series.with_name(f"{series.stem}_spectrum_result")
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output) as temp:
        image = Path(temp) / "spectrum.png"
        table = image.with_suffix(".csv")
        draw_spectrum(image, spectrum)
        write_spectrum_csv(table, spectrum)
        table.replace(output / table.name)
        return image.replace(output / image.name)


def _check_calibration(path: Path) -> Path:
    """Проверяет корректность файла калибровки и возвращает его путь."""
    from spectral_pipeline.calibrate import load_calibration

    load_calibration(path)
    return path


def _build_calibration(
    sources: list[Path], focus_samples: Path | list[Path] | None, output: Path | None = None, lamp: str = "neon",
) -> Path:
    """Рассчитывает `calibration.json` по эталонным сериям и необязательным замерам фокуса."""
    from spectral_pipeline.calibrate import build

    if output is None:
        parent = sources[0].parent
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output = parent / f"calibration_model_{stamp}"
        suffix = 2
        while output.exists():
            output = parent / f"calibration_model_{stamp}_{suffix}"
            suffix += 1
    build(sources, output, focus_samples=focus_samples, lamp=lamp)
    return output / "calibration.json"


# --- Виджеты вкладки ---


class _SpectrumPreview(QWidget):
    """Область отображения итогового изображения спектра с сохранением пропорций."""
    def __init__(self):
        super().__init__()
        self._image = QImage()
        self.setMinimumSize(280, 100)
        self.setAccessibleName("Изображение спектра со шкалой длин волн")

    def set_image(self, image: QImage):
        self._image = image
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), self.palette().base())
        area = self.rect().adjusted(12, 12, -12, -12)
        if self._image.isNull():
            painter.setPen(self.palette().text().color())
            painter.drawText(area, Qt.AlignmentFlag.AlignCenter, "Здесь появится собранный спектр")
            return
        size = self._image.size().scaled(area.size(), Qt.AspectRatioMode.KeepAspectRatio)
        target = QRect(area.topLeft(), size)
        target.moveCenter(area.center())
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        painter.drawImage(target, self._image)


class _CalibrationDialog(QDialog):
    """Диалог выбора лампы, эталонных серий и файлов замеров фокуса для сборки калибровки."""
    def __init__(self, parent):
        super().__init__(parent)
        self.setWindowTitle("Собрать калибровку по эталонным сериям")
        self.resize(560, 330)
        self.focus_samples: list[Path] | None = None
        layout = QVBoxLayout(self)
        lamp_row = QHBoxLayout()
        lamp_row.addWidget(QLabel("Лампа калибровки:"))
        self.lamp = QComboBox()
        self.lamp.addItem("Неон (585–725 нм)", "neon")
        self.lamp.addItem("Ртуть (365–710 нм)", "mercury")
        self.lamp.addItem("Неон + Ртуть (365–725 нм)", "neon+mercury")
        lamp_row.addWidget(self.lamp, 1)
        layout.addLayout(lamp_row)
        self.sources = QListWidget()
        self.sources.setAccessibleName("Эталонные серии снимков для калибровки")
        layout.addWidget(self.sources, 1)
        inputs = QHBoxLayout()
        directory = QPushButton("Добавить папку…")
        directory.clicked.connect(self._add_directory)
        archives = QPushButton("Добавить ZIP…")
        archives.clicked.connect(self._add_archives)
        remove = QPushButton("Убрать выбранную")
        remove.clicked.connect(self._remove_source)
        for button in (directory, archives, remove):
            inputs.addWidget(button)
        layout.addLayout(inputs)
        focus_row = QHBoxLayout()
        choose_focus = QPushButton("Добавить замеры фокуса…")
        choose_focus.clicked.connect(self._choose_focus)
        self.focus_name = QLabel("Без замеров фокуса")
        self.focus_name.setWordWrap(True)
        focus_row.addWidget(choose_focus)
        focus_row.addWidget(self.focus_name, 1)
        layout.addLayout(focus_row)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        self.confirm = buttons.button(QDialogButtonBox.StandardButton.Ok)
        self.confirm.setText("Собрать")
        self.confirm.setEnabled(False)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def selected_lamp(self) -> str:
        return self.lamp.currentData() or "neon"

    def scan_paths(self) -> list[Path]:
        return [Path(self.sources.item(index).text()) for index in range(self.sources.count())]

    def _add_paths(self, paths: list[str]):
        current = set(self.scan_paths())
        for value in paths:
            path = Path(value).resolve()
            if path not in current:
                self.sources.addItem(str(path))
                current.add(path)
        self.confirm.setEnabled(bool(current))

    def _add_directory(self):
        path = QFileDialog.getExistingDirectory(self, "Выберите папку с эталонной серией")
        if path:
            self._add_paths([path])

    def _add_archives(self):
        paths, _ = QFileDialog.getOpenFileNames(self, "Выберите эталонные серии", filter="Архивы ZIP (*.zip)")
        self._add_paths(paths)

    def _remove_source(self):
        index = self.sources.currentRow()
        if index >= 0:
            self.sources.takeItem(index)
        self.confirm.setEnabled(self.sources.count() > 0)

    def _choose_focus(self):
        paths, _ = QFileDialog.getOpenFileNames(
            self, "Выберите файлы с замерами фокуса", filter="Замеры фокуса (*.json *.csv)",
        )
        if paths:
            self.focus_samples = [Path(p) for p in paths]
            self.focus_name.setText(", ".join(p.name for p in self.focus_samples))


class SpectrumView(QWidget):
    """Управляет меню файлов, фоновым запуском обработки и показом готового спектра."""
    calibration_changed = Signal(object)
    result_ready = Signal(object)
    busy_changed = Signal(bool)

    def __init__(self, calibration_path: Path, parent=None):
        super().__init__(parent)
        self._calibration_path = Path(calibration_path)
        self._acquisition_active = False
        self._future: Future | None = None
        self._kind = ""
        self._result: Path | None = None
        self._closed = False
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="spectrometer-spectrum")
        self._poll = QTimer(self)
        self._poll.setInterval(50)
        self._poll.timeout.connect(self._collect_result)

        self.file_menu = QMenu("Файлы", self)
        open_folder = self.file_menu.addAction("Папка серии…", self._open_folder)
        open_archive = self.file_menu.addAction("ZIP серии…", self._open_archive)
        calibration = self.file_menu.addAction("Файл калибровки…", self._select_calibration)
        build_calibration = self.file_menu.addAction("Собрать калибровку…", self._choose_calibration_inputs)
        self._actions = (open_folder, open_archive, calibration, build_calibration)
        self.file_menu.addSeparator()
        self._model_name = self.file_menu.addAction("")
        self._model_name.setEnabled(False)
        self._show_calibration_name()
        self._open_result = self.file_menu.addAction("Открыть папку результата", self._open_result_folder)
        self._open_result.setEnabled(False)

        layout = QVBoxLayout(self)
        self.preview = _SpectrumPreview()
        layout.addWidget(self.preview, 1)
        self.status = QLabel("Откройте серию или завершите измерение в приложении.")
        self.status.setTextFormat(Qt.TextFormat.PlainText)
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.status)

    @property
    def busy(self) -> bool:
        return self._future is not None

    def set_acquisition_active(self, active: bool):
        self._acquisition_active = active
        self._update_actions()

    def process_scan(self, path: Path) -> bool:
        series = Path(path)
        return self._submit(
            "spectrum", f"Обработка серии {series.name}…", _process_series, series, self._calibration_path
        )

    def process_calibration(self, path: Path, *, lamp: str = "neon") -> bool:
        return self._submit(
            "calibration", "Автокалибровка: расчёт модели длины волны и фокуса…",
            _build_calibration, [path], path / "positions.json", path, lamp,
        )

    def _open_folder(self):
        path = QFileDialog.getExistingDirectory(self, "Выберите папку со снимками спектра")
        if path:
            self.process_scan(Path(path))

    def _open_archive(self):
        path, _ = QFileDialog.getOpenFileName(self, "Выберите архив со снимками спектра", filter="Архивы ZIP (*.zip)")
        if path:
            self.process_scan(Path(path))

    def _select_calibration(self):
        path, _ = QFileDialog.getOpenFileName(self, "Выберите модель длин волн", filter="Калибровка JSON (*.json)")
        if path:
            self._submit("calibration", "Проверка калибровки…", _check_calibration, Path(path))

    def _choose_calibration_inputs(self):
        dialog = _CalibrationDialog(self)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            self._submit(
                "calibration", "Расчёт калибровки по выбранным сериям…",
                _build_calibration, dialog.scan_paths(), dialog.focus_samples, None, dialog.selected_lamp(),
            )
        dialog.deleteLater()

    def _show_calibration_name(self):
        name = self._calibration_path.name.replace("&", "&&")
        self._model_name.setText(f"Модель длин волн: {name}")
        self._model_name.setToolTip(str(self._calibration_path))

    def _submit(self, kind, message, work, *args) -> bool:
        if self._closed or self.busy or self._acquisition_active:
            return False
        self._kind = kind
        self._future = self._executor.submit(work, *args)
        self.status.setText(message)
        self._update_actions()
        self.busy_changed.emit(True)
        self._poll.start()
        return True

    def _update_actions(self):
        for action in self._actions:
            action.setEnabled(not self.busy and not self._acquisition_active and not self._closed)

    def _apply_spectrum_result(self, result: Path) -> None:
        """Загружает готовое изображение спектра, показывает его и открывает папку результата."""
        image = QImage(str(result))
        if image.isNull():
            raise ValueError(f"не удалось открыть {result.name}")
        self.preview.set_image(image)
        self._result = result
        self._open_result.setEnabled(True)
        self.status.setText(f"Сохранены PNG и CSV в {result.parent}")
        if not self._open_result_folder():
            self.status.setText(f"Сохранены PNG и CSV в {result.parent}. Не удалось открыть папку.")
        self.result_ready.emit(result)

    def _apply_calibration_result(self, result: Path) -> None:
        """Сохраняет путь к новой модели калибровки и уведомляет главное окно."""
        self._calibration_path = result
        self._show_calibration_name()
        self.status.setText(f"Калибровка выбрана: {result}")
        self.calibration_changed.emit(result)

    def _collect_result(self):
        """Проверяет завершение фоновой задачи и применяет результат в потоке GUI."""
        future = self._future
        if future is None or not future.done():
            return
        self._future = None
        self._poll.stop()
        try:
            result = future.result()
            if self._kind == "spectrum":
                self._apply_spectrum_result(result)
            else:
                self._apply_calibration_result(result)
        except Exception as error:
            self.status.setText(f"Ошибка обработки: {error}")
        self._update_actions()
        self.busy_changed.emit(False)

    def _open_result_folder(self) -> bool:
        return self._result is not None and QDesktopServices.openUrl(
            QUrl.fromLocalFile(str(self._result.parent.resolve()))
        )

    def shutdown(self):
        self._closed = True
        self._poll.stop()
        self._future = None
        self._executor.shutdown(wait=False, cancel_futures=True)
