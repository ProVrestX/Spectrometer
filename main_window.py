"""Главное окно настольного приложения управления спектрометром.

Объединяет основные подсистемы:
- `BoardSerial` — связь с платой Teensy и ручное управление призмой и матрицей;
- `CameraController` — просмотр видео, одиночные снимки и сумма `SERIES_PHOTO_COUNT` кадров;
- `AutofocusController` и `CalibrationController` — автофокус, калибровка и съёмка спектра;
- `SpectrumView` — фоновая обработка серий и выбор файла калибровки.
"""

import math
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np

from PySide6.QtCore import QLocale, QSize, Qt, QTimer
from PySide6.QtGui import QColor, QDoubleValidator, QImage, QImageWriter, QIntValidator, QPainter
from PySide6.QtSerialPort import QSerialPortInfo
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSplitter,
    QTabWidget,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from autofocus import AutofocusController, FOCUS_DEFAULT_STEP, MATRIX_MAX, MATRIX_MIN
from board_protocol import LONG_MAX, MAX_MOVE_DELTA
from board_serial import BoardSerial
from calibration import AUTO_FOCUS_MERCURY_START, CalibrationController, MAX_FRAMES_PER_POSITION, _rgb8
from camera import CameraController
from spectral_pipeline.focus import focus_position
from spectrum_view import SpectrumView

# --- Настройки ---

PHOTO_DIR = Path(__file__).resolve().parent / "photo"
CALIBRATION_FILE = Path(__file__).resolve().parent / "spectral_pipeline" / "reference_calibration.json"
CALIBRATION_RANGES = {
    "neon": (155, 370),
    "mercury": (180, 685),
}
DEFAULT_CALIBRATION_RANGE = CALIBRATION_RANGES["neon"]
SERIES_PHOTO_COUNT = 16
SERIES_FRAME_TIMEOUT_MS = 5000
ENABLE_PNG_COMPRESSION = True  # False — без сжатия (быстрее); True — уровень PNG_COMPRESSION
PNG_COMPRESSION = 15           # 0..100 (15 — быстрое сжатие, -1 — по умолчанию Qt)

BOARD_ACTIVITY = {
    "waiting": "Ожидаем ответ платы",
    "homing": "Поиск нуля. Позиция обновится по завершении",
    "backoff": "Автоматический отход от концевика",
    "stopping": "STOP отправлен, ждём подтверждения платы",
    "verifying": "Читаем состояние платы",
    "uncertain": "Состояние платы требует проверки",
}

_STOP_STYLE = (
    "QPushButton:enabled { background: #ad2525; color: white; font-weight: bold; "
    "border: 1px solid #8a1e1e; border-radius: 4px; padding: 5px 16px; } "
    "QPushButton:hover { background: #942020; } "
    "QPushButton:focus { border: 2px solid #ffd1d1; }"
)


# --- Калибровка длин волн и сохранение PNG ---

def _save_png(image: QImage, path: Path) -> bool:
    """Сохраняет `QImage` в PNG с учётом настроек сжатия `ENABLE_PNG_COMPRESSION` / `PNG_COMPRESSION`."""
    writer = QImageWriter(str(path), b"png")
    if not ENABLE_PNG_COMPRESSION:
        writer.setCompression(0)
    elif PNG_COMPRESSION >= 0:
        writer.setCompression(PNG_COMPRESSION)
    return writer.write(image)


@dataclass(frozen=True)
class WavelengthCalibration:
    """Преобразование между показанием энкодера, пикселем `x`, длиной волны и фокусом матрицы.

    Сквозная координата кадра: `q = encoder + (x_max - x) / pixels_per_tick`.
    """
    x_max: float
    pixels_per_tick: float
    c0: float
    c1: float
    c2: float
    q_min: float = -math.inf
    q_max: float = math.inf
    focus_model: dict | None = None
    coefficients: tuple[float, ...] = ()
    polynomial_origin: float = 0.0
    polynomial_scale: float = 1.0

    def _coefs(self) -> tuple[float, ...]:
        return self.coefficients or (self.c0, self.c1, self.c2)

    def wavelength_nm(self, encoder: float, x: float) -> float:
        q = encoder + (self.x_max - x) / self.pixels_per_tick
        t = (q - self.polynomial_origin) / self.polynomial_scale
        value = 0.0
        for coef in reversed(self._coefs()):
            value = value * t + coef
        return value

    def frame_wavelengths_nm(self, encoder: float) -> tuple[float, float, float]:
        return (
            self.wavelength_nm(encoder, 0.0),
            self.wavelength_nm(encoder, self.x_max / 2.0),
            self.wavelength_nm(encoder, self.x_max),
        )

    def _invert_quadratic(self, wavelength: float, q0: float) -> float:
        """Аналитическое обращение квадратичной модели на монотонной ветви от нуля энкодера."""
        difference = wavelength - self.wavelength_nm(0, self.x_max / 2)
        slope = self.c1 + 2 * self.c2 * q0
        discriminant = slope * slope + 4 * self.c2 * difference
        if slope == 0 or discriminant <= 0:
            raise ValueError("Для этой длины волны нет однозначной позиции по калибровке.")
        # Устойчивая форма корня выбирает физическую монотонную ветвь.
        return 2 * difference / (slope + math.copysign(math.sqrt(discriminant), slope))

    def _invert_polynomial(self, wavelength: float, q0: float) -> float:
        """Численное обращение полинома степени > 2 методом бисекции на монотонном участке."""
        coefs = self._coefs()

        def slope_at(p: float) -> float:
            t = (p + q0 - self.polynomial_origin) / self.polynomial_scale
            deriv = 0.0
            for power, coef in enumerate(coefs[1:], 1):
                deriv += power * coef * (t ** (power - 1))
            return deriv / self.polynomial_scale

        p_max_limit = min(float(MAX_MOVE_DELTA), 5000.0)
        if math.isfinite(self.q_min) and math.isfinite(self.q_max):
            p_mid = min(p_max_limit, max(0.0, 0.5 * (self.q_min + self.q_max) - q0))
        else:
            p_mid = 270.0
        slope_mid = slope_at(p_mid)
        if slope_mid == 0.0:
            raise ValueError("Для этой длины волны нет однозначной позиции по калибровке.")

        # Расширяем интервал от середины калибровки, пока знак производной не сменится.
        p_lo = p_mid
        while p_lo - 1.0 >= -0.5 and slope_at(p_lo - 1.0) * slope_mid > 0:
            p_lo -= 1.0
        if p_lo > -0.5 and slope_at(-0.5) * slope_mid > 0:
            p_lo = -0.5
        p_hi = p_mid
        while p_hi + 1.0 <= p_max_limit and slope_at(p_hi + 1.0) * slope_mid > 0:
            p_hi += 1.0
        wl_lo = self.wavelength_nm(p_lo, self.x_max / 2.0)
        wl_hi = self.wavelength_nm(p_hi, self.x_max / 2.0)
        if not min(wl_lo, wl_hi) <= wavelength <= max(wl_lo, wl_hi):
            raise ValueError("Длина волны вне диапазона пересчёта от нуля призмы.")

        lo, hi = p_lo, p_hi
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            wl_mid = self.wavelength_nm(mid, self.x_max / 2.0)
            if (wl_mid - wavelength) * slope_mid > 0:
                hi = mid
            else:
                lo = mid
        return 0.5 * (lo + hi)

    def encoder_for_center(self, wavelength: float, *, extrapolate: bool = True) -> int:
        """Находит позицию энкодера (в тиках), при которой заданная длина волны окажется в центре кадра."""
        if not math.isfinite(wavelength) or wavelength <= 0:
            raise ValueError("Укажите положительную длину волны.")
        q0 = self.x_max / (2 * self.pixels_per_tick)
        coefs = self._coefs()
        if len(coefs) <= 3 and self.polynomial_origin == 0.0 and self.polynomial_scale == 1.0:
            ticks = self._invert_quadratic(wavelength, q0)
        else:
            ticks = self._invert_polynomial(wavelength, q0)
        if not math.isfinite(ticks) or not -0.5 <= ticks <= MAX_MOVE_DELTA:
            raise ValueError("Длина волны вне диапазона пересчёта от нуля призмы.")
        if not extrapolate and not self.q_min <= q0 + ticks <= self.q_max:
            raise ValueError("Длина волны вне диапазона выбранной калибровки.")
        return round(ticks)

    def matrix_target(self, encoder: int) -> int:
        """Возвращает позицию фокуса матрицы по модели, ограниченную диапазоном `MATRIX_MIN..MATRIX_MAX`."""
        value = round(focus_position(encoder, {"focus": self.focus_model}, extrapolate=True))
        return max(MATRIX_MIN, min(MATRIX_MAX, value))


def _load_wavelength_calibration(path: Path = CALIBRATION_FILE) -> WavelengthCalibration | None:
    """Читает `calibration.json` и подготавливает модель для пересчёта длин волн и фокуса."""
    from spectral_pipeline.calibrate import load_calibration

    try:
        data = load_calibration(path)
        coefs = tuple(float(v) for v in data["coefficients_nm_ascending"])
        scale = float(data["polynomial_scale"])
        origin = float(data["polynomial_origin"])
        if len(coefs) <= 3:
            c0, c1 = coefs[0], coefs[1]
            c2 = coefs[2] if len(coefs) == 3 else 0.0
            scale_squared = scale * scale
            return WavelengthCalibration(
                x_max=float(data["right_edge_x_px"]),
                pixels_per_tick=float(data["scale_px_per_position"]),
                c0=c0 - c1 * origin / scale + c2 * origin * origin / scale_squared,
                c1=c1 / scale - 2 * c2 * origin / scale_squared,
                c2=c2 / scale_squared,
                q_min=data["q_min"], q_max=data["q_max"], focus_model=data.get("focus"),
            )
        return WavelengthCalibration(
            x_max=float(data["right_edge_x_px"]),
            pixels_per_tick=float(data["scale_px_per_position"]),
            c0=0.0, c1=0.0, c2=0.0,
            q_min=data["q_min"], q_max=data["q_max"], focus_model=data.get("focus"),
            coefficients=coefs, polynomial_origin=origin, polynomial_scale=scale,
        )
    except (OSError, ValueError, TypeError, KeyError, ZeroDivisionError):
        return None


# --- Утилиты построения виджетов ---

def _hbox(*items: QWidget | tuple[QWidget, int]) -> QHBoxLayout:
    row = QHBoxLayout()
    for item in items:
        if isinstance(item, tuple):
            widget, stretch = item
            row.addWidget(widget, stretch)
        else:
            row.addWidget(item)
    return row


def _action_row(field: QWidget, button: QPushButton) -> QHBoxLayout:
    """Строка формы из растягивающегося поля ввода и кнопки действия."""
    return _hbox((field, 1), button)


def _c_locale() -> QLocale:
    """Локаль C без разделителей разрядов для строгой проверки чисел в полях ввода."""
    locale = QLocale.c()
    locale.setNumberOptions(QLocale.NumberOption.RejectGroupSeparator)
    return locale


def _scroll_panel(widget: QWidget) -> QScrollArea:
    scroll = QScrollArea()
    scroll.setWidgetResizable(True)
    scroll.setFrameShape(QScrollArea.Shape.NoFrame)
    scroll.setWidget(widget)
    return scroll


def _number_input(minimum: int, maximum: int, placeholder: str, accessible_name: str) -> QLineEdit:
    field = QLineEdit()
    validator = QIntValidator(minimum, maximum, field)
    validator.setLocale(_c_locale())
    field.setValidator(validator)
    field.setPlaceholderText(placeholder)
    field.setAccessibleName(accessible_name)
    return field


def _wavelength_input(label: str) -> QLineEdit:
    field = QLineEdit()
    validator = QDoubleValidator(0.001, 99999.0, 3, field)
    validator.setNotation(QDoubleValidator.Notation.StandardNotation)
    validator.setLocale(_c_locale())
    field.setValidator(validator)
    field.setAccessibleName(label)
    return field


def _unique_path(directory: Path, stem: str, suffix: str = "") -> Path:
    path = directory / f"{stem}{suffix}"
    index = 1
    while path.exists():
        path = directory / f"{stem}_{index}{suffix}"
        index += 1
    return path


# --- Просмотр кадра ---

class PhotoView(QWidget):
    def __init__(self):
        super().__init__()
        self._image = QImage()
        self.setMinimumSize(240, 160)
        self.setAccessibleName("Последний снимок с камеры")

    def sizeHint(self):
        return QSize(420, 300)

    def set_image(self, image: QImage):
        self._image = image
        self.update()

    def image(self) -> QImage:
        return self._image

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#20262e"))
        area = self.rect().adjusted(12, 12, -12, -12)
        if self._image.isNull():
            painter.setPen(QColor("#e2e8f0"))
            painter.drawText(area, Qt.AlignmentFlag.AlignCenter, "Здесь появится снимок")
            return

        target = self._image.size().scaled(area.size(), Qt.AspectRatioMode.KeepAspectRatio)
        center = area.center()
        frame = area
        frame.setSize(target)
        frame.moveCenter(center)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        painter.drawImage(frame, self._image)


# --- Главное окно ---

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Управление спектрометром")
        self.resize(1040, 740)
        self.setMinimumSize(720, 510)

        self.board = BoardSerial(self)
        self.camera = CameraController(self)
        self.calibration = CalibrationController(self.board, self.camera, self)
        self.focus = AutofocusController(self.board, self.camera, self)

        self._camera_ready = False
        self._capturing = False
        self._has_cameras = False
        self._video_active = False
        self._last_photo = QImage()
        self._photo_dir = PHOTO_DIR
        self._operation_restore_video = False
        self._close_after_stop = False
        self._series_output: Path | None = None
        self._series_accumulator: np.ndarray | None = None
        self._series_saved = 0
        self._series_restore_video = False
        self._wavelength_calibration = _load_wavelength_calibration(CALIBRATION_FILE)
        self._calibration_lamp = "neon"

        self._position_timer = QTimer(self)
        self._position_timer.setSingleShot(True)
        self._position_timer.setInterval(40)
        self._position_timer.timeout.connect(self._display_position)

        self._series_timer = QTimer(self)
        self._series_timer.setSingleShot(True)
        self._series_timer.setInterval(SERIES_FRAME_TIMEOUT_MS)
        self._series_timer.timeout.connect(self._on_series_timeout)

        self._build_window()
        self._connect_signals()
        self._refresh_ports()
        self._refresh_cameras(self.camera.devices())
        self._update_board_controls()
        self._update_camera_controls()

    # --- Построение интерфейса ---

    def _build_window(self):
        central = QWidget()
        layout = QVBoxLayout(central)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(10)

        self.ports = QComboBox()
        self.ports.setAccessibleName("COM-порт")
        self.ports.setMinimumContentsLength(12)
        self.ports.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.refresh_ports = QPushButton("Обновить")
        self.connect_board = QPushButton("Подключить")
        self.connection_status = QLabel()
        self.spectrum_view = SpectrumView(CALIBRATION_FILE, self)
        self.file_settings = QToolButton()
        self.file_settings.setText("⋯")
        self.file_settings.setAccessibleName("Настройки файлов")
        self.file_settings.setToolTip("Настройки файлов")
        self.file_settings.setFixedWidth(36)
        self.file_settings.setStyleSheet("QToolButton::menu-indicator { width: 0px; }")
        self.file_settings.setMenu(self.spectrum_view.file_menu)
        self.file_settings.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        layout.addLayout(_hbox(
            QLabel("COM-порт"), (self.ports, 1), self.refresh_ports, self.connect_board,
            (self.connection_status, 1), self.file_settings,
        ))

        self.board_status = QLabel()
        self.board_status.setWordWrap(True)
        layout.addWidget(self.board_status)

        automation_controls = QWidget()
        automation_layout = QVBoxLayout(automation_controls)
        for panel in self._build_automation_controls():
            automation_layout.addWidget(panel)
        automation_layout.addStretch()
        automation_page = QWidget()
        page_layout = QVBoxLayout(automation_page)
        page_layout.addWidget(_scroll_panel(automation_controls), 1)
        self.automation_stop = QPushButton("STOP")
        self.automation_stop.setStyleSheet(_STOP_STYLE)
        page_layout.addWidget(self.automation_stop)
        self.control_tabs = QTabWidget()
        self.control_tabs.addTab(_scroll_panel(self._build_controls()), "Ручное управление")
        self.control_tabs.addTab(automation_page, "Автоматика")

        panels = QSplitter(Qt.Orientation.Horizontal)
        panels.setChildrenCollapsible(False)
        panels.addWidget(self._build_camera_panel())
        panels.addWidget(self.control_tabs)
        panels.setSizes([460, 520])
        panels.setStretchFactor(0, 1)

        self.journal = QPlainTextEdit()
        self.journal.setReadOnly(True)
        self.journal.setMaximumBlockCount(2000)
        self.journal.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        self.journal.setAccessibleName("Журнал обмена с платой")
        self.bottom_tabs = QTabWidget()
        self.bottom_tabs.addTab(self.journal, "Обмен с платой")
        self.bottom_tabs.addTab(self.spectrum_view, "Спектр")
        self.contents = QSplitter(Qt.Orientation.Vertical)
        self.contents.setChildrenCollapsible(False)
        self.contents.addWidget(panels)
        self.contents.addWidget(self.bottom_tabs)
        self.contents.setStretchFactor(0, 1)
        self.contents.setSizes([490, 170])
        layout.addWidget(self.contents, 1)
        self.setCentralWidget(central)

    def _build_position_box(self) -> QGroupBox:
        """Блок отображения текущего положения призмы и концевиков."""
        pos_box = QGroupBox("Положение призмы")
        pos_layout = QVBoxLayout(pos_box)
        self.encoder = QLabel("Энкодер: — тиков")
        font = self.encoder.font()
        font.setPointSize(21)
        font.setBold(True)
        self.encoder.setFont(font)
        self.step = QLabel("Шаг двигателя: —   Цель: —")
        self.step.setWordWrap(True)
        self.switches = QLabel("Концевики: —")
        self.switches.setWordWrap(True)
        self.read_position = QPushButton("Позиция (POS?)")
        self.read_state = QPushButton("Состояние (READ?)")
        pos_layout.addWidget(self.encoder)
        pos_layout.addWidget(self.step)
        pos_layout.addWidget(self.switches)
        pos_layout.addLayout(_hbox(self.read_position, self.read_state))
        return pos_box

    def _build_prism_box(self) -> QGroupBox:
        """Блок ручного управления призмой, драйверами и переходом к длине волны."""
        prism_box = QGroupBox("Управление призмой")
        prism_layout = QVBoxLayout(prism_box)
        self.home = QPushButton("Дом")
        self.home_matrix = QPushButton("HOME Matrix")
        self.home_matrix.setToolTip("Поиск нуля матрицы (HOMEM)")
        self.stop = QPushButton("STOP")
        self.stop.setAccessibleName("STOP — остановить все двигатели")
        self.stop.setStyleSheet(_STOP_STYLE)
        self.stop.setMinimumHeight(30)
        prism_layout.addLayout(_hbox(self.home, self.home_matrix, self.stop))

        self.init_board = QPushButton("INIT")
        self.init_board.setToolTip("Сброс настроек платы (INIT)")
        prism_layout.addWidget(self.init_board)

        self.drivers = QLabel("Драйверы: —")
        self.enable_drivers = QPushButton("Включить (RUN 1)")
        self.disable_drivers = QPushButton("Выключить (RUN 0)")
        prism_layout.addWidget(self.drivers)
        prism_layout.addLayout(_hbox(self.enable_drivers, self.disable_drivers))

        prism_form = QFormLayout()
        prism_form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.delta = _number_input(-MAX_MOVE_DELTA, MAX_MOVE_DELTA, "Например, -10", "Относительное перемещение в шагах")
        self.move = QPushButton("Переместить")
        prism_form.addRow("На сколько шагов", _action_row(self.delta, self.move))

        self.encoder_delta = _number_input(-LONG_MAX, LONG_MAX, "Например, -10", "Относительное перемещение призмы по энкодеру в тиках")
        self.move_encoder = QPushButton("Переместить")
        self.move_encoder.setToolTip("Переместить призму по энкодеру (MOVPE)")
        prism_form.addRow("На сколько тиков", _action_row(self.encoder_delta, self.move_encoder))

        self.target_wavelength = _wavelength_input("Целевая длина волны в центре кадра, нм")
        self.target_wavelength.setPlaceholderText("Например, 589.3")
        self.goto_wavelength = QPushButton("Перейти")
        self.goto_wavelength.setToolTip("Перейти к длине волны в центре кадра (SETPE)")
        prism_form.addRow("Длина волны, нм", _action_row(self.target_wavelength, self.goto_wavelength))

        self.microstep_mode = QComboBox()
        self.microstep_mode.setAccessibleName("Режим микрошага")
        self.microstep_mode.addItem("0 — крупный шаг", 0)
        self.microstep_mode.addItem("1 — микрошаг 1/16", 1)
        self.set_microstep = QPushButton("Применить")
        prism_form.addRow("Микрошаг", _action_row(self.microstep_mode, self.set_microstep))

        self.speed = _number_input(1, LONG_MAX, "Целое больше нуля", "Максимальная скорость в шагах в секунду")
        self.set_speed = QPushButton("Применить")
        prism_form.addRow("Скорость, шаг/с", _action_row(self.speed, self.set_speed))

        self.settings = QLabel()
        self.settings.setWordWrap(True)
        prism_layout.addLayout(prism_form)
        prism_layout.addWidget(self.settings)
        return prism_box

    def _build_matrix_box(self) -> QGroupBox:
        """Блок ручного перемещения и скорости каретки матрицы."""
        matrix_box = QGroupBox("Управление матрицей")
        matrix_layout = QVBoxLayout(matrix_box)
        matrix_form = QFormLayout()
        matrix_form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.matrix_delta = _number_input(-LONG_MAX, LONG_MAX, "Например, -10", "Относительное перемещение матрицы в шагах")
        self.matrix_move = QPushButton("Переместить")
        matrix_form.addRow("На сколько шагов", _action_row(self.matrix_delta, self.matrix_move))

        self.matrix_speed = _number_input(1, LONG_MAX, "Целое больше нуля", "Максимальная скорость матрицы в шагах в секунду")
        self.set_matrix_speed = QPushButton("Применить")
        matrix_form.addRow("Скорость, шаг/с", _action_row(self.matrix_speed, self.set_matrix_speed))

        self.matrix_settings = QLabel()
        self.matrix_settings.setWordWrap(True)
        matrix_layout.addLayout(matrix_form)
        matrix_layout.addWidget(self.matrix_settings)
        return matrix_box

    def _build_controls(self) -> QWidget:
        controls = QWidget()
        layout = QVBoxLayout(controls)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self._build_position_box())
        layout.addWidget(self._build_prism_box())
        layout.addWidget(self._build_matrix_box())
        layout.addStretch()
        return controls

    def _build_automation_controls(self):
        focus_box = QGroupBox("Автофокус матрицы")
        focus_form = QFormLayout(focus_box)
        self.focus_from = _number_input(MATRIX_MIN, MATRIX_MAX, "", "Начало поиска фокуса")
        self.focus_to = _number_input(MATRIX_MIN, MATRIX_MAX, "", "Конец поиска фокуса")
        self.focus_step = _number_input(1, MATRIX_MAX, "", "Шаг матрицы для поиска фокуса")
        self.focus_from.setText(str(MATRIX_MIN))
        self.focus_to.setText(str(MATRIX_MAX))
        self.focus_step.setText(str(FOCUS_DEFAULT_STEP))
        focus_form.addRow("От / до, шаги", _hbox((self.focus_from, 1), (self.focus_to, 1)))
        focus_form.addRow("Начальный шаг, шаги матрицы", self.focus_step)
        self.autofocus = QPushButton("Автофокус")
        focus_form.addRow(self.autofocus)

        calibration_box = QGroupBox("Калибровочная съёмка")
        calibration_form = QFormLayout(calibration_box)
        self.calibration_lamp = QComboBox()
        self.calibration_lamp.addItem("Неон (585–725 нм)", "neon")
        self.calibration_lamp.addItem("Ртуть (365–710 нм)", "mercury")
        self.calibration_lamp.setAccessibleName("Лампа для калибровки")
        self.calibration_from = _number_input(-MAX_MOVE_DELTA, MAX_MOVE_DELTA, "Начало", "Начальная позиция калибровки")
        self.calibration_to = _number_input(-MAX_MOVE_DELTA, MAX_MOVE_DELTA, "Конец", "Конечная позиция калибровки")
        self.calibration_from.setText(str(DEFAULT_CALIBRATION_RANGE[0]))
        self.calibration_to.setText(str(DEFAULT_CALIBRATION_RANGE[1]))
        self.calibration_step = _number_input(1, MAX_MOVE_DELTA, "", "Шаг калибровки по энкодеру")
        self.calibration_step.setText("7")
        calibration_form.addRow("Лампа", self.calibration_lamp)
        calibration_form.addRow("От / до, тики", _hbox((self.calibration_from, 1), (self.calibration_to, 1)))
        calibration_form.addRow("Шаг, тики", self.calibration_step)
        self.calibrate = QPushButton("Калибровка")
        self.calibrate.setToolTip("Снять опорные кадры с текущим фокусом")
        self.auto_calibrate = QPushButton("Автокалибровка")
        self.auto_calibrate.setToolTip("Первая линия — от стартового фокуса, дальше — предыдущий ± 1500. Шаги 500, 200 и 100")
        calibration_form.addRow(_hbox(self.calibrate, self.auto_calibrate))

        spectrum_box = QGroupBox("Измерение спектра")
        spectrum_form = QFormLayout(spectrum_box)
        self.spectrum_from = _wavelength_input("Начальная длина волны в нанометрах")
        self.spectrum_to = _wavelength_input("Конечная длина волны в нанометрах")
        self.spectrum_from.setPlaceholderText("Начало")
        self.spectrum_to.setPlaceholderText("Конец")
        spectrum_form.addRow("От / до, нм в центре кадра", _hbox((self.spectrum_from, 1), (self.spectrum_to, 1)))
        self.spectrum_step = _number_input(1, MAX_MOVE_DELTA, "", "Шаг призмы по энкодеру")
        self.spectrum_step.setText("7")
        self.spectrum_frames = _number_input(1, MAX_FRAMES_PER_POSITION, "", "Число кадров на одной остановке")
        self.spectrum_frames.setText(str(SERIES_PHOTO_COUNT))
        spectrum_form.addRow("Шаг, тики", self.spectrum_step)
        spectrum_form.addRow("Кадров на позицию", self.spectrum_frames)
        self.use_focus_model = QCheckBox("Фокус по модели калибровки")
        spectrum_form.addRow(self.use_focus_model)
        self.measure_spectrum = QPushButton("Измерить спектр")
        spectrum_form.addRow(self.measure_spectrum)
        return focus_box, calibration_box, spectrum_box

    def _build_camera_panel(self) -> QGroupBox:
        group = QGroupBox("Камера")
        layout = QVBoxLayout(group)

        self.cameras = QComboBox()
        self.cameras.setAccessibleName("Камера для съёмки")
        self.cameras.setMinimumContentsLength(12)
        self.cameras.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        layout.addWidget(self.cameras)

        self.photo = PhotoView()
        self.photo.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        layout.addWidget(self.photo, 1)

        self.wavelength_left = self._wavelength_label(Qt.AlignmentFlag.AlignLeft, "Длина волны слева")
        self.wavelength_center = self._wavelength_label(Qt.AlignmentFlag.AlignHCenter, "Длина волны по центру")
        self.wavelength_right = self._wavelength_label(Qt.AlignmentFlag.AlignRight, "Длина волны справа")
        wl_row = _hbox((self.wavelength_left, 1), (self.wavelength_center, 1), (self.wavelength_right, 1))
        wl_row.setContentsMargins(12, 0, 12, 0)
        layout.addLayout(wl_row)

        self.take_photo = QPushButton("Сделать фото")
        self.toggle_video = QPushButton("Включить видео")
        self.save_photo = QPushButton("Сохранить фото")
        self.save_series = QPushButton(f"Сумма {SERIES_PHOTO_COUNT} фото")
        self.save_series.setToolTip(
            f"Сделать {SERIES_PHOTO_COUNT} кадров, просуммировать (sum) и сохранить в {PHOTO_DIR.name}/sum_....png"
        )
        layout.addLayout(_hbox(self.take_photo, self.toggle_video))
        layout.addLayout(_hbox(self.save_photo, self.save_series))

        self.camera_status = QLabel()
        self.camera_status.setWordWrap(True)
        layout.addWidget(self.camera_status)
        self.white_balance_status = QLabel()
        self.white_balance_status.setWordWrap(True)
        layout.addWidget(self.white_balance_status)
        return group

    @staticmethod
    def _wavelength_label(halign: Qt.AlignmentFlag, accessible_name: str) -> QLabel:
        label = QLabel("— нм")
        label.setAlignment(halign | Qt.AlignmentFlag.AlignVCenter)
        label.setAccessibleName(accessible_name)
        return label

    def _connect_signals(self):
        self.refresh_ports.clicked.connect(self._refresh_ports)
        self.ports.currentIndexChanged.connect(self._update_board_controls)
        self.connect_board.clicked.connect(self._toggle_board)
        self.board.connection_changed.connect(self._board_connection_changed)
        self.board.activity_changed.connect(self._update_board_controls)
        self.board.state_changed.connect(self._update_board_controls)
        self.board.position_changed.connect(self._schedule_position)
        self.board.log_line.connect(self._append_board_log)
        self.board.command_completed.connect(self._board_command_completed)
        self.calibration.spectrum_saved.connect(self._on_spectrum_saved)
        self.calibration.calibration_saved.connect(self._on_calibration_saved)
        self.spectrum_view.calibration_changed.connect(self._on_calibration_file_changed)
        self.spectrum_view.busy_changed.connect(self._on_spectrum_busy_changed)

        for operation in (self.calibration, self.focus):
            operation.active_changed.connect(self._on_operation_active_changed)
            operation.board_status_changed.connect(self._update_board_controls)
            operation.camera_status_changed.connect(self.camera_status.setText)
            operation.log_message.connect(self._append_board_log)

        self.home.clicked.connect(lambda: self.board.send("HOME"))
        self.home_matrix.clicked.connect(lambda: self.board.send("HOMEM"))
        self.stop.clicked.connect(self._stop_board)
        self.automation_stop.clicked.connect(self._stop_board)
        self.calibrate.clicked.connect(self._start_calibration)
        self.auto_calibrate.clicked.connect(self._start_auto_calibration)
        self.calibration_lamp.currentIndexChanged.connect(self._on_calibration_lamp_changed)
        self.measure_spectrum.clicked.connect(self._start_measurement)
        self.autofocus.clicked.connect(self._start_autofocus)
        self.init_board.clicked.connect(lambda: self.board.send("INIT"))
        self.enable_drivers.clicked.connect(lambda: self.board.send("RUN", 1))
        self.disable_drivers.clicked.connect(lambda: self.board.send("RUN", 0))
        self.read_position.clicked.connect(lambda: self.board.send("POS?"))
        self.read_state.clicked.connect(lambda: self.board.send("READ?"))
        self.move.clicked.connect(lambda: self._send_number("MOVP", self.delta))
        self.move_encoder.clicked.connect(lambda: self._send_number("MOVPE", self.encoder_delta))
        self.goto_wavelength.clicked.connect(self._goto_wavelength)
        self.set_speed.clicked.connect(lambda: self._send_number("SPEEDP", self.speed))
        self.set_microstep.clicked.connect(lambda: self.board.send("MS", self.microstep_mode.currentData()))
        self.matrix_move.clicked.connect(lambda: self._send_number("MOVM", self.matrix_delta))
        self.set_matrix_speed.clicked.connect(lambda: self._send_number("SPEEDM", self.matrix_speed))
        for field in (self.delta, self.encoder_delta, self.target_wavelength, self.speed, self.matrix_delta, self.matrix_speed):
            field.textChanged.connect(self._update_board_controls)
        for field in (
            self.focus_from, self.focus_to, self.focus_step,
            self.calibration_from, self.calibration_to, self.calibration_step,
            self.spectrum_from, self.spectrum_to, self.spectrum_step, self.spectrum_frames,
        ):
            field.textChanged.connect(self._update_automation_buttons)

        self.cameras.currentIndexChanged.connect(self._select_camera)
        self.take_photo.clicked.connect(self._capture_photo)
        self.toggle_video.clicked.connect(self._toggle_video)
        self.save_photo.clicked.connect(self._save_photo)
        self.save_series.clicked.connect(self._start_photo_series)
        self.camera.devices_changed.connect(self._refresh_cameras)
        self.camera.ready_changed.connect(self._camera_ready_changed)
        self.camera.image_captured.connect(self._show_photo)
        self.camera.video_frame_received.connect(self._show_video_frame)
        self.camera.error_occurred.connect(self._camera_error)
        self.camera.white_balance_status_changed.connect(self.white_balance_status.setText)

    # --- Управление платой ---

    def _refresh_ports(self):
        previous = self.ports.currentData()
        self.ports.blockSignals(True)
        try:
            self.ports.clear()
            ports = sorted(QSerialPortInfo.availablePorts(), key=lambda p: p.portName())
            for port in ports:
                desc = port.description()
                self.ports.addItem(f"{port.portName()} — {desc}" if desc else port.portName(), port.portName())
            if not ports:
                self.ports.addItem("Порты не найдены", None)
            if (idx := self.ports.findData(previous)) >= 0:
                self.ports.setCurrentIndex(idx)
        finally:
            self.ports.blockSignals(False)
        self._update_board_controls()

    def _toggle_board(self):
        if self.board.connection != "disconnected":
            self.board.disconnect_port()
        elif port := self.ports.currentData():
            self.board.connect_port(port)

    def _board_connection_changed(self, connection: str):
        if connection == "disconnected":
            self._position_timer.stop()
            self._display_position()
            if self._close_after_stop:
                QTimer.singleShot(0, self.close)
        self._update_board_controls()

    def _send_number(self, command: str, field: QLineEdit):
        if field.hasAcceptableInput():
            self.board.send(command, int(field.text()))

    def _stop_board(self):
        self._cancel_operation()
        if self.board.activity != "stopping" and not self.board.send("STOP") and self._close_after_stop:
            QTimer.singleShot(0, self.close)
        self._update_board_controls()

    def _cancel_operation(self):
        if self.focus.active:
            self.focus.cancel(stop_board=False)
        elif self.calibration.active:
            self.calibration.cancel()

    def _board_command_completed(self, command: str, _ok: bool, _message: str):
        if command == "STOP" and self._close_after_stop:
            QTimer.singleShot(0, self.close)
        self._update_board_controls()

    def _active_operation(self):
        if self.focus.active:
            return self.focus
        if self.calibration.active:
            return self.calibration
        return None

    def _update_board_controls(self, *_):
        connection, activity = self.board.connection, self.board.activity
        connected = connection == "connected"
        disconnected = connection == "disconnected"
        operation = self._active_operation()
        manual_idle = connected and activity == "idle" and operation is None

        self.connection_status.setText({
            "disconnected": "Плата отключена",
            "connecting": "Проверка платы…",
            "connected": "Плата подключена",
        }[connection])
        self.ports.setEnabled(disconnected)
        self.refresh_ports.setEnabled(disconnected)
        self.connect_board.setText("Подключить" if disconnected else "Отключить")
        self.connect_board.setEnabled(operation is None and (not disconnected or self.ports.currentData() is not None))

        if connected and operation is not None:
            status = operation.board_status
        else:
            status = BOARD_ACTIVITY.get(activity, "Плата готова") if connected else ""
        self.board_status.setText(status)
        self.board_status.setVisible(bool(status))

        for btn in (self.home, self.home_matrix, self.init_board, self.enable_drivers, self.disable_drivers, self.set_microstep):
            btn.setEnabled(manual_idle)
        can_read = connected and activity in {"idle", "uncertain"} and operation is None
        self.read_state.setEnabled(can_read)
        self.read_position.setEnabled(can_read)
        can_stop = connected and (activity != "stopping" or operation is not None)
        self.stop.setEnabled(can_stop)
        self.automation_stop.setEnabled(can_stop)

        run_on = manual_idle and self.board.run == 1
        self.move.setEnabled(run_on and self.delta.hasAcceptableInput())
        self.move_encoder.setEnabled(run_on and self.encoder_delta.hasAcceptableInput())
        self.goto_wavelength.setEnabled(
            run_on and self._wavelength_calibration is not None and self.target_wavelength.hasAcceptableInput()
        )
        self.matrix_move.setEnabled(run_on and self.matrix_delta.hasAcceptableInput())
        self.set_speed.setEnabled(manual_idle and self.speed.hasAcceptableInput())
        self.set_matrix_speed.setEnabled(manual_idle and self.matrix_speed.hasAcceptableInput())

        run_text = {None: "—", 0: "выключены", 1: "включены"}[self.board.run]
        self.drivers.setText(f"Драйверы: {run_text}")
        state = self.board.state
        if state is None:
            self.switches.setText("Концевики: —")
        else:
            sw_min = "нажат" if state.sw_min == 0 else "отпущен"
            sw_max = "нажат" if state.sw_max == 0 else "отпущен"
            self.switches.setText(f"Концевики: MIN {sw_min}, MAX {sw_max} (по READ?)")

        ms = self._number_text(self.board.ms)
        speed = self._number_text(self.board.speed)
        self.settings.setText(f"На плате: MS {ms} · {speed} шаг/с")
        self.matrix_settings.setText(f"На плате: {self._number_text(self.board.matrix_speed)} шаг/с")
        self._update_automation_buttons()

    def _automation_available(self, operation):
        return self._active_operation() is None and operation.can_start(
            camera_ready=self._camera_ready,
            capturing=self._capturing or self._series_output is not None,
        )

    def _update_automation_buttons(self, *_):
        scan_ready = self._automation_available(self.calibration)
        calibration_ready = scan_ready and all(field.hasAcceptableInput() for field in (
            self.calibration_from, self.calibration_to, self.calibration_step,
        ))
        focus_fields_valid = all(field.hasAcceptableInput() for field in (
            self.focus_from, self.focus_to, self.focus_step,
        ))
        self.calibrate.setEnabled(calibration_ready)
        self.calibration_lamp.setEnabled(scan_ready and not self.spectrum_view.busy)
        self.auto_calibrate.setEnabled(calibration_ready and not self.spectrum_view.busy)
        self.measure_spectrum.setEnabled(
            scan_ready and not self.spectrum_view.busy and self._wavelength_calibration is not None and all(field.hasAcceptableInput() for field in (
                self.spectrum_from, self.spectrum_to, self.spectrum_step, self.spectrum_frames,
            ))
        )
        has_focus = self._wavelength_calibration is not None and self._wavelength_calibration.focus_model is not None
        self.use_focus_model.setEnabled(scan_ready and has_focus)
        if not has_focus:
            self.use_focus_model.setChecked(False)
        self.autofocus.setEnabled(self._automation_available(self.focus) and focus_fields_valid)
        self.measure_spectrum.setToolTip(
            "Диапазон по длинам волн в центре кадра" if self._wavelength_calibration is not None
            else "Требуется действительный файл calibration.json"
        )

    @staticmethod
    def _number_text(value) -> str:
        if value is None:
            return "—"
        if isinstance(value, float) and value.is_integer():
            return str(int(value))
        return str(value)

    def _schedule_position(self, _position):
        if not self._position_timer.isActive():
            self._position_timer.start()

    def _display_position(self):
        position = self.board.position
        encoder = self._number_text(position.encoder if position else None)
        step = self._number_text(position.step if position else None)
        target = self._number_text(position.target if position else None)
        self.encoder.setText(f"Энкодер: {encoder} тиков")
        self.step.setText(f"Шаг двигателя: {step}   Цель: {target} (по POS?)")
        if position is not None and self._wavelength_calibration is not None:
            left_nm, center_nm, right_nm = self._wavelength_calibration.frame_wavelengths_nm(position.encoder)
            self.wavelength_left.setText(f"{left_nm:.2f} нм")
            self.wavelength_center.setText(f"{center_nm:.2f} нм")
            self.wavelength_right.setText(f"{right_nm:.2f} нм")
        else:
            for label in (self.wavelength_left, self.wavelength_center, self.wavelength_right):
                label.setText("— нм")

    def _append_board_log(self, category: str, message: str):
        marker = {"TX": "→", "RX": "←", "ERROR": "Ошибка", "INFO": "Приложение"}.get(category, category)
        scroll = self.journal.verticalScrollBar()
        follow = scroll.value() >= scroll.maximum()
        self.journal.appendPlainText(f"{datetime.now():%H:%M:%S}  {marker}  {message}")
        if follow:
            scroll.setValue(scroll.maximum())

    # --- Камера и сохранение ---

    def _abort_active_camera_work(self, message: str, *, series_message: str | None = None) -> bool:
        """Прерывает активную автооперацию или накопление серии при сбое/отключении камеры."""
        operation = self._active_operation()
        if operation is not None:
            self._operation_restore_video = False
            operation.abort(message, stop_board=True)
            return True
        if self._series_output is not None:
            self._finish_photo_series(series_message or f"Сумма фото прервана: {message}")
            return True
        return False

    def _refresh_cameras(self, devices):
        previous = self.cameras.currentData()
        self.cameras.blockSignals(True)
        try:
            self.cameras.clear()
            self.cameras.addItem("Выберите камеру" if devices else "Камеры не найдены", None)
            for device in devices:
                self.cameras.addItem(device.description, device.id)
            previous_index = self.cameras.findData(previous)
            self.cameras.setCurrentIndex(max(0, previous_index))
        finally:
            self.cameras.blockSignals(False)

        self._has_cameras = bool(devices)
        self.cameras.setEnabled(self._has_cameras and self._active_operation() is None)
        if previous is not None and previous_index < 0:
            self._camera_ready = False
            self._capturing = False
            if self._abort_active_camera_work("Камера отключена", series_message="Сумма фото прервана: камера отключена"):
                return
            self._stop_video(restore_photo=True)
            self.camera_status.setText("Камера отключена")
            self._update_camera_controls()
        elif previous is None:
            self._select_camera()

    def _select_camera(self, *_):
        device_id = self.cameras.currentData()
        self._stop_video(restore_photo=True)
        self._camera_ready = False
        self._capturing = False
        if device_id is not None:
            status = "Запуск камеры…"
        elif self.cameras.isEnabled():
            status = "Выберите камеру для съёмки"
        else:
            status = "Подключите камеру для съёмки"
        self.camera_status.setText(status)
        self._update_camera_controls()
        self.camera.select_device(device_id)

    def _camera_ready_changed(self, ready: bool):
        self._camera_ready = ready
        if not ready and not self._capturing:
            operation = self._active_operation()
            if operation is not None:
                self._operation_restore_video = False
                operation.abort("Камера перестала передавать кадры", stop_board=True)
            self._stop_video(restore_photo=True)
        if ready and not self._capturing and not self._video_active and self.camera_status.text() == "Запуск камеры…":
            self.camera_status.setText("Камера готова")
        self._update_camera_controls()

    def _update_camera_controls(self):
        busy = self._active_operation() is not None or self._series_output is not None
        self.cameras.setEnabled(self._has_cameras and not busy)
        can_use = self._camera_ready and not self._capturing and not busy
        self.take_photo.setEnabled(can_use)
        self.toggle_video.setEnabled((self._video_active or can_use) and not busy)
        self.toggle_video.setText("Выключить видео" if self._video_active else "Включить видео")
        self.save_photo.setEnabled(not busy and not self.photo.image().isNull())
        self.save_series.setEnabled(can_use)
        self._update_automation_buttons()

    def _stop_video(self, *, restore_photo: bool = False):
        if not self._video_active:
            return
        self._video_active = False
        self.camera.set_video_enabled(False)
        if restore_photo:
            self.photo.set_image(self._last_photo)

    def _toggle_video(self):
        if self._video_active:
            self._stop_video(restore_photo=True)
            self.camera_status.setText("Видео выключено")
        elif self.camera.set_video_enabled(True):
            self._video_active = True
            self.camera_status.setText("Видео включено")
        self._update_camera_controls()

    def _show_video_frame(self, image: QImage):
        if not self._video_active:
            return
        self.photo.set_image(image)
        if self._series_output is not None:
            self._handle_series_frame(image)
        elif self._active_operation() is None and not self.save_photo.isEnabled():
            self._update_camera_controls()

    def _capture_photo(self):
        self._stop_video(restore_photo=True)
        self._capturing = True
        self.camera_status.setText("Съёмка…")
        self._update_camera_controls()
        self.camera.capture()

    def _show_photo(self, image: QImage):
        self._capturing = False
        self._last_photo = image
        self.photo.set_image(image)
        self.camera_status.setText(f"Снимок сделан в {datetime.now():%H:%M:%S}")
        self._update_camera_controls()

    def _save_photo(self):
        image = self.photo.image()
        if image.isNull():
            return
        try:
            self._photo_dir.mkdir(parents=True, exist_ok=True)
        except OSError:
            self.camera_status.setText("Не удалось сохранить фото")
            return
        path = _unique_path(self._photo_dir, f"photo_{datetime.now():%Y%m%d_%H%M%S}", ".png")
        if _save_png(image, path):
            self.camera_status.setText(f"Фото сохранено: {self._photo_dir.name}/{path.name}")
        else:
            self.camera_status.setText("Не удалось сохранить фото")

    def _start_photo_series(self):
        if self._series_output is not None or self._active_operation() is not None or not self._camera_ready or self._capturing:
            return
        restore_video = self._video_active
        if not self._video_active:
            if not self.camera.set_video_enabled(True):
                return
            self._video_active = True
        try:
            self._photo_dir.mkdir(parents=True, exist_ok=True)
        except OSError:
            if not restore_video:
                self._stop_video(restore_photo=True)
            self.camera_status.setText("Не удалось создать папку для фото")
            self._update_camera_controls()
            return
        self._series_output = _unique_path(self._photo_dir, f"sum_{datetime.now():%Y%m%d_%H%M%S}", ".png")
        self._series_accumulator = None
        self._series_saved = 0
        self._series_restore_video = restore_video
        self.camera_status.setText(f"Сумма фото: 0/{SERIES_PHOTO_COUNT}…")
        self._update_camera_controls()
        self._series_timer.start()

    def _handle_series_frame(self, image: QImage):
        try:
            pixels = _rgb8(image)
            if self._series_accumulator is None:
                self._series_accumulator = pixels
            elif self._series_accumulator.shape != pixels.shape:
                raise ValueError("камера изменила размер кадра во время съёмки")
            else:
                self._series_accumulator += pixels
        except (ValueError, MemoryError) as error:
            self._finish_photo_series(f"Сумма фото прервана: {error}")
            return

        self._series_saved += 1
        if self._series_saved >= SERIES_PHOTO_COUNT:
            self._series_timer.stop()
            summed = np.clip(self._series_accumulator, 0, 255).astype(np.uint8)
            height, width, _ = summed.shape
            summed_image = QImage(summed.data, width, height, width * 3, QImage.Format.Format_RGB888).copy()
            output_path = self._series_output
            if not _save_png(summed_image, output_path):
                self._finish_photo_series(f"Сумма фото прервана: не удалось сохранить {output_path.name}")
            else:
                self._last_photo = summed_image
                self.photo.set_image(summed_image)
                self._finish_photo_series(
                    f"Сумма {self._series_saved} фото сохранена: {self._photo_dir.name}/{output_path.name}"
                )
            return

        self._series_timer.start()
        self.camera_status.setText(f"Сумма фото: {self._series_saved}/{SERIES_PHOTO_COUNT}…")

    def _on_series_timeout(self):
        if self._series_output is not None:
            self._finish_photo_series("Сумма фото прервана: камера не передала кадр")

    def _finish_photo_series(self, status: str):
        self._series_timer.stop()
        self._series_output = None
        self._series_accumulator = None
        self._series_saved = 0
        if not self._series_restore_video:
            self._stop_video(restore_photo=True)
        self._series_restore_video = False
        self.camera_status.setText(status)
        self._update_camera_controls()

    def _camera_error(self, message: str):
        self._capturing = False
        if self._abort_active_camera_work(message):
            return
        self._stop_video(restore_photo=True)
        self.camera_status.setText(message)
        self._update_camera_controls()

    def _on_calibration_lamp_changed(self):
        lamp = self.calibration_lamp.currentData() or "neon"
        low, high = CALIBRATION_RANGES[lamp]
        self.calibration_from.setText(str(low))
        self.calibration_to.setText(str(high))

    def _start_calibration(self):
        self._start_operation(
            self.calibration, self._photo_dir, int(self.calibration_from.text()),
            int(self.calibration_to.text()), int(self.calibration_step.text()),
        )

    def _start_auto_calibration(self):
        if self.spectrum_view.busy:
            return
        start = int(self.calibration_from.text())
        end = int(self.calibration_to.text())
        if start == end:
            self.camera_status.setText("Для модели фокуса нужны разные позиции призмы.")
            return
        lamp = self.calibration_lamp.currentData() or "neon"
        self._calibration_lamp = lamp
        extra = {}
        if lamp == "mercury" and start >= 300:
            focus_start = AUTO_FOCUS_MERCURY_START
            cal = self._wavelength_calibration
            if cal is not None and cal.focus_model is not None:
                try:
                    est = round(focus_position(start, {"focus": cal.focus_model}, extrapolate=True)) + 1000
                    focus_start = min(MATRIX_MAX, max(1500, est))
                except ValueError:
                    pass
            extra["focus_start"] = focus_start
        self._start_operation(
            self.calibration, self._photo_dir, start, end, int(self.calibration_step.text()), autofocus=True, **extra,
        )

    def _start_measurement(self):
        calibration = self._wavelength_calibration
        if calibration is None or self.spectrum_view.busy:
            return
        try:
            start = calibration.encoder_for_center(float(self.spectrum_from.text()))
            end = calibration.encoder_for_center(float(self.spectrum_to.text()))
            if start == end:
                raise ValueError("Границы диапазона дают одну позицию. Увеличьте диапазон длин волн.")
            start, end = sorted((start, end))
        except ValueError as error:
            self.camera_status.setText(str(error))
            return
        focus_options = {"focus_target": calibration.matrix_target} if self.use_focus_model.isChecked() else {}
        self._start_operation(
            self.calibration, self._photo_dir, start, end, int(self.spectrum_step.text()),
            frames_per_position=int(self.spectrum_frames.text()), measurement=True, **focus_options,
        )

    def _goto_wavelength(self):
        calibration = self._wavelength_calibration
        if calibration is None or not self.target_wavelength.hasAcceptableInput():
            return
        try:
            ticks = calibration.encoder_for_center(float(self.target_wavelength.text()))
        except ValueError as error:
            message = str(error)
            self.board_status.setText(message)
            self.board_status.setVisible(True)
            self._append_board_log("ERROR", message)
            return
        self.board.send("SETPE", ticks)

    def _on_calibration_file_changed(self, path: Path):
        self._wavelength_calibration = _load_wavelength_calibration(path)
        self.use_focus_model.setChecked(False)
        self._display_position()
        self._update_board_controls()

    def _on_spectrum_saved(self, folder: Path):
        self.spectrum_view.process_scan(folder)

    def _on_calibration_saved(self, folder: Path):
        if self._calibration_lamp == "neon":
            self.spectrum_view.process_calibration(folder)
        else:
            self.spectrum_view.process_calibration(folder, lamp=self._calibration_lamp)

    def _on_spectrum_busy_changed(self, busy: bool):
        if busy:
            self._show_spectrum_panel()
        self._update_automation_buttons()

    def _show_spectrum_panel(self):
        self.bottom_tabs.setCurrentWidget(self.spectrum_view)
        upper, lower = self.contents.sizes()
        needed = min(max(0, 300 - lower), max(0, upper - 260))
        if needed:
            self.contents.setSizes([upper - needed, lower + needed])

    def _focus_bounds(self):
        start, end, step = (int(field.text()) for field in (self.focus_from, self.focus_to, self.focus_step))
        if start >= end:
            self.camera_status.setText("Начало поиска фокуса должно быть меньше конца.")
            return None
        return start, end, step

    def _start_autofocus(self):
        bounds = self._focus_bounds()
        if bounds is not None:
            self._start_operation(self.focus, *bounds)

    def _start_operation(self, operation, *args, **kwargs):
        if not self._automation_available(operation):
            return
        self._operation_restore_video = self._video_active
        if self._video_active:
            self.camera.lock_white_balance()
        else:
            if not self.camera.set_video_enabled(True):
                return
            self._video_active = True
        if not operation.start(*args, **kwargs):
            if not self._operation_restore_video:
                self._stop_video(restore_photo=True)
            self._operation_restore_video = False
            self._update_camera_controls()
            self._update_board_controls()

    def _on_operation_active_changed(self, active: bool):
        self.spectrum_view.set_acquisition_active(active)
        if not active:
            if not self._operation_restore_video:
                self._stop_video(restore_photo=True)
            self._operation_restore_video = False
        self._update_board_controls()
        self._update_camera_controls()

    def closeEvent(self, event):
        if self.board.connection == "connected" and (
            self._active_operation() is not None or self.board.activity == "stopping"
        ):
            event.ignore()
            self._close_after_stop = True
            if self.board.activity == "stopping":
                self._cancel_operation()
            else:
                self._stop_board()
            return
        self._series_timer.stop()
        self._series_output = None
        self._series_accumulator = None
        self.calibration.close()
        self.focus.close()
        self.spectrum_view.shutdown()
        self.camera.close()
        self.board.disconnect_port()
        super().closeEvent(event)
