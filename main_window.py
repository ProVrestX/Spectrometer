import json
import os
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from PySide6.QtCore import QLocale, QSize, Qt, QTimer
from PySide6.QtGui import QColor, QImage, QImageWriter, QIntValidator, QPainter
from PySide6.QtSerialPort import QSerialPortInfo
from PySide6.QtWidgets import (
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
    QVBoxLayout,
    QWidget,
)

from board_protocol import LONG_MAX, MAX_MOVE_DELTA
from board_serial import BoardSerial
from calibration import CalibrationController
from camera import CameraController


BOARD_ACTIVITY = {
    "waiting": "Ожидаем ответ платы",
    "homing": "Поиск нуля. Позиция обновится по завершении",
    "backoff": "Автоматический отход от концевика",
    "stopping": "STOP отправлен, ждём подтверждения платы",
    "verifying": "Читаем состояние платы",
    "uncertain": "Состояние платы требует проверки",
}

PHOTO_DIR = Path(__file__).resolve().parent / "photo"
CALIBRATION_FILE = Path(__file__).resolve().parent / "calibration.json"
SERIES_PHOTO_COUNT = 16
SERIES_FRAME_TIMEOUT_MS = 5000
# False — без сжатия, максимально быстро; True — сжатие PNG с уровнем PNG_COMPRESSION
ENABLE_PNG_COMPRESSION = True
# Уровень сжатия 0..100 при ENABLE_PNG_COMPRESSION = True (15 — быстрое сжатие, -1 — по умолчанию Qt)
PNG_COMPRESSION = 15


def _save_png(image: QImage, path: Path) -> bool:
    """Save QImage as lossless PNG using ENABLE_PNG_COMPRESSION / PNG_COMPRESSION."""
    writer = QImageWriter(str(path), b"png")
    if not ENABLE_PNG_COMPRESSION:
        writer.setCompression(0)
    elif PNG_COMPRESSION >= 0:
        writer.setCompression(PNG_COMPRESSION)
    return writer.write(image)


@dataclass(frozen=True)
class WavelengthCalibration:
    """Polynomial mapping from (prism encoder, x pixel) to wavelength in nm."""

    x_max: float
    pixels_per_tick: float
    c0: float
    c1: float
    c2: float

    def wavelength_nm(self, encoder: float, x: float) -> float:
        q = encoder + (self.x_max - x) / self.pixels_per_tick
        return self.c0 + self.c1 * q + self.c2 * q * q

    def frame_wavelengths_nm(self, encoder: float) -> tuple[float, float, float]:
        return (
            self.wavelength_nm(encoder, 0.0),
            self.wavelength_nm(encoder, self.x_max / 2.0),
            self.wavelength_nm(encoder, self.x_max),
        )


def _load_wavelength_calibration(path: Path = CALIBRATION_FILE) -> WavelengthCalibration | None:
    """Load wavelength calibration coefficients from JSON, returning None if missing/invalid."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        poly = data["wavelength_poly_nm"]
        x_max = float(data["x_max"])
        pixels_per_tick = float(data["pixels_per_tick"])
        if pixels_per_tick == 0.0:
            return None
        return WavelengthCalibration(
            x_max=x_max,
            pixels_per_tick=pixels_per_tick,
            c0=float(poly["c0"]),
            c1=float(poly["c1"]),
            c2=float(poly["c2"]),
        )
    except (OSError, ValueError, TypeError, KeyError):
        return None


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
        frame = area
        center = area.center()
        frame.setSize(target)
        frame.moveCenter(center)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        painter.drawImage(frame, self._image)


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Управление спектрометром")
        self.resize(1040, 740)
        self.setMinimumSize(720, 510)

        self.board = BoardSerial(self)
        self.camera = CameraController(self)
        self.calibration = CalibrationController(self.board, self.camera, self)
        self._camera_ready = False
        self._capturing = False
        self._has_cameras = False
        self._video_active = False
        self._last_photo = QImage()
        self._photo_dir = PHOTO_DIR
        self._stop_during_home = False
        self._calibration_restore_video = False
        self._series_dir: Path | None = None
        self._series_saved = 0
        self._series_restore_video = False
        self._series_futures: list[tuple[Path, Future[bool]]] = []
        self._save_pool = ThreadPoolExecutor(max_workers=min(8, os.cpu_count() or 4))
        self._wavelength_calibration = _load_wavelength_calibration(CALIBRATION_FILE)

        self._build_window()
        self._position_timer = QTimer(self)
        self._position_timer.setSingleShot(True)
        self._position_timer.setInterval(40)
        self._position_timer.timeout.connect(self._display_position)
        self._series_timer = QTimer(self)
        self._series_timer.setSingleShot(True)
        self._series_timer.setInterval(SERIES_FRAME_TIMEOUT_MS)
        self._series_timer.timeout.connect(self._on_series_timeout)
        self._connect_signals()
        self._refresh_ports()
        self._refresh_cameras(self.camera.devices())
        self._update_board_controls()
        self._update_camera_controls()

    def _build_window(self):
        central = QWidget()
        layout = QVBoxLayout(central)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(10)

        connection = QHBoxLayout()
        self.ports = QComboBox()
        self.ports.setAccessibleName("COM-порт")
        self.ports.setMinimumContentsLength(12)
        self.ports.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.refresh_ports = QPushButton("Обновить")
        self.connect_board = QPushButton("Подключить")
        self.connection_status = QLabel()
        connection.addWidget(QLabel("COM-порт"))
        connection.addWidget(self.ports, 1)
        connection.addWidget(self.refresh_ports)
        connection.addWidget(self.connect_board)
        connection.addWidget(self.connection_status, 1)
        layout.addLayout(connection)
        self.board_status = QLabel()
        self.board_status.setWordWrap(True)
        layout.addWidget(self.board_status)

        panels = QSplitter(Qt.Orientation.Horizontal)
        panels.setChildrenCollapsible(False)
        controls = QScrollArea()
        controls.setWidgetResizable(True)
        controls.setFrameShape(QScrollArea.Shape.NoFrame)
        controls.setWidget(self._build_controls())
        panels.addWidget(self._build_camera_panel())
        panels.addWidget(controls)
        panels.setSizes([460, 520])
        panels.setStretchFactor(0, 1)

        journal = QGroupBox("Обмен с платой")
        journal_layout = QVBoxLayout(journal)
        self.journal = QPlainTextEdit()
        self.journal.setReadOnly(True)
        self.journal.setMaximumBlockCount(2000)
        self.journal.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        self.journal.setAccessibleName("Журнал обмена с платой")
        journal_layout.addWidget(self.journal)

        contents = QSplitter(Qt.Orientation.Vertical)
        contents.setChildrenCollapsible(False)
        contents.addWidget(panels)
        contents.addWidget(journal)
        contents.setStretchFactor(0, 1)
        contents.setSizes([490, 170])
        layout.addWidget(contents, 1)
        self.setCentralWidget(central)

    def _build_controls(self):
        controls = QWidget()
        layout = QVBoxLayout(controls)
        layout.setContentsMargins(0, 0, 0, 0)

        position = QGroupBox("Положение призмы")
        position_layout = QVBoxLayout(position)
        self.encoder = QLabel("Энкодер: — тиков")
        font = self.encoder.font()
        font.setPointSize(21)
        font.setBold(True)
        self.encoder.setFont(font)
        self.step = QLabel("Шаг двигателя: —   Цель: —")
        self.step.setWordWrap(True)
        position_layout.addWidget(self.encoder)
        position_layout.addWidget(self.step)
        self.switches = QLabel("Концевики: —")
        self.switches.setWordWrap(True)
        position_layout.addWidget(self.switches)
        self.read_position = QPushButton("Позиция (POS?)")
        self.read_state = QPushButton("Состояние (READ?)")
        queries = QHBoxLayout()
        queries.addWidget(self.read_position)
        queries.addWidget(self.read_state)
        position_layout.addLayout(queries)
        layout.addWidget(position)

        motion = QGroupBox("Управление призмой")
        motion_layout = QVBoxLayout(motion)
        self.home = QPushButton("Дом")
        self.home_matrix = QPushButton("HOME Matrix")
        self.home_matrix.setToolTip("Поиск нуля матрицы (HOMEM)")
        self.stop = QPushButton("STOP")
        self.stop.setAccessibleName("STOP — остановить все двигатели")
        self.stop.setStyleSheet(
            "QPushButton:enabled { background: #ad2525; color: white; font-weight: bold; "
            "border: 1px solid #8a1e1e; border-radius: 4px; padding: 5px 16px; } "
            "QPushButton:hover { background: #942020; } "
            "QPushButton:focus { border: 2px solid #ffd1d1; }"
        )
        self.stop.setMinimumHeight(30)
        commands = QHBoxLayout()
        commands.addWidget(self.home)
        commands.addWidget(self.home_matrix)
        commands.addWidget(self.stop)
        motion_layout.addLayout(commands)
        self.calibrate = QPushButton("Калибровка")
        self.calibrate.setToolTip("Требуется подключённая плата и выбранная камера")
        self.init_board = QPushButton("INIT")
        self.init_board.setToolTip("Сброс настроек платы (INIT)")
        extra_commands = QHBoxLayout()
        extra_commands.addWidget(self.calibrate)
        extra_commands.addWidget(self.init_board)
        motion_layout.addLayout(extra_commands)

        self.drivers = QLabel("Драйверы: —")
        motion_layout.addWidget(self.drivers)
        self.enable_drivers = QPushButton("Включить (RUN 1)")
        self.disable_drivers = QPushButton("Выключить (RUN 0)")
        drivers = QHBoxLayout()
        drivers.addWidget(self.enable_drivers)
        drivers.addWidget(self.disable_drivers)
        motion_layout.addLayout(drivers)

        form = QFormLayout()
        form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.delta = self._number_input(-MAX_MOVE_DELTA, MAX_MOVE_DELTA, "Например, -10")
        self.delta.setAccessibleName("Относительное перемещение в шагах")
        self.move = QPushButton("Переместить")
        form.addRow("На сколько шагов", self._field_with_button(self.delta, self.move))
        self.encoder_delta = self._number_input(-LONG_MAX, LONG_MAX, "Например, -10")
        self.encoder_delta.setAccessibleName("Относительное перемещение призмы по энкодеру в тиках")
        self.move_encoder = QPushButton("Переместить")
        self.move_encoder.setToolTip("Переместить призму по энкодеру (MOVPE)")
        form.addRow("На сколько тиков", self._field_with_button(self.encoder_delta, self.move_encoder))
        self.microstep_mode = QComboBox()
        self.microstep_mode.setAccessibleName("Режим микрошага")
        self.microstep_mode.addItem("0 — крупный шаг", 0)
        self.microstep_mode.addItem("1 — микрошаг 1/16", 1)
        self.set_microstep = QPushButton("Применить")
        form.addRow("Микрошаг", self._field_with_button(self.microstep_mode, self.set_microstep))
        self.speed = self._number_input(1, LONG_MAX, "Целое больше нуля")
        self.speed.setAccessibleName("Максимальная скорость в шагах в секунду")
        self.set_speed = QPushButton("Применить")
        form.addRow("Скорость, шаг/с", self._field_with_button(self.speed, self.set_speed))
        motion_layout.addLayout(form)
        self.settings = QLabel()
        self.settings.setWordWrap(True)
        motion_layout.addWidget(self.settings)
        layout.addWidget(motion)

        matrix_motion = QGroupBox("Управление матрицей")
        matrix_layout = QVBoxLayout(matrix_motion)
        matrix_form = QFormLayout()
        matrix_form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.matrix_delta = self._number_input(-LONG_MAX, LONG_MAX, "Например, -10")
        self.matrix_delta.setAccessibleName("Относительное перемещение матрицы в шагах")
        self.matrix_move = QPushButton("Переместить")
        matrix_form.addRow("На сколько шагов", self._field_with_button(self.matrix_delta, self.matrix_move))
        self.matrix_speed = self._number_input(1, LONG_MAX, "Целое больше нуля")
        self.matrix_speed.setAccessibleName("Максимальная скорость матрицы в шагах в секунду")
        self.set_matrix_speed = QPushButton("Применить")
        matrix_form.addRow("Скорость, шаг/с", self._field_with_button(self.matrix_speed, self.set_matrix_speed))
        matrix_layout.addLayout(matrix_form)
        self.matrix_settings = QLabel()
        self.matrix_settings.setWordWrap(True)
        matrix_layout.addWidget(self.matrix_settings)
        layout.addWidget(matrix_motion)
        layout.addStretch()
        return controls

    @staticmethod
    def _number_input(minimum: int, maximum: int, placeholder: str) -> QLineEdit:
        field = QLineEdit()
        validator = QIntValidator(minimum, maximum, field)
        locale = QLocale.c()
        locale.setNumberOptions(QLocale.NumberOption.RejectGroupSeparator)
        validator.setLocale(locale)
        field.setValidator(validator)
        field.setPlaceholderText(placeholder)
        return field

    @staticmethod
    def _field_with_button(field: QWidget, button: QPushButton) -> QHBoxLayout:
        row = QHBoxLayout()
        row.addWidget(field, 1)
        row.addWidget(button)
        return row

    def _build_camera_panel(self):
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
        wavelength_row = QHBoxLayout()
        wavelength_row.setContentsMargins(12, 0, 12, 0)
        self.wavelength_left = QLabel("— нм")
        self.wavelength_left.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        self.wavelength_left.setAccessibleName("Длина волны слева")
        self.wavelength_center = QLabel("— нм")
        self.wavelength_center.setAlignment(Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignVCenter)
        self.wavelength_center.setAccessibleName("Длина волны по центру")
        self.wavelength_right = QLabel("— нм")
        self.wavelength_right.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self.wavelength_right.setAccessibleName("Длина волны справа")
        wavelength_row.addWidget(self.wavelength_left, 1)
        wavelength_row.addWidget(self.wavelength_center, 1)
        wavelength_row.addWidget(self.wavelength_right, 1)
        layout.addLayout(wavelength_row)
        self.take_photo = QPushButton("Сделать фото")
        self.toggle_video = QPushButton("Включить видео")
        self.save_photo = QPushButton("Сохранить фото")
        self.save_series = QPushButton("Сохранить серию фото")
        self.save_series.setToolTip(f"Сохранить серию из {SERIES_PHOTO_COUNT} кадров в {PHOTO_DIR.name}/frames_...")
        camera_buttons_top = QHBoxLayout()
        camera_buttons_top.addWidget(self.take_photo)
        camera_buttons_top.addWidget(self.toggle_video)
        camera_buttons_bottom = QHBoxLayout()
        camera_buttons_bottom.addWidget(self.save_photo)
        camera_buttons_bottom.addWidget(self.save_series)
        layout.addLayout(camera_buttons_top)
        layout.addLayout(camera_buttons_bottom)
        self.camera_status = QLabel()
        self.camera_status.setWordWrap(True)
        layout.addWidget(self.camera_status)
        return group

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

        self.calibration.active_changed.connect(self._on_calibration_active_changed)
        self.calibration.board_status_changed.connect(self._update_board_controls)
        self.calibration.camera_status_changed.connect(self.camera_status.setText)
        self.calibration.log_message.connect(self._append_board_log)

        self.home.clicked.connect(lambda: self.board.send("HOME"))
        self.home_matrix.clicked.connect(lambda: self.board.send("HOMEM"))
        self.stop.clicked.connect(self._stop_board)
        self.calibrate.clicked.connect(self._start_calibration)
        self.init_board.clicked.connect(lambda: self.board.send("INIT"))
        self.enable_drivers.clicked.connect(lambda: self.board.send("RUN", 1))
        self.disable_drivers.clicked.connect(lambda: self.board.send("RUN", 0))
        self.read_position.clicked.connect(lambda: self.board.send("POS?"))
        self.read_state.clicked.connect(lambda: self.board.send("READ?"))
        self.move.clicked.connect(lambda: self._send_number("MOVP", self.delta))
        self.move_encoder.clicked.connect(lambda: self._send_number("MOVPE", self.encoder_delta))
        self.set_speed.clicked.connect(lambda: self._send_number("SPEEDP", self.speed))
        self.set_microstep.clicked.connect(lambda: self.board.send("MS", self.microstep_mode.currentData()))
        self.matrix_move.clicked.connect(lambda: self._send_number("MOVM", self.matrix_delta))
        self.set_matrix_speed.clicked.connect(lambda: self._send_number("SPEEDM", self.matrix_speed))
        for field in (self.delta, self.encoder_delta, self.speed, self.matrix_delta, self.matrix_speed):
            field.textChanged.connect(self._update_board_controls)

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

    def _refresh_ports(self):
        previous = self.ports.currentData()
        self.ports.blockSignals(True)
        try:
            self.ports.clear()
            ports = sorted(QSerialPortInfo.availablePorts(), key=lambda port: port.portName())
            for port in ports:
                name = port.portName()
                description = port.description()
                label = f"{name} — {description}" if description else name
                self.ports.addItem(label, name)
            if not ports:
                self.ports.addItem("Порты не найдены", None)
            previous_index = self.ports.findData(previous)
            if previous_index >= 0:
                self.ports.setCurrentIndex(previous_index)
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
            self._stop_during_home = False
            self._position_timer.stop()
            self._display_position()
        self._update_board_controls()

    def _send_number(self, command: str, field: QLineEdit):
        if field.hasAcceptableInput():
            self.board.send(command, int(field.text()))

    def _stop_board(self):
        if self.board.activity == "homing":
            self._stop_during_home = True
        if self.calibration.active:
            self.calibration.cancel("Калибровка остановлена")
        if not self.board.send("STOP"):
            self._stop_during_home = False
        self._update_board_controls()

    def _board_command_completed(self, command: str, _ok: bool, _message: str):
        if command == "STOP":
            self._stop_during_home = False
        self._update_board_controls()

    def _update_board_controls(self, *_):
        connection = self.board.connection
        activity = self.board.activity
        connected = connection == "connected"
        disconnected = connection == "disconnected"
        calibrating = self.calibration.active
        idle = connected and activity == "idle"
        manual_idle = idle and not calibrating
        self.connection_status.setText({
            "disconnected": "Плата отключена",
            "connecting": "Проверка платы…",
            "connected": "Плата подключена",
        }[connection])
        self.ports.setEnabled(disconnected)
        self.refresh_ports.setEnabled(disconnected)
        self.connect_board.setText("Подключить" if disconnected else "Отключить")
        self.connect_board.setEnabled(not disconnected or self.ports.currentData() is not None)

        if connected and calibrating:
            status = self.calibration.board_status
        else:
            status = BOARD_ACTIVITY.get(activity, "Плата готова") if connected else ""
        if connected and self._stop_during_home and activity == "stopping":
            status += ". При HOME плата обработает команду после поиска нуля"
        self.board_status.setText(status)
        self.board_status.setVisible(bool(status))

        for button in (self.home, self.home_matrix, self.init_board, self.enable_drivers, self.disable_drivers, self.set_microstep):
            button.setEnabled(manual_idle)
        can_read = connected and activity in {"idle", "uncertain"} and not calibrating
        self.read_state.setEnabled(can_read)
        self.read_position.setEnabled(can_read)
        self.stop.setEnabled(connected and activity != "stopping")
        self.move.setEnabled(manual_idle and self.board.run == 1 and self.delta.hasAcceptableInput())
        self.move_encoder.setEnabled(manual_idle and self.board.run == 1 and self.encoder_delta.hasAcceptableInput())
        self.set_speed.setEnabled(manual_idle and self.speed.hasAcceptableInput())
        self.matrix_move.setEnabled(manual_idle and self.board.run == 1 and self.matrix_delta.hasAcceptableInput())
        self.set_matrix_speed.setEnabled(manual_idle and self.matrix_speed.hasAcceptableInput())

        run = {None: "—", 0: "выключены", 1: "включены"}[self.board.run]
        self.drivers.setText(f"Драйверы: {run}")
        state = self.board.state
        if state is None:
            self.switches.setText("Концевики: —")
        else:
            min_switch = "нажат" if state.sw_min == 0 else "отпущен"
            max_switch = "нажат" if state.sw_max == 0 else "отпущен"
            self.switches.setText(f"Концевики: MIN {min_switch}, MAX {max_switch} (по READ?)")
        ms = self._number_text(self.board.ms)
        speed = self._number_text(self.board.speed)
        self.settings.setText(f"На плате: MS {ms} · {speed} шаг/с")
        matrix_speed = self._number_text(self.board.matrix_speed)
        self.matrix_settings.setText(f"На плате: {matrix_speed} шаг/с")
        self._update_calibration_button()

    def _update_calibration_button(self):
        self.calibrate.setEnabled(
            self.calibration.can_start(
                camera_ready=self._camera_ready,
                capturing=self._capturing or self._series_dir is not None,
            )
        )

    @staticmethod
    def _number_text(value):
        if value is None:
            return "—"
        if isinstance(value, float) and value.is_integer():
            return str(int(value))
        return str(value)

    def _schedule_position(self, position):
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
            self.wavelength_left.setText("— нм")
            self.wavelength_center.setText("— нм")
            self.wavelength_right.setText("— нм")

    def _append_board_log(self, category: str, message: str):
        marker = {"TX": "→", "RX": "←", "ERROR": "Ошибка", "INFO": "Приложение"}.get(category, category)
        scroll = self.journal.verticalScrollBar()
        follow = scroll.value() >= scroll.maximum()
        self.journal.appendPlainText(f"{datetime.now():%H:%M:%S}  {marker}  {message}")
        if follow:
            scroll.setValue(scroll.maximum())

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
        self.cameras.setEnabled(self._has_cameras and not self.calibration.active)
        if previous is not None and previous_index < 0:
            self._camera_ready = False
            self._capturing = False
            if self.calibration.active:
                self.calibration.abort("Калибровка прервана: камера отключена", stop_board=True)
                return
            if self._series_dir is not None:
                self._finish_photo_series("Серия прервана: камера отключена")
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
            self._stop_video(restore_photo=True)
        if ready and not self._capturing and not self._video_active and self.camera_status.text() == "Запуск камеры…":
            self.camera_status.setText("Камера готова")
        self._update_camera_controls()

    def _update_camera_controls(self):
        calibrating = self.calibration.active
        busy = calibrating or self._series_dir is not None
        self.cameras.setEnabled(self._has_cameras and not busy)
        can_use = self._camera_ready and not self._capturing and not busy
        self.take_photo.setEnabled(can_use)
        self.toggle_video.setEnabled((self._video_active or can_use) and not busy)
        self.toggle_video.setText("Выключить видео" if self._video_active else "Включить видео")
        self.save_photo.setEnabled(not busy and not self.photo.image().isNull())
        self.save_series.setEnabled(can_use)
        self._update_calibration_button()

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
            self._update_camera_controls()
            return
        if self.camera.set_video_enabled(True):
            self._video_active = True
            self.camera_status.setText("Видео включено")
        self._update_camera_controls()

    def _show_video_frame(self, image: QImage):
        if self._video_active:
            self.photo.set_image(image)
            if self._series_dir is not None:
                self._last_photo = image
                next_index = self._series_saved + 1
                path = self._series_dir / f"{next_index}.png"
                future = self._save_pool.submit(_save_png, image, path)
                self._series_futures.append((path, future))
                self._series_saved = next_index
                if self._series_saved >= SERIES_PHOTO_COUNT:
                    self._series_timer.stop()
                    failed_path = next(
                        (saved_path for saved_path, fut in self._series_futures if not fut.result()),
                        None,
                    )
                    if failed_path is not None:
                        self._finish_photo_series(f"Серия прервана: не удалось сохранить {failed_path.name}")
                    else:
                        folder = f"{self._photo_dir.name}/{self._series_dir.name}"
                        self._finish_photo_series(f"Серия сохранена ({self._series_saved} фото): {folder}")
                    return
                self._series_timer.start()
                self.camera_status.setText(f"Серия фото: {self._series_saved}/{SERIES_PHOTO_COUNT}…")
                return
            if not self.calibration.active and not self.save_photo.isEnabled():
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

    @staticmethod
    def _unique_path(directory: Path, stem: str, suffix: str = "") -> Path:
        path = directory / f"{stem}{suffix}"
        index = 1
        while path.exists():
            path = directory / f"{stem}_{index}{suffix}"
            index += 1
        return path

    def _save_photo(self):
        image = self.photo.image()
        if image.isNull():
            return
        try:
            self._photo_dir.mkdir(parents=True, exist_ok=True)
        except OSError:
            self.camera_status.setText("Не удалось сохранить фото")
            return
        path = self._unique_path(self._photo_dir, f"photo_{datetime.now():%Y%m%d_%H%M%S}", ".png")
        if _save_png(image, path):
            self.camera_status.setText(f"Фото сохранено: {self._photo_dir.name}/{path.name}")
        else:
            self.camera_status.setText("Не удалось сохранить фото")

    def _start_photo_series(self):
        if self._series_dir is not None or self.calibration.active or not self._camera_ready or self._capturing:
            return
        restore_video = self._video_active
        if not self._video_active:
            if not self.camera.set_video_enabled(True):
                return
            self._video_active = True
        series_dir = self._unique_path(self._photo_dir, f"frames_{datetime.now():%Y%m%d_%H%M%S}")
        try:
            series_dir.mkdir(parents=True, exist_ok=True)
        except OSError:
            if not restore_video:
                self._stop_video(restore_photo=True)
            self.camera_status.setText("Не удалось создать папку для серии фото")
            self._update_camera_controls()
            return
        self._series_dir = series_dir
        self._series_saved = 0
        self._series_restore_video = restore_video
        self.camera_status.setText(f"Серия фото: 0/{SERIES_PHOTO_COUNT}…")
        self._update_camera_controls()
        self._series_timer.start()

    def _on_series_timeout(self):
        if self._series_dir is not None:
            self._finish_photo_series("Серия прервана: камера не передала кадр")

    def _finish_photo_series(self, status: str):
        self._series_timer.stop()
        for _, fut in self._series_futures:
            if not fut.done() and not fut.cancel():
                fut.result()
        self._series_futures.clear()
        self._series_dir = None
        self._series_saved = 0
        if not self._series_restore_video:
            self._stop_video(restore_photo=True)
        self._series_restore_video = False
        self.camera_status.setText(status)
        self._update_camera_controls()

    def _camera_error(self, message: str):
        self._capturing = False
        if self.calibration.active:
            self.calibration.abort(f"Калибровка прервана: {message}", stop_board=True)
            return
        if self._series_dir is not None:
            self._finish_photo_series(f"Серия прервана: {message}")
            return
        self._stop_video(restore_photo=True)
        self.camera_status.setText(message)
        self._update_camera_controls()

    def _start_calibration(self):
        if self._series_dir is not None or not self.calibration.can_start(
            camera_ready=self._camera_ready,
            capturing=self._capturing,
        ):
            return
        restore_video = self._video_active
        if not self._video_active:
            if not self.camera.set_video_enabled(True):
                return
            self._video_active = True
        self._calibration_restore_video = restore_video
        if not self.calibration.start(self._photo_dir):
            if not restore_video:
                self._stop_video(restore_photo=True)
            self._calibration_restore_video = False
            self._update_camera_controls()
            self._update_board_controls()

    def _on_calibration_active_changed(self, active: bool):
        if not active:
            if not self._calibration_restore_video:
                self._stop_video(restore_photo=True)
            self._calibration_restore_video = False
        self._update_board_controls()
        self._update_camera_controls()

    def closeEvent(self, event):
        self._series_timer.stop()
        for _, fut in self._series_futures:
            fut.cancel()
        self._series_futures.clear()
        self._series_dir = None
        self.calibration.close()
        self.camera.close()
        self.board.disconnect_port()
        self._save_pool.shutdown(wait=True)
        super().closeEvent(event)
