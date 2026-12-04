from datetime import datetime
from pathlib import Path

from PySide6.QtCore import QLocale, QSize, Qt, QTimer
from PySide6.QtGui import QColor, QImage, QIntValidator, QPainter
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

        self._build_window()
        self._position_timer = QTimer(self)
        self._position_timer.setSingleShot(True)
        self._position_timer.setInterval(40)
        self._position_timer.timeout.connect(self._display_position)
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
        self.acceleration = self._number_input(1, LONG_MAX, "Целое больше нуля")
        self.acceleration.setAccessibleName("Ускорение в шагах в секунду в квадрате")
        self.set_acceleration = QPushButton("Применить")
        form.addRow("Ускорение, шаг/с²", self._field_with_button(self.acceleration, self.set_acceleration))
        motion_layout.addLayout(form)
        self.settings = QLabel()
        self.settings.setWordWrap(True)
        motion_layout.addWidget(self.settings)
        layout.addWidget(motion)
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
        self.take_photo = QPushButton("Сделать фото")
        self.toggle_video = QPushButton("Включить видео")
        self.save_photo = QPushButton("Сохранить фото")
        camera_buttons = QHBoxLayout()
        camera_buttons.addWidget(self.take_photo)
        camera_buttons.addWidget(self.toggle_video)
        camera_buttons.addWidget(self.save_photo)
        layout.addLayout(camera_buttons)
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
        self.stop.clicked.connect(self._stop_board)
        self.calibrate.clicked.connect(self._start_calibration)
        self.init_board.clicked.connect(lambda: self.board.send("INIT"))
        self.enable_drivers.clicked.connect(lambda: self.board.send("RUN", 1))
        self.disable_drivers.clicked.connect(lambda: self.board.send("RUN", 0))
        self.read_position.clicked.connect(lambda: self.board.send("POS?"))
        self.read_state.clicked.connect(lambda: self.board.send("READ?"))
        self.move.clicked.connect(lambda: self._send_number("MOVP", self.delta))
        self.set_speed.clicked.connect(lambda: self._send_number("SPEEDP", self.speed))
        self.set_acceleration.clicked.connect(lambda: self._send_number("ACCELP", self.acceleration))
        self.set_microstep.clicked.connect(lambda: self.board.send("MS", self.microstep_mode.currentData()))
        for field in (self.delta, self.speed, self.acceleration):
            field.textChanged.connect(self._update_board_controls)

        self.cameras.currentIndexChanged.connect(self._select_camera)
        self.take_photo.clicked.connect(self._capture_photo)
        self.toggle_video.clicked.connect(self._toggle_video)
        self.save_photo.clicked.connect(self._save_photo)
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

        for button in (self.home, self.init_board, self.enable_drivers, self.disable_drivers, self.set_microstep):
            button.setEnabled(manual_idle)
        can_read = connected and activity in {"idle", "uncertain"} and not calibrating
        self.read_state.setEnabled(can_read)
        self.read_position.setEnabled(can_read)
        self.stop.setEnabled(connected and activity != "stopping")
        self.move.setEnabled(manual_idle and self.board.run == 1 and self.delta.hasAcceptableInput())
        self.set_speed.setEnabled(manual_idle and self.speed.hasAcceptableInput())
        self.set_acceleration.setEnabled(manual_idle and self.acceleration.hasAcceptableInput())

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
        acceleration = self._number_text(self.board.acceleration)
        self.settings.setText(f"На плате: MS {ms} · {speed} шаг/с · {acceleration} шаг/с²")
        self._update_calibration_button()

    def _update_calibration_button(self):
        self.calibrate.setEnabled(
            self.calibration.can_start(camera_ready=self._camera_ready, capturing=self._capturing)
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
        self.cameras.setEnabled(self._has_cameras and not calibrating)
        can_use = self._camera_ready and not self._capturing and not calibrating
        self.take_photo.setEnabled(can_use)
        self.toggle_video.setEnabled((self._video_active or can_use) and not calibrating)
        self.toggle_video.setText("Выключить видео" if self._video_active else "Включить видео")
        self.save_photo.setEnabled(not calibrating and not self.photo.image().isNull())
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

    def _save_photo(self):
        image = self.photo.image()
        if image.isNull():
            return
        try:
            self._photo_dir.mkdir(parents=True, exist_ok=True)
        except OSError:
            self.camera_status.setText("Не удалось сохранить фото")
            return
        stem = f"photo_{datetime.now():%Y%m%d_%H%M%S}"
        path = self._photo_dir / f"{stem}.png"
        index = 1
        while path.exists():
            path = self._photo_dir / f"{stem}_{index}.png"
            index += 1
        if image.save(str(path)):
            self.camera_status.setText(f"Фото сохранено: {self._photo_dir.name}/{path.name}")
        else:
            self.camera_status.setText("Не удалось сохранить фото")

    def _camera_error(self, message: str):
        self._capturing = False
        if self.calibration.active:
            self.calibration.abort(f"Калибровка прервана: {message}", stop_board=True)
            return
        self._stop_video(restore_photo=True)
        self.camera_status.setText(message)
        self._update_camera_controls()

    def _start_calibration(self):
        if not self.calibration.can_start(camera_ready=self._camera_ready, capturing=self._capturing):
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
        self.calibration.close()
        self.camera.close()
        self.board.disconnect_port()
        super().closeEvent(event)
