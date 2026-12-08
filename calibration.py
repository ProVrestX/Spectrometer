"""Автоматическая калибровка спектрометра.

Последовательность шагов:
HOME -> MS 0 -> SPEEDP -> ACCELP -> RUN 1 -> SETP 7000
-> MS 1 -> ожидание свежего кадра -> MOVP 10000 (сохранение кадров каждые 7 тиков) -> RUN 0.
"""

from datetime import datetime
from pathlib import Path

from PySide6.QtCore import QObject, QTimer, Signal
from PySide6.QtGui import QImage

from board_serial import BoardSerial
from camera import CameraController


CALIBRATION_PREPOSITION_MS = 0
CALIBRATION_MS = 1
CALIBRATION_SPEED = 1000
CALIBRATION_ACCEL = 5000
CALIBRATION_START_POS = 7000
CALIBRATION_TARGET = 10000
CALIBRATION_POS_STEP = 7
CALIBRATION_FRAME_TIMEOUT_MS = 5000

_STAGE_STATUS = {
    "homing": "Калибровка: поиск нуля…",
    "homing_verify": "Калибровка: поиск нуля…",
    "preposition_ms": "Калибровка: настройка параметров…",
    "ms": "Калибровка: настройка параметров…",
    "speed": "Калибровка: настройка параметров…",
    "accel": "Калибровка: настройка параметров…",
    "run_on": "Калибровка: настройка параметров…",
    "prepositioning": f"Калибровка: переход в стартовую позицию {CALIBRATION_START_POS}…",
    "wait_preposition_idle": f"Калибровка: переход в стартовую позицию {CALIBRATION_START_POS}…",
    "wait_start_frame": "Калибровка: ожидание стартового кадра…",
}


class CalibrationController(QObject):
    active_changed = Signal(bool)
    board_status_changed = Signal(str)
    camera_status_changed = Signal(str)
    log_message = Signal(str, str)

    def __init__(self, board: BoardSerial, camera: CameraController, parent: QObject | None = None):
        super().__init__(parent)
        self._board = board
        self._camera = camera
        self._active = False
        self._stage: str | None = None
        self._photo_dir: Path | None = None
        self._output_dir: Path | None = None
        self._next_pos = 0
        self._saved_count = 0
        self._frame = QImage()

        self._frame_timer = QTimer(self)
        self._frame_timer.setSingleShot(True)
        self._frame_timer.setInterval(CALIBRATION_FRAME_TIMEOUT_MS)
        self._frame_timer.timeout.connect(self._on_frame_timeout)

        self._board.connection_changed.connect(self._on_connection_changed)
        self._board.activity_changed.connect(self._on_activity_changed)
        self._board.command_completed.connect(self._on_command_completed)
        self._board.position_changed.connect(self._on_position_changed)
        self._board.target_reached.connect(self._on_target_reached)
        self._board.limit_event.connect(self._on_limit_event)
        self._camera.video_frame_received.connect(self._on_video_frame)

    @property
    def active(self) -> bool:
        return self._active

    @property
    def board_status(self) -> str:
        if not self._active:
            return ""
        if self._stage == "moving":
            return f"Калибровка: движение к {CALIBRATION_TARGET} (сохранено фото: {self._saved_count})"
        return _STAGE_STATUS.get(self._stage or "", "Калибровка: выключение драйверов…")

    def can_start(self, *, camera_ready: bool, capturing: bool) -> bool:
        return (
            self._board.connection == "connected"
            and self._board.activity == "idle"
            and camera_ready
            and not capturing
            and not self._active
        )

    def start(self, photo_dir: Path) -> bool:
        if self._active or self._board.connection != "connected" or self._board.activity != "idle":
            return False

        stem = f"calibration_{datetime.now():%Y%m%d_%H%M%S}"
        output_dir = photo_dir / stem
        index = 1
        while output_dir.exists():
            output_dir = photo_dir / f"{stem}_{index}"
            index += 1
        try:
            output_dir.mkdir(parents=True, exist_ok=True)
        except OSError:
            self.camera_status_changed.emit("Не удалось создать папку калибровки")
            return False

        self._active = True
        self._stage = "homing"
        self._photo_dir = photo_dir
        self._output_dir = output_dir
        self._next_pos = 0
        self._saved_count = 0
        self._frame = QImage()

        folder = f"{photo_dir.name}/{output_dir.name}"
        self.camera_status_changed.emit(f"Калибровка: {folder}")
        self.log_message.emit("INFO", f"Запущена калибровка в {folder}")
        self.active_changed.emit(True)
        self.board_status_changed.emit(self.board_status)

        if not self._board.send("HOME"):
            self._finish("Калибровка прервана: не удалось отправить HOME", level="ERROR")
            return False
        return True

    def cancel(self, message: str = "Калибровка остановлена") -> None:
        if self._active:
            self._finish(message, level="INFO")

    def abort(self, message: str, *, stop_board: bool = False) -> None:
        if self._active:
            self._finish(message, level="ERROR", stop_board=stop_board)

    def close(self) -> None:
        self._frame_timer.stop()
        self._active = False
        self._stage = None
        self._photo_dir = None
        self._output_dir = None
        self._frame = QImage()

    def _send_step(self, stage: str, command: str, value: int | None = None) -> None:
        self._stage = stage
        self.board_status_changed.emit(self.board_status)
        if not self._board.send(command, value):
            self._finish(f"Калибровка прервана: не удалось отправить {command}", level="ERROR")

    def _on_connection_changed(self, connection: str) -> None:
        if connection == "disconnected" and self._active:
            self._finish("Калибровка прервана: плата отключена", level="ERROR")

    def _on_activity_changed(self, activity: str) -> None:
        if not self._active or activity != "idle":
            return
        if self._stage == "homing_verify":
            self._frame = QImage()
            self._send_step("preposition_ms", "MS", CALIBRATION_PREPOSITION_MS)
        elif self._stage == "wait_preposition_idle":
            self._send_step("ms", "MS", CALIBRATION_MS)
        elif self._stage == "wait_run_off":
            self._send_step("run_off", "RUN", 0)

    def _on_command_completed(self, command: str, ok: bool, message: str) -> None:
        if not self._active:
            return
        if not ok:
            self._finish(
                f"Калибровка прервана ({command}): {message}",
                level="ERROR",
                stop_board=(self._stage in {"prepositioning", "moving"}),
            )
            return

        if self._stage == "homing" and command == "HOME":
            if self._board.activity == "idle":
                self._frame = QImage()
                self._send_step("preposition_ms", "MS", CALIBRATION_PREPOSITION_MS)
            else:
                self._stage = "homing_verify"
                self.board_status_changed.emit(self.board_status)
        elif self._stage == "preposition_ms" and command == "MS":
            self._send_step("speed", "SPEEDP", CALIBRATION_SPEED)
        elif self._stage == "speed" and command == "SPEEDP":
            self._send_step("accel", "ACCELP", CALIBRATION_ACCEL)
        elif self._stage == "accel" and command == "ACCELP":
            if self._board.run != 1:
                self._send_step("run_on", "RUN", 1)
            else:
                self._send_step("prepositioning", "SETP", CALIBRATION_START_POS)
        elif self._stage == "run_on" and command == "RUN":
            self._send_step("prepositioning", "SETP", CALIBRATION_START_POS)
        elif self._stage == "ms" and command == "MS":
            self._enter_wait_start_frame()
        elif self._stage == "run_off" and command == "RUN":
            folder = f"{self._photo_dir.name}/{self._output_dir.name}"
            self._finish(
                f"Калибровка завершена: сохранено {self._saved_count} фото в {folder}",
                level="INFO",
            )

    def _enter_wait_start_frame(self) -> None:
        self._stage = "wait_start_frame"
        if not self._frame.isNull():
            self._capture_start_and_begin_move()
        else:
            self.board_status_changed.emit(self.board_status)
            self._frame_timer.start()

    def _capture_start_and_begin_move(self) -> None:
        start_pos = self._board.position.encoder if self._board.position is not None else 0
        if not self._save_frame(start_pos):
            return
        self._next_pos = ((start_pos // CALIBRATION_POS_STEP) + 1) * CALIBRATION_POS_STEP
        self._send_step("moving", "MOVP", CALIBRATION_TARGET)

    def _on_video_frame(self, image: QImage) -> None:
        if not self._active:
            return
        self._frame = image
        if self._stage == "wait_start_frame":
            self._frame_timer.stop()
            self._capture_start_and_begin_move()

    def _on_position_changed(self, position) -> None:
        if not self._active or self._stage != "moving" or position is None:
            return
        pos = position.encoder
        if pos >= self._next_pos:
            milestone = (pos // CALIBRATION_POS_STEP) * CALIBRATION_POS_STEP
            if self._save_frame(pos):
                self._next_pos = milestone + CALIBRATION_POS_STEP

    def _on_target_reached(self) -> None:
        if not self._active:
            return
        if self._stage == "prepositioning":
            self._frame = QImage()
            if self._board.activity == "idle":
                self._send_step("ms", "MS", CALIBRATION_MS)
            else:
                self._stage = "wait_preposition_idle"
                self.board_status_changed.emit(self.board_status)
        elif self._stage == "moving":
            if self._board.activity == "idle":
                self._send_step("run_off", "RUN", 0)
            else:
                self._stage = "wait_run_off"
                self.board_status_changed.emit(self.board_status)

    def _on_limit_event(self, message: str) -> None:
        if self._active and self._stage not in {"homing", "homing_verify"}:
            self._finish(f"Калибровка прервана: {message}", level="ERROR")

    def _on_frame_timeout(self) -> None:
        if self._active and self._stage == "wait_start_frame":
            self._finish("Калибровка прервана: камера не передала кадр", level="ERROR", stop_board=True)

    def _save_frame(self, pos: int) -> bool:
        if self._output_dir is None or self._frame.isNull():
            self._finish("Калибровка прервана: нет кадра с камеры", level="ERROR", stop_board=True)
            return False
        path = self._output_dir / f"{pos}.png"
        if not self._frame.save(str(path)):
            self._finish(f"Калибровка прервана: не удалось сохранить {path.name}", level="ERROR", stop_board=True)
            return False
        self._saved_count += 1
        self.camera_status_changed.emit(f"Калибровка: {self._output_dir.name}/{path.name}")
        self.board_status_changed.emit(self.board_status)
        return True

    def _finish(self, status_message: str, *, level: str = "INFO", stop_board: bool = False) -> None:
        self._frame_timer.stop()
        self._active = False
        self._stage = None
        self._photo_dir = None
        self._output_dir = None
        self._frame = QImage()
        self.camera_status_changed.emit(status_message)
        self.log_message.emit(level, status_message)
        if stop_board and self._board.connection == "connected":
            self._board.send("STOP")
        self.active_changed.emit(False)
