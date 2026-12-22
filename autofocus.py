"""Подбор резкости спектра по видеопотоку с перемещением матрицы.

Последовательность работы `AutofocusController`:
`STOP -> HOMEM -> RUN 1 -> обход точек FocusSearch -> возврат в лучшую позицию -> RUN 0`.
На каждой точке матрица ждёт подтверждения команды `SETM` и события достижения
позиции, выдерживает паузу успокоения и оценивает медиану резкости по трём кадрам.
"""

import math
from statistics import median

import numpy as np
from PySide6.QtCore import QObject, QTimer, Qt, Signal
from PySide6.QtGui import QImage

from board_serial import BoardSerial
from camera import CameraController
from focus_search import FocusSearch


MATRIX_MIN = 0
MATRIX_MAX = 7400
FOCUS_DEFAULT_STEP = 250
_SETTLE_MS = 250
_FRAMES_PER_POINT = 3
_FRAME_TIMEOUT_MS = 5000


def focus_score(image: QImage) -> float | None:
    """Вычисляет относительную резкость в центральной области кадра (или `None`, если линии нет).

    Алгоритм:
    1. Уменьшение до 640×480 в оттенках серого и вырезка центра (по 10% отступы).
    2. Отсечка пустых/равномерных кадров по контрасту (p99.9 - p10 < 8).
    3. Сглаживание 2×2 против одиночного шума, затем квадрат лапласиана,
       нормированный на среднюю яркость.
    """
    gray = image.scaled(
        640, 480, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation
    ).convertToFormat(QImage.Format.Format_Grayscale8)
    height, width = gray.height(), gray.width()
    if height < 8 or width < 8:
        return None

    pixels = np.frombuffer(gray.constBits(), dtype=np.uint8).reshape(height, gray.bytesPerLine())
    dy, dx = height // 10, width // 10
    roi = pixels[dy:height - dy, dx:width - dx].astype(np.float32)
    if float(np.percentile(roi, 99.9) - np.percentile(roi, 10)) < 8.0:
        return None

    # Короткое усреднение 2×2 не даёт единичным шумным пикселям завышать оценку резкости.
    smooth = (roi[:-1, :-1] + roi[1:, :-1] + roi[:-1, 1:] + roi[1:, 1:]) / 4.0
    center = smooth[1:-1, 1:-1]
    laplacian = (
        4 * center - smooth[1:-1, :-2] - smooth[1:-1, 2:] - smooth[:-2, 1:-1] - smooth[2:, 1:-1]
    )
    return float(np.mean(laplacian**2) / max(float(np.mean(center)), 1.0))


class AutofocusController(QObject):
    """Автомат состояний, управляющий одиночным поиском фокуса матрицы."""
    active_changed = Signal(bool)
    board_status_changed = Signal(str)
    camera_status_changed = Signal(str)
    log_message = Signal(str, str)

    def __init__(self, board: BoardSerial, camera: CameraController, parent: QObject | None = None):
        super().__init__(parent)
        self._board = board
        self._stage = ""
        self._search: FocusSearch | None = None
        self._target = 0
        self._current = 0
        self._best_position: int | None = None
        self._frames = 0
        self._scores: list[float] = []
        self._acknowledged = False
        self._reached = False
        self._returning = False

        self._timeout = QTimer(self)
        self._timeout.setSingleShot(True)
        self._timeout.timeout.connect(self._on_timeout)
        self._settle = QTimer(self)
        self._settle.setSingleShot(True)
        self._settle.timeout.connect(self._begin_capture)

        board.connection_changed.connect(self._on_connection_changed)
        board.activity_changed.connect(self._on_activity_changed)
        board.command_completed.connect(self._on_command_completed)
        board.matrix_target_reached.connect(self._on_matrix_target)
        board.limit_event.connect(self._on_limit)
        camera.video_frame_received.connect(self._on_frame)
        camera.error_occurred.connect(self._on_camera_error)

    @property
    def active(self) -> bool:
        return bool(self._stage)

    @property
    def board_status(self) -> str:
        if self._stage in {"stop", "wait_stop"}:
            return "Автофокус: подготовка привода…"
        if self._stage in {"home", "wait_home"}:
            return "Автофокус: поиск нуля матрицы…"
        if self._stage in {"moving", "settling", "capturing"}:
            if self._returning:
                return f"Автофокус: возврат матрицы к позиции {self._target}"
            return f"Автофокус: оценка резкости в позиции {self._target}"
        if self._stage in {"run", "finish"}:
            return "Автофокус: настройка привода…"
        return ""

    def can_start(self, *, camera_ready: bool, capturing: bool) -> bool:
        return (
            self._board.connection == "connected"
            and self._board.activity == "idle"
            and camera_ready and not capturing and not self.active
        )

    def start(self, minimum: int, maximum: int, step: int) -> bool:
        """Запускает поиск фокуса в диапазоне `minimum..maximum` с начальным шагом `step`."""
        if self.active or self._board.connection != "connected" or self._board.activity != "idle":
            return False
        if not (MATRIX_MIN <= minimum < maximum <= MATRIX_MAX and step >= 1):
            self.camera_status_changed.emit("Автофокус: укажите возрастающий диапазон матрицы 0–7400 и шаг больше нуля")
            return False

        self._search = FocusSearch(minimum, maximum, step)
        self._current = 0
        self._best_position = None
        self._returning = False
        self._stage = "stop"
        self.active_changed.emit(True)
        self.camera_status_changed.emit("Автофокус: ожидание первой точки")
        self.log_message.emit("INFO", f"Автофокус: диапазон {minimum}…{maximum}, шаг {step}")
        return self._send("stop", "STOP")

    def cancel(self, message: str = "Автофокус остановлен", *, stop_board: bool = True) -> None:
        if self.active:
            self._finish(message, stop_board=stop_board)

    def abort(self, message: str, *, stop_board: bool = True) -> None:
        if self.active:
            self._finish(message, level="ERROR", stop_board=stop_board)

    def close(self) -> None:
        self.cancel()

    def _send(self, stage: str, command: str, value: int | None = None, *, timeout_ms: int = 6000) -> bool:
        self._stage = stage
        self.board_status_changed.emit(self.board_status)
        self._timeout.start(timeout_ms)
        if self._board.send(command, value):
            return True
        self.abort(f"Автофокус прерван: не удалось отправить {command}")
        return False

    def _on_connection_changed(self, connection: str) -> None:
        if connection == "disconnected":
            self.abort("Автофокус прерван: плата отключена", stop_board=False)

    def _on_camera_error(self, message: str) -> None:
        self.abort(f"Автофокус прерван: {message}")

    def _on_limit(self, message: str) -> None:
        if self._stage not in {"stop", "wait_stop", "home", "wait_home"}:
            self.abort(f"Автофокус прерван: {message}", stop_board=False)

    def _on_activity_changed(self, activity: str) -> None:
        if activity == "idle":
            self._advance_initialization()
        elif activity == "stopping" and self.active and self._stage != "stop":
            self.cancel(stop_board=False)

    def _after_confirmation(self, stage: str) -> None:
        self._stage = stage
        self._timeout.start(6000)
        self._advance_initialization()

    def _advance_initialization(self) -> None:
        if self._board.activity != "idle":
            return
        if self._stage == "wait_stop":
            self._send("home", "HOMEM", timeout_ms=35000)
        elif self._stage == "wait_home":
            if self._board.run != 1:
                self._send("run", "RUN", 1)
            else:
                self._advance_search()

    def _on_command_completed(self, command: str, ok: bool, message: str) -> None:
        expected = {"stop": "STOP", "home": "HOMEM", "run": "RUN", "moving": "SETM", "finish": "RUN"}
        if expected.get(self._stage) != command:
            return
        if not ok:
            self.abort(f"Автофокус прерван ({command}): {message}")
            return

        if self._stage == "stop":
            self._after_confirmation("wait_stop")
        elif self._stage == "home":
            self._after_confirmation("wait_home")
        elif self._stage == "run":
            self._advance_search()
        elif self._stage == "moving":
            self._acknowledged = True
            self._check_target()
        elif self._stage == "finish":
            self._finish(f"Автофокус завершён: матрица в позиции {self._best_position}")

    def _move_to(self, target: int) -> None:
        self._target = target
        self._acknowledged = self._reached = False
        state = self._board.state
        speed = min(state.x_speed, state.y_speed) if state else 500.0
        travel_time = abs(target - self._current) / max(speed, 1.0)
        timeout_ms = min(90000, math.ceil(travel_time * 1500 + 5000))
        self._send("moving", "SETM", target, timeout_ms=timeout_ms)

    def _on_matrix_target(self, x: int, y: int) -> None:
        if self._stage == "moving" and x == y == self._target:
            self._reached = True
            self._check_target()

    def _check_target(self) -> None:
        """Переходит к паузе успокоения (или завершению) после квитанции SETM и достижения цели."""
        if not (self._acknowledged and self._reached):
            return
        self._current = self._target
        self._timeout.stop()
        if self._returning:
            self._send("finish", "RUN", 0)
        else:
            self._stage = "settling"
            self._settle.start(_SETTLE_MS)

    def _begin_capture(self) -> None:
        if self._stage == "settling":
            self._frames = 0
            self._scores = []
            self._stage = "capturing"
            self._timeout.start(_FRAME_TIMEOUT_MS)

    def _on_frame(self, image: QImage) -> None:
        if self._stage != "capturing" or image.isNull():
            return
        self._frames += 1
        score = focus_score(image)
        if score is not None:
            self._scores.append(score)
        if self._frames < _FRAMES_PER_POINT:
            return
        self._timeout.stop()
        result = median(self._scores) if len(self._scores) >= 2 else None
        if result is not None:
            self.log_message.emit("INFO", f"Автофокус: матрица {self._current}, резкость {result:.4g}")
        self._search.record(self._current, result)
        self._advance_search()

    def _advance_search(self) -> None:
        target = self._search.next_position()
        if target is not None:
            self._move_to(target)
            return
        self._best_position = self._search.best_position
        if self._best_position is None:
            self._finish("Автофокус: в заданном диапазоне не видно спектральной линии", stop_board=True)
        elif self._current == self._best_position:
            self._send("finish", "RUN", 0)
        else:
            self._returning = True
            self._move_to(self._best_position)

    def _on_timeout(self) -> None:
        reason = "камера не передала кадры" if self._stage == "capturing" else "плата не завершила операцию"
        self.abort(f"Автофокус прерван: {reason}")

    def _finish(self, message: str, *, level: str = "INFO", stop_board: bool = False) -> None:
        self._timeout.stop()
        self._settle.stop()
        self._stage = ""
        self._search = None
        if stop_board and self._board.connection == "connected" and self._board.activity != "stopping":
            self._board.send("STOP")
        self.camera_status_changed.emit(message)
        self.log_message.emit(level, message)
        self.active_changed.emit(False)
