"""Автоматическая съёмка калибровки и спектра с остановкой призмы по энкодеру.

Поддерживает три режима работы `CalibrationController`:
- **Калибровка**: проход по позициям энкодера с текущим фокусом, сохранение 8-битных PNG;
- **Автокалибровка**: поиск линий на каждой остановке и адаптивный подбор фокуса через `FocusSearch`;
- **Измерение спектра**: накопление `frames_per_position` кадров в 16-битный RGB PNG (`sum_rgb_uint16`)
  с необязательным ведением фокуса по полиному калибровки.
"""

from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
from datetime import datetime
import json
from operator import index as integer_index
from pathlib import Path
from statistics import median

import numpy as np
from PySide6.QtCore import QObject, QTimer, Qt, Signal
from PySide6.QtGui import QImage
from scipy.signal import find_peaks

from autofocus import MATRIX_MAX, MATRIX_MIN, focus_score
from board_protocol import MAX_MOVE_DELTA
from board_serial import BoardSerial
from camera import CameraController
from focus_search import FocusSearch
from sum_photos import _write_png_rgb16


MAX_SCAN_POSITIONS = 10_000
MAX_FRAMES_PER_POSITION = 256
POSITION_TOLERANCE = 1  # SETPE может пересечь цель на микрошаге.
POSITION_TIMEOUT_MS = 120_000
VERIFY_TIMEOUT_MS = 5_000
SETTLE_MS = 180
MATRIX_SETTLE_MS = 90
FRAME_TIMEOUT_MS = 5_000
FOCUS_FRAMES = 2
AUTO_FOCUS_START = 7400
AUTO_FOCUS_MERCURY_START = 3500
AUTO_FOCUS_COARSE_STEP = 500
AUTO_FOCUS_WINDOW = 1500
AUTO_FOCUS_REFINEMENTS = (200, 100)
AUTO_FOCUS_EVERY_N = 2


# --- Вспомогательные функции расчёта и сохранения ---


def scan_positions(start: int, end: int, step: int) -> list[int]:
    """Строит включительную последовательность позиций энкодера от `start` до `end` с шагом `step`."""
    if any(type(value) is not int for value in (start, end, step)):
        raise ValueError("Начало, конец и шаг должны быть целыми тиками энкодера.")
    if not -MAX_MOVE_DELTA <= min(start, end) <= max(start, end) <= MAX_MOVE_DELTA:
        raise ValueError(f"Границы должны лежать в диапазоне от {-MAX_MOVE_DELTA} до {MAX_MOVE_DELTA} тиков.")
    if not 1 <= step <= MAX_MOVE_DELTA:
        raise ValueError(f"Шаг должен быть от 1 до {MAX_MOVE_DELTA} тиков.")
    distance = abs(end - start)
    if 1 + (distance + step - 1) // step > MAX_SCAN_POSITIONS:
        raise ValueError(f"Предел за один запуск — {MAX_SCAN_POSITIONS} позиций. Увеличьте шаг.")
    direction = 1 if end >= start else -1
    positions = list(range(start, end + direction, step * direction))
    if positions[-1] != end:
        positions.append(end)
    return positions


def _rgb8(image: QImage) -> np.ndarray:
    """Конвертирует `QImage` в массив RGB (`uint32`) для суммирования кадров без переполнения."""
    frame = image.convertToFormat(QImage.Format.Format_RGB888)
    if frame.isNull():
        raise ValueError("не удалось преобразовать кадр в RGB8")
    pixels = np.ndarray(
        (frame.height(), frame.width(), 3),
        dtype=np.uint8,
        buffer=frame.constBits(),
        strides=(frame.bytesPerLine(), 3, 1),
    )
    return pixels.astype(np.uint32)


def _has_spectral_line(image: QImage) -> bool:
    """Проверяет наличие заметного пика в узкой центральной горизонтальной полосе кадра."""
    frame = image.scaled(
        640, 480, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation
    ).convertToFormat(QImage.Format.Format_RGB888)
    if frame.width() < 8 or frame.height() < 8:
        return False
    pixels = np.ndarray(
        (frame.height(), frame.width(), 3), dtype=np.uint8,
        buffer=frame.constBits(), strides=(frame.bytesPerLine(), 3, 1),
    )
    center = frame.height() // 2
    half_band = max(1, frame.height() // 100)
    profile = pixels[center - half_band:center + half_band + 1].mean(axis=0).sum(axis=1)
    peaks, _ = find_peaks(profile, prominence=24)
    return bool(peaks.size)


def _focus_position(focus_target: Callable[[int], int], encoder: int) -> int:
    """Вычисляет целевой фокус матрицы и ограничивает его рабочим диапазоном `0..7400`."""
    try:
        value = focus_target(encoder)
        if isinstance(value, (bool, np.bool_)):
            raise TypeError("ожидалось целое число шагов матрицы")
        position = integer_index(value)
    except (ArithmeticError, LookupError, TypeError, ValueError) as error:
        raise ValueError(f"Не удалось вычислить фокус при {encoder} тиках: {error}") from error
    return max(MATRIX_MIN, min(MATRIX_MAX, position))


def _save_position(folder: Path, name: str | None, image: QImage | np.ndarray | None, count: int, manifest: dict) -> None:
    """Атомарно сохраняет кадр (8-бит PNG или `sum_rgb_uint16`) и обновляет `positions.json` через `.tmp`."""
    path = folder / name if name is not None else None
    temporary_image = path.with_suffix(".png.tmp") if path is not None else None
    manifest_path = folder / "positions.json"
    temporary_manifest = folder / "positions.json.tmp"
    try:
        if isinstance(image, QImage):
            if not image.save(str(temporary_image), "PNG"):
                raise OSError(f"Не удалось сохранить {path.name}")
        elif image is not None:
            rgb16 = np.clip(image, 0, 65535).astype(">u2")
            height, width, _ = rgb16.shape
            _write_png_rgb16(temporary_image, width, height, rgb16.tobytes())
        temporary_manifest.write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        if temporary_image is not None:
            temporary_image.replace(path)
        try:
            temporary_manifest.replace(manifest_path)
        except OSError:
            if path is not None:
                path.unlink(missing_ok=True)
            raise
    finally:
        if temporary_image is not None:
            temporary_image.unlink(missing_ok=True)
        temporary_manifest.unlink(missing_ok=True)


class CalibrationController(QObject):
    """Автомат состояний для калибровки, автокалибровки и измерения спектра.

    Общая последовательность прохода:
    `STOP -> HOME -> (HOMEM) -> RUN 1 -> MS 0 -> цикл [SETPE -> POS? -> (SETM) -> кадры -> запись] -> RUN 0`.
    """
    active_changed = Signal(bool)
    board_status_changed = Signal(str)
    camera_status_changed = Signal(str)
    log_message = Signal(str, str)
    spectrum_saved = Signal(object)
    calibration_saved = Signal(object)

    def __init__(self, board: BoardSerial, camera: CameraController, parent: QObject | None = None):
        super().__init__(parent)
        self._board = board
        self._active = False
        self._stage = ""
        self._expected = ""
        self._measurement = False
        self._positions: list[int] = []
        self._position_index = 0
        self._records: list[dict] = []
        self._frames_per_position = 1
        self._output_dir: Path | None = None
        self._accumulator: np.ndarray | None = None
        self._frame_count = 0
        self._discard_frame = False
        self._actual_position = 0
        self._focus_target: Callable[[int], int] | None = None
        self._autofocus = False
        self._line_focus = AUTO_FOCUS_START
        self._visible_count = 0
        self._focus_retry = False
        self._has_focus = False
        self._reference_image: QImage | None = None
        self._focus_search: FocusSearch | None = None
        self._focus_scores: list[float] = []
        self._matrix_position: int | None = None
        self._matrix_target: int | None = None
        self._matrix_action = "capture"
        self._matrix_reached = False
        self._write_task: Future | None = None
        self._current_record: dict | None = None
        self._save_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="spectrometer-scan")

        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.timeout.connect(self._on_timer)
        board.connection_changed.connect(self._on_connection_changed)
        board.activity_changed.connect(self._on_activity_changed)
        board.command_completed.connect(self._on_command_completed)
        board.target_reached.connect(self._on_target_reached)
        board.matrix_target_reached.connect(self._on_matrix_target_reached)
        board.limit_event.connect(self._on_limit_event)
        camera.video_frame_received.connect(self._on_video_frame)

    @property
    def active(self) -> bool:
        return self._active

    @property
    def mode_label(self) -> str:
        if self._autofocus:
            return "Автокалибровка"
        return "Измерение спектра" if self._measurement else "Калибровка"

    @property
    def board_status(self) -> str:
        if not self._active:
            return ""
        if self._stage in {"prepare", "verify_stop"}:
            detail = "остановка предыдущего движения"
        elif self._stage in {"home", "verify_home"}:
            detail = "поиск нуля призмы"
        elif self._stage in {"home_matrix", "verify_matrix_home"}:
            detail = "поиск нуля матрицы"
        elif self._stage in {"moving_matrix", "settling_matrix"}:
            detail = f"установка фокуса, матрица → {self._matrix_target} шагов"
        elif self._stage == "detect_line":
            detail = f"поиск линии при {self._actual_position} тиках и {self._line_focus} шагах матрицы"
        elif self._stage == "focus_frames":
            detail = f"оценка резкости при {self._actual_position} тиках и {self._matrix_position} шагах матрицы"
        elif self._stage == "run_off":
            detail = "выключение драйверов"
        else:
            index = self._position_index
            detail = f"позиция {index + 1}/{len(self._positions)} ({self._positions[index]} тиков)"
        return f"{self.mode_label}: {detail}…"

    # --- Запуск и остановка ---

    def can_start(self, *, camera_ready: bool, capturing: bool) -> bool:
        """Проверяет, что плата свободна, камера готова и другой проход не запущен."""
        return (
            self._board.connection == "connected"
            and self._board.activity == "idle"
            and camera_ready
            and not capturing
            and not self._active
        )

    def start(
        self,
        photo_dir: Path,
        start: int,
        end: int,
        step: int,
        *,
        frames_per_position: int = 1,
        measurement: bool = False,
        focus_target: Callable[[int], int] | None = None,
        autofocus: bool = False,
        focus_start: int = AUTO_FOCUS_START,
    ) -> bool:
        """Проверяет параметры, создаёт папку серии и начинает проход с остановки `STOP`."""
        if self._active or self._board.connection != "connected" or self._board.activity != "idle":
            return False
        self._measurement = measurement
        try:
            positions = scan_positions(start, end, step)
            if measurement and (type(frames_per_position) is not int or not 1 <= frames_per_position <= MAX_FRAMES_PER_POSITION):
                raise ValueError(f"Число кадров на позицию — от 1 до {MAX_FRAMES_PER_POSITION}.")
            if focus_target is not None:
                if not measurement:
                    raise ValueError("Функция фокуса применяется при измерении спектра.")
                for position in positions:
                    _focus_position(focus_target, position)
            if autofocus and measurement:
                raise ValueError("Поиск фокуса на каждой позиции доступен в режиме автокалибровки.")
            if autofocus and (type(focus_start) is not int or not MATRIX_MIN <= focus_start <= MATRIX_MAX):
                raise ValueError(f"Начальный фокус должен быть от {MATRIX_MIN} до {MATRIX_MAX} шагов.")
            output = self._make_output_dir(photo_dir)
        except (OSError, TypeError, ValueError) as error:
            mode = "Автокалибровка" if autofocus else self.mode_label
            self.camera_status_changed.emit(f"{mode}: {error}")
            return False

        self._active = True
        self._stage = "prepare"
        self._positions = positions
        self._position_index = 0
        self._records = []
        self._frames_per_position = frames_per_position if measurement else 1
        self._output_dir = output
        self._accumulator = None
        self._frame_count = 0
        self._focus_target = focus_target
        self._autofocus = autofocus
        self._line_focus = focus_start if autofocus else AUTO_FOCUS_START
        self._visible_count = 0
        self._focus_retry = False
        self._has_focus = False
        self._reference_image = None
        self._focus_search = None
        self._matrix_position = self._matrix_target = None
        self._matrix_reached = False
        self.camera_status_changed.emit(f"{self.mode_label}: {output.parent.name}/{output.name}")
        self.log_message.emit("INFO", f"{self.mode_label}: {start} → {end} тиков, {len(positions)} позиций")
        self.active_changed.emit(True)
        return self._send("prepare", "STOP")

    def _make_output_dir(self, photo_dir: Path) -> Path:
        prefix = "spectrum" if self._measurement else "calibration"
        stem = f"{prefix}_{datetime.now():%Y%m%d_%H%M%S}"
        photo_dir.mkdir(parents=True, exist_ok=True)
        output = photo_dir / stem
        index = 1
        while True:
            try:
                output.mkdir()
                return output
            except FileExistsError:
                output = photo_dir / f"{stem}_{index}"
                index += 1

    def cancel(self, message: str | None = None) -> None:
        # Кнопка STOP сначала снимает флаг активного сканирования, затем сама шлёт приоритетный STOP.
        if self._active:
            self._finish(message or f"{self.mode_label}: остановлено")

    def abort(self, message: str, *, stop_board: bool = False) -> None:
        if self._active:
            self._finish(message, level="ERROR", stop_board=stop_board)

    def close(self) -> None:
        self.cancel()
        self._save_pool.shutdown(wait=False, cancel_futures=True)

    # --- Автомат состояний призмы ---

    def _send(self, stage: str, command: str, value: int | None = None) -> bool:
        self._timer.stop()
        self._stage = stage
        self._expected = command
        self.board_status_changed.emit(self.board_status)
        if self._board.send(command, value):
            return True
        self._fail(f"плата не приняла команду {command}")
        return False

    def _on_connection_changed(self, connection: str) -> None:
        if connection == "disconnected" and self._active:
            self._fail("плата отключена", stop_board=False)

    def _on_activity_changed(self, activity: str) -> None:
        if not self._active or activity != "idle":
            return
        if self._stage == "verify_stop":
            self._send("home", "HOME")
        elif self._stage == "verify_home":
            if self._focus_target is not None or self._autofocus:
                self._send("home_matrix", "HOMEM")
                return
            self._enable_prism()
        elif self._stage == "verify_matrix_home":
            state = self._board.state
            if state is None or state.x_steps != 0 or state.y_steps != 0 or state.sw_mat == 0:
                self._fail("плата не подтвердила нулевую позицию матрицы")
                return
            self._matrix_position = 0
            self._enable_prism()

    def _enable_prism(self) -> None:
        if self._board.run == 1:
            self._send("coarse", "MS", 0)
        else:
            self._send("run_on", "RUN", 1)

    def _wait_for_idle(self, stage: str) -> None:
        self._stage = stage
        self.board_status_changed.emit(self.board_status)
        self._timer.start(VERIFY_TIMEOUT_MS)
        if self._board.activity == "idle":
            self._on_activity_changed("idle")

    def _on_command_completed(self, command: str, ok: bool, message: str) -> None:
        if not self._active or command != self._expected:
            return
        self._expected = ""
        if not ok:
            self._fail(message, stop_board=self._stage != "prepare")
            return

        if self._stage == "prepare":
            self._wait_for_idle("verify_stop")
        elif self._stage == "home":
            self._wait_for_idle("verify_home")
        elif self._stage == "home_matrix":
            self._wait_for_idle("verify_matrix_home")
        elif self._stage == "run_on":
            self._send("coarse", "MS", 0)
        elif self._stage == "coarse":
            if self._autofocus:
                self._move_matrix(self._line_focus, "next")
            else:
                self._next_position()
        elif self._stage == "move_ack":
            self._stage = "moving"
            self._timer.start(POSITION_TIMEOUT_MS)
        elif self._stage == "read_position":
            self._check_prism_position()
        elif self._stage == "moving_matrix":
            if self._matrix_reached:
                self._settle_matrix()
            else:
                self._timer.start(POSITION_TIMEOUT_MS)
        elif self._stage == "run_off":
            self._complete_scan()

    def _complete_scan(self) -> None:
        """Завершает успешный проход и уведомляет вкладку спектра о сохранённой серии."""
        output = self._output_dir
        measurement = self._measurement
        autocalibration = self._autofocus
        captured = [row for row in self._records if row["file"] is not None]
        message = f"{self.mode_label}: сохранено {len(captured)} фото в {output.parent.name}/{output.name}"
        fit_ready = False
        if autocalibration:
            skipped = len(self._positions) - len(captured)
            if skipped:
                message += f". Пропущено точек без линии: {skipped}"
            fit_ready = len({row["actual_encoder_ticks"] for row in captured}) >= 2
            if not fit_ready:
                message += ". Для расчёта модели нужны кадры с линиями хотя бы в двух разных позициях."
        self._finish(message)
        if measurement:
            self.spectrum_saved.emit(output)
        elif fit_ready:
            self.calibration_saved.emit(output)

    def _next_position(self) -> None:
        if self._position_index == len(self._positions):
            self._send("run_off", "RUN", 0)
        else:
            self._send("move_ack", "SETPE", self._positions[self._position_index])

    def _on_target_reached(self) -> None:
        if self._active and self._stage == "moving":
            self._stage = "settling"
            self._timer.start(SETTLE_MS)

    def _check_prism_position(self) -> None:
        position = self._board.position
        target = self._positions[self._position_index]
        if position is None:
            self._fail("плата не сообщила позицию перед съёмкой")
            return
        actual = position.encoder
        start, end = sorted((self._positions[0], self._positions[-1]))
        if not start <= actual <= end or abs(actual - target) > POSITION_TOLERANCE:
            self._fail(f"заданная позиция {target}, фактическая {actual} тиков")
            return
        self._actual_position = actual
        if self._autofocus:
            self._reference_image = None
            self._start_focus_frames("detect_line")
            return
        if self._focus_target is None:
            self._start_frames()
            return
        try:
            target = _focus_position(self._focus_target, actual)
        except ValueError as error:
            self._fail(str(error))
            return
        self._move_matrix(target)

    # --- Фокусировка матрицы ---

    def _advance_focus(self) -> None:
        target = self._focus_search.next_position()
        if target is not None:
            self._move_matrix(target, "score")
            return
        best = self._focus_search.best_position
        self._focus_search = None
        if best is None:
            self._focus_retry = True
            self.log_message.emit("INFO", f"Автокалибровка: при {self._actual_position} тиках фокус не найден.")
            self._advance_position()
            return
        self._focus_retry = False
        self._has_focus = True
        self.log_message.emit("INFO", f"Автокалибровка: призма {self._actual_position} тиков, фокус {best} шагов")
        record = {**self._records[-1], "matrix_steps": best}
        self._write(record, None, update_focus=True)

    def _move_matrix(self, target: int, action: str = "capture") -> None:
        self._matrix_action = action
        if target == self._matrix_position:
            self._matrix_ready()
            return
        self._matrix_target = target
        self._matrix_reached = False
        self._send("moving_matrix", "SETM", target)

    def _on_matrix_target_reached(self, x: int, y: int) -> None:
        if not self._active or self._stage != "moving_matrix" or x != y or x != self._matrix_target:
            return
        self._matrix_reached = True
        if not self._expected:
            self._settle_matrix()

    def _settle_matrix(self) -> None:
        self._matrix_position = self._matrix_target
        self._stage = "settling_matrix"
        self._timer.start(MATRIX_SETTLE_MS)

    def _matrix_ready(self) -> None:
        if self._matrix_action == "next":
            self._next_position()
            return
        if self._matrix_action == "capture":
            self._start_frames()
            return
        self._start_focus_frames("focus_frames")

    def _start_focus_frames(self, stage: str) -> None:
        self._stage = stage
        self._discard_frame = True
        self._frame_count = 0
        self._focus_scores = []
        self.board_status_changed.emit(self.board_status)
        self._timer.start(FRAME_TIMEOUT_MS)

    def _create_focus_search(self) -> FocusSearch:
        """Создаёт план поиска фокуса: от стартовой точки вниз или в окне вокруг прошлого фокуса."""
        if self._has_focus:
            focus_lower = max(MATRIX_MIN, self._line_focus - AUTO_FOCUS_WINDOW)
            focus_upper = min(MATRIX_MAX, self._line_focus + AUTO_FOCUS_WINDOW)
            stop_on_misses = False
        else:
            focus_lower = MATRIX_MIN
            focus_upper = min(MATRIX_MAX, self._line_focus + AUTO_FOCUS_COARSE_STEP)
            stop_on_misses = True
        return FocusSearch(
            focus_lower, focus_upper, AUTO_FOCUS_COARSE_STEP,
            refinements=AUTO_FOCUS_REFINEMENTS, descending=True,
            stop_coarse_early=True, stop_on_misses=stop_on_misses,
        )

    def _handle_line_detection(self, has_line: bool) -> None:
        """Решает, сохранять ли кадр и запускать ли автофокус после проверки видимости линии."""
        if not has_line:
            self.log_message.emit("INFO", f"Автокалибровка: при {self._actual_position} тиках линия не видна. Идём дальше.")
            self._save(None)
            return
        self._visible_count += 1
        is_last = self._position_index == len(self._positions) - 1
        should_focus = (
            self._visible_count == 1
            or is_last
            or self._focus_retry
            or (self._visible_count - 1) % AUTO_FOCUS_EVERY_N == 0
        )
        if should_focus:
            self._focus_search = self._create_focus_search()
        self._save(self._reference_image)
        self._reference_image = None

    def _score_frame(self, image: QImage) -> None:
        """Накапливает оценки по `FOCUS_FRAMES` свежим кадрам и берёт медиану."""
        detecting = self._stage == "detect_line"
        try:
            if detecting:
                score = 1.0 if _has_spectral_line(image) else None
            else:
                score = focus_score(image)
        except (ValueError, MemoryError) as error:
            self._fail(f"Не удалось оценить резкость кадра: {error}")
            return
        if score is not None:
            self._focus_scores.append(score)
            if detecting:
                self._reference_image = image
        self._frame_count += 1
        if self._frame_count == FOCUS_FRAMES:
            self._timer.stop()
            value = median(self._focus_scores) if len(self._focus_scores) >= 2 else None
            if detecting:
                self._handle_line_detection(value is not None)
                return
            self._focus_search.record(self._matrix_position, value)
            self._advance_focus()

    # --- Захват кадров и фоновое сохранение ---

    def _start_frames(self) -> None:
        self._stage = "frames"
        self._frame_count = 0
        self._accumulator = None
        self._discard_frame = True
        self._timer.start(FRAME_TIMEOUT_MS)

    def _on_video_frame(self, image: QImage) -> None:
        if not self._active or self._stage not in {"detect_line", "focus_frames", "frames"} or image.isNull():
            return
        if self._discard_frame:
            self._discard_frame = False
            return
        if self._stage != "frames":
            self._score_frame(image)
            return
        self._timer.start(FRAME_TIMEOUT_MS)
        self._frame_count += 1
        count = self._frames_per_position
        if self._measurement:
            try:
                pixels = _rgb8(image)
                if self._accumulator is None:
                    self._accumulator = pixels
                elif self._accumulator.shape != pixels.shape:
                    raise ValueError("камера изменила размер кадра во время серии")
                else:
                    self._accumulator += pixels
            except (ValueError, MemoryError) as error:
                self._fail(str(error))
                return
            if self._frame_count < count:
                self.camera_status_changed.emit(f"{self.mode_label}: кадр {self._frame_count}/{count}")
                return
        self._save(self._accumulator if self._measurement else image)

    def _save(self, image: QImage | np.ndarray | None) -> None:
        index = len(self._records) + 1
        actual = self._actual_position
        name = None
        if image is not None:
            name = f"{index}.png" if self._measurement else f"{actual}.png"
            if not self._measurement and (self._output_dir / name).exists():
                name = f"{actual}_{index}.png"
        record = {
            "index": index,
            "file": name,
            "target_encoder_ticks": self._positions[self._position_index],
            "actual_encoder_ticks": actual,
        }
        if self._autofocus:
            record["matrix_steps"] = None
        elif self._focus_target is not None:
            record["matrix_steps"] = self._matrix_position
        self._write(record, image)

    def _write(self, record: dict, image: QImage | np.ndarray | None, *, update_focus: bool = False) -> None:
        previous = self._records[:-1] if update_focus else self._records
        manifest = {
            "format_version": 1,
            "mode": "spectrum" if self._measurement else "calibration",
            "image_format": "sum_rgb_uint16" if self._measurement else "camera_png",
            "frames_per_position": self._frames_per_position,
            "positions": [*previous, record],
        }
        self._stage = "writing_focus" if update_focus else "writing"
        self._current_record = record
        self._accumulator = None
        self._write_task = self._save_pool.submit(
            _save_position, self._output_dir, record["file"] if image is not None else None,
            image, self._frames_per_position, manifest,
        )
        self._timer.start(40)

    def _poll_write(self) -> None:
        if not self._write_task.done():
            self._timer.start(40)
            return
        try:
            self._write_task.result()
        except (OSError, ValueError, MemoryError) as error:
            self._fail(str(error))
            return
        self._write_task = None
        record = self._current_record
        self._current_record = None
        if self._stage == "writing_focus":
            self._records[-1] = record
            self._line_focus = record["matrix_steps"]
            self._advance_position()
            return
        self._records.append(record)
        if record["file"] is None:
            detail = f"{record['actual_encoder_ticks']} тиков, линия не найдена"
        else:
            detail = f"{self._output_dir.name}/{record['file']}"
        self.camera_status_changed.emit(f"{self.mode_label}: {detail}")
        if self._focus_search is not None:
            self._advance_focus()
        else:
            self._advance_position()

    def _advance_position(self) -> None:
        self._position_index += 1
        if self._autofocus:
            self._move_matrix(self._line_focus, "next")
        else:
            self._next_position()

    def _on_limit_event(self, message: str) -> None:
        if self._active and self._stage not in {
            "prepare", "verify_stop", "home", "verify_home", "home_matrix", "verify_matrix_home"
        }:
            self._fail(message)

    def _on_timer(self) -> None:
        if not self._active:
            return
        if self._stage == "settling":
            self._send("read_position", "POS?")
        elif self._stage == "settling_matrix":
            self._matrix_ready()
        elif self._stage in {"writing", "writing_focus"}:
            self._poll_write()
        else:
            failure = {
                "moving": "призма не подтвердила достижение позиции",
                "moving_matrix": "матрица не подтвердила достижение фокуса",
                "detect_line": "камера не передала свежие кадры для поиска линии",
                "focus_frames": "камера не передала свежие кадры для автофокуса",
                "frames": "камера не передала свежий кадр",
            }.get(self._stage, "плата не подтвердила состояние")
            self._fail(failure)

    def _fail(self, reason: str, *, stop_board: bool = True) -> None:
        if self._active:
            self._finish(f"{self.mode_label}: прервано. {reason}", level="ERROR", stop_board=stop_board)

    def _finish(self, message: str, *, level: str = "INFO", stop_board: bool = False) -> None:
        self._timer.stop()
        self._active = False
        self._stage = self._expected = ""
        self._accumulator = None
        self._focus_target = None
        self._autofocus = False
        self._reference_image = None
        self._focus_search = None
        self._current_record = None
        if self._write_task is not None:
            self._write_task.cancel()
            self._write_task = None
        if stop_board and self._board.connection == "connected":
            self._board.send("STOP")
        self.camera_status_changed.emit(message)
        self.log_message.emit(level, message)
        self.active_changed.emit(False)
