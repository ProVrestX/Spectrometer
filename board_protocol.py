"""Текстовый протокол обмена между настольным приложением и прошивкой Teensy.

Модуль определяет:
- допустимые команды и проверку их аргументов (`encode_command`);
- разбор строк-ответов платы в типизированные сообщения (`parse_line`);
- сборку полных строк из произвольных фрагментов потока (`LineFramer`).
"""

import re
from dataclasses import dataclass


BAUD_RATE = 115200
IDENTITY = "Lab_ust_Spectrometer interface v. 1.0 (C) 2026"
LONG_MAX = (1 << 31) - 1
MAX_MOVE_DELTA = LONG_MAX // 16

# --- Команды ---

# Команды без аргументов и допустимые целочисленные диапазоны для остальных команд.
_NO_ARGUMENT = {"*IDN?", "POS?", "READ?", "HOME", "HOMEM", "STOP", "INIT"}
_ARGUMENT_LIMITS = {
    "MOVP": (-MAX_MOVE_DELTA, MAX_MOVE_DELTA),
    "SETP": (-MAX_MOVE_DELTA, MAX_MOVE_DELTA),
    "MOVPE": (-LONG_MAX, LONG_MAX),
    "SETPE": (-LONG_MAX, LONG_MAX),
    "MOVM": (-LONG_MAX, LONG_MAX),
    "SETM": (-LONG_MAX, LONG_MAX),
    "RUN": (0, 1),
    "MS": (0, 1),
    "SPEEDP": (1, LONG_MAX),
    "SPEEDM": (1, LONG_MAX),
    "ACCELP": (1, LONG_MAX),
}


@dataclass(frozen=True)
class Position:
    """Позиция призмы: показание энкодера и (из ответа POS?) шаги и цель."""
    encoder: int
    step: int | None = None
    target: int | None = None


@dataclass(frozen=True)
class BoardState:
    """Снимок состояния осей, драйверов и концевиков из ответа READ?."""
    prism_steps: int
    encoder: int
    prism_speed: float
    x_steps: int
    x_speed: float
    y_steps: int
    y_speed: float
    run: int
    sw_min: int
    sw_max: int
    sw_mat: int | None = None


@dataclass(frozen=True)
class Message:
    """Разобранная строка ответа платы с исходным текстом для журнала."""
    kind: str
    text: str
    value: int | Position | BoardState | tuple[int, int] | None = None


def encode_command(command: str, value: int | None = None) -> bytes:
    """Проверяет команду и аргумент, возвращая ASCII-строку с переводом строки."""
    if command in _NO_ARGUMENT:
        if value is not None:
            raise ValueError(f"Команда {command} не принимает аргумент.")
        return f"{command}\n".encode("ascii")

    if command not in _ARGUMENT_LIMITS:
        raise ValueError(f"Неизвестная команда {command}.")

    minimum, maximum = _ARGUMENT_LIMITS[command]
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"Для {command} требуется целое число от {minimum} до {maximum}.")
    return f"{command} {value}\n".encode("ascii")


# --- Разбор ответов платы ---

# Регулярные выражения для числовых и составных ответов платы.
_INTEGER = r"-?[0-9]{1,10}"
_SPEED = r"[0-9]{1,12}\.[0-9]"
_POSITION = re.compile(rf"PRISM ENC: ({_INTEGER}), STEP: ({_INTEGER}), TARGET: ({_INTEGER})")
_TARGET_REACHED = re.compile(rf"Prism reached target: STEP=({_INTEGER}), ENC=({_INTEGER})")
_MATRIX_TARGET = re.compile(rf"Matrix\(X\+Y\) reached target: X=({_INTEGER}), Y=({_INTEGER})")
_STATE = re.compile(
    rf"P=({_INTEGER}) \(ENC=({_INTEGER}), spd=({_SPEED})\), "
    rf"X=({_INTEGER}) \(spd=({_SPEED})\), Y=({_INTEGER}) \(spd=({_SPEED})\), "
    r"RUN=([01]), SW_MIN=([01]), SW_MAX=([01])(?:, SW_MAT=([01]))?"
)
_NUMERIC_LINES = {
    "telemetry": re.compile(rf"POS: ({_INTEGER})"),
    "move": re.compile(rf"Move Prism delta = ({_INTEGER})"),
    "set": re.compile(rf"Set Prism target = ({_INTEGER})"),
    "move_encoder": re.compile(rf"Move Prism encoder delta = ({_INTEGER})"),
    "set_encoder": re.compile(rf"Set Prism encoder target = ({_INTEGER})"),
    "move_matrix": re.compile(rf"Move Matrix\(X\+Y\) delta = ({_INTEGER})"),
    "set_matrix": re.compile(rf"Set Matrix\(X\+Y\) target = ({_INTEGER})"),
    "run": re.compile(r"Run: ([01])"),
    "ms": re.compile(r"Prism MS = ([01])"),
    "speed": re.compile(rf"Set Prism max speed = ({_INTEGER})"),
    "speed_matrix": re.compile(rf"Set Matrix\(X\+Y\) max speed = ({_INTEGER})"),
    "accel": re.compile(rf"Set Prism accel = ({_INTEGER})"),
}
_EXACT_LINES = {
    IDENTITY: "identity",
    "All motors stopped.": "stop",
    "Motors initialized.": "init",
    "Homing prism...": "home_started",
    "Prism homing complete.": "home_complete",
    "Prism homing stopped.": "home_error",
    "ERROR: Prism homing timeout.": "home_error",
    "Homing matrix...": "home_started",
    "Matrix homing complete.": "home_complete",
    "Matrix homing stopped.": "home_error",
    "ERROR: Matrix homing timeout.": "home_error",
    "Prism reached target": "target_reached",
    "Prism reached target.": "target_reached",
    "ERROR: Prism encoder move timeout!": "motion_error",
    "Limit switch MIN triggered! Backing off...": "limit_start",
    "Limit switch MAX triggered! Backing off...": "limit_start",
    "Limit switch MIN triggered!": "limit_notice",
    "Limit switch MAX triggered!": "limit_notice",
    "Backoff from limit switch MIN complete.": "limit_complete",
    "Backoff from limit switch MAX complete.": "limit_complete",
    "ERROR: Both MIN and MAX limit switches triggered!": "limit_error",
    "ERROR: Opposite limit switch MIN triggered during backoff!": "limit_error",
    "ERROR: Opposite limit switch MAX triggered during backoff!": "limit_error",
    "ERROR: Backoff timeout from limit switch MIN!": "limit_error",
    "ERROR: Backoff timeout from limit switch MAX!": "limit_error",
    "Limit switch MATRIX_MIN triggered! Backing off...": "limit_start",
    "Limit switch MATRIX_MIN triggered!": "limit_notice",
    "Backoff from limit switch MATRIX_MIN complete.": "limit_complete",
    "ERROR: Backoff timeout from limit switch MATRIX_MIN!": "limit_error",
}


def parse_line(line: str) -> Message:
    """Преобразует одну полную строку от платы в сообщение, сохраняя исходный текст."""
    text = line.rstrip("\r\n")
    # Сначала проверяем фиксированные строки (статусы, ошибки концевиков, окончание HOME).
    kind = _EXACT_LINES.get(text)
    if kind is not None:
        return Message(kind, text)

    if match := _POSITION.fullmatch(text):
        return Message("position", text, Position(*(int(value) for value in match.groups())))

    if match := _TARGET_REACHED.fullmatch(text):
        step, enc = (int(value) for value in match.groups())
        return Message("target_reached", text, Position(encoder=enc, step=step, target=step))
    if match := _MATRIX_TARGET.fullmatch(text):
        return Message("matrix_target_reached", text, (int(match[1]), int(match[2])))

    if text.startswith("Prism reached target"):
        return Message("target_reached", text)

    if match := _STATE.fullmatch(text):
        p, enc, p_speed, x, x_speed, y, y_speed, run, sw_min, sw_max, sw_mat = match.groups()
        state = BoardState(
            int(p), int(enc), float(p_speed), int(x), float(x_speed), int(y),
            float(y_speed), int(run), int(sw_min), int(sw_max),
            int(sw_mat) if sw_mat is not None else None,
        )
        return Message("state", text, state)

    for kind, pattern in _NUMERIC_LINES.items():
        if match := pattern.fullmatch(text):
            return Message(kind, text, int(match[1]))

    if text.startswith(("**Error**:", "Unknown command:")):
        return Message("reply_error", text)
    return Message("unknown", text)


# --- Сборка строк из потока байт ---

class LineFramer:
    """Собирает полные строки по разделителям CR/LF из произвольных порций байт."""

    def __init__(self):
        self._buffer = bytearray()
        self._discarding = False
        self.dropped_lines = 0

    def feed(self, data: bytes) -> list[str]:
        """Добавляет очередную порцию байт и возвращает список завершённых строк."""
        lines = []
        for byte in data:
            if byte in (10, 13):  # LF или CR завершают текущую строку.
                if self._buffer:
                    lines.append(self._buffer.decode("ascii", errors="replace"))
                    self._buffer.clear()
                self._discarding = False
            elif not self._discarding:
                # Ограничиваем буфер 4096 байтами, чтобы повреждённый поток не переполнил память.
                if len(self._buffer) == 4096:
                    self._buffer.clear()
                    self._discarding = True
                    self.dropped_lines += 1
                else:
                    self._buffer.append(byte)
        return lines
