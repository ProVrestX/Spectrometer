"""Событийно-ориентированное подключение к плате спектрометра по последовательному порту.

Основные сценарии:
- при подключении выполняется рукопожатие `*IDN? -> INIT -> POS? -> READ?`;
- обычные команды отправляются строго по одной с контролем таймаута и подтверждения;
- команда `STOP` имеет приоритет и может прервать текущую операцию или `HOME`/`HOMEM`;
- после `HOME`, `STOP`, концевиков и таймаутов состояние перечитывается через `POS?` и `READ?`.
"""

from collections import deque
from dataclasses import dataclass, replace

from PySide6.QtCore import QIODevice, QObject, QTimer, Signal
from PySide6.QtSerialPort import QSerialPort

from board_protocol import BAUD_RATE, BoardState, LineFramer, Message, Position, encode_command, parse_line


IDENTITY_TIMEOUT_MS = 3000
REPLY_TIMEOUT_MS = 2000
HOME_TIMEOUT_MS = 32000

_SNAPSHOT = ("POS?", "READ?")
_MOVE_COMMANDS = {"MOVP", "SETP", "MOVPE", "SETPE", "MOVM", "SETM"}
_HOME_COMMANDS = {"HOME", "HOMEM"}
_ERROR_CAPABLE_COMMANDS = _MOVE_COMMANDS | {"RUN", "MS", "SPEEDP", "SPEEDM", "ACCELP"}
_REPLIES = {
    "*IDN?": {"identity"},
    "POS?": {"position"},
    "READ?": {"state"},
    "MOVP": {"move"},
    "SETP": {"set"},
    "MOVPE": {"move_encoder"},
    "SETPE": {"set_encoder"},
    "MOVM": {"move_matrix"},
    "SETM": {"set_matrix"},
    "RUN": {"run"},
    "MS": {"ms"},
    "SPEEDP": {"speed"},
    "SPEEDM": {"speed_matrix"},
    "ACCELP": {"accel"},
    "HOME": {"home_complete", "home_error"},
    "HOMEM": {"home_complete", "home_error"},
    "STOP": {"stop"},
    "INIT": {"init"},
}


@dataclass(frozen=True)
class _Pending:
    """Ожидаемый ответ на отправленную команду."""
    command: str
    value: int | None
    role: str  # "user", "handshake" или "verify"

    def matches(self, reply: Message) -> bool:
        """Проверяет, соответствует ли входящее сообщение ожидаемой команде."""
        if reply.kind == "reply_error":
            return self.role == "user" and self.command in _ERROR_CAPABLE_COMMANDS
        return reply.kind in _REPLIES[self.command] and (
            self.value is None or self.value == reply.value
        )


class BoardSerial(QObject):
    """Управляет обменом с платой Teensy, её состоянием, таймаутами и сигналами для GUI."""
    connection_changed = Signal(str)
    activity_changed = Signal(str)
    position_changed = Signal(object)
    state_changed = Signal(object)
    log_line = Signal(str, str)
    command_completed = Signal(str, bool, str)
    target_reached = Signal()
    matrix_target_reached = Signal(int, int)
    limit_event = Signal(str)

    def __init__(self, parent=None, *, serial_port=None):
        super().__init__(parent)
        self._port = serial_port if serial_port is not None else QSerialPort(self)
        self._port.readyRead.connect(self._receive)
        self._port.errorOccurred.connect(self._serial_error)
        self._timeout = QTimer(self)
        self._timeout.setSingleShot(True)
        self._timeout.timeout.connect(self._command_timeout)

        self._connection = "disconnected"
        self._activity = "idle"
        self._reset_session_state()

    def _reset_session_state(self) -> None:
        """Сбрасывает буфер строк, очередь проверок, флаги движения и кеш состояния платы."""
        self._framer = LineFramer()
        self._position: Position | None = None
        self._state: BoardState | None = None
        self._run: int | None = None
        self._ms: int | None = None
        self._speed: int | float | None = None
        self._matrix_speed: int | float | None = None
        self._acceleration: int | None = None
        self._pending: _Pending | None = None
        self._checks: deque[str] = deque()
        self._sequence_role: str | None = None
        self._homing = False
        self._backoff = False
        self._uncertain = False
        self._refresh_needed = False

    @property
    def connection(self) -> str:
        return self._connection

    @property
    def activity(self) -> str:
        return self._activity

    @property
    def position(self) -> Position | None:
        return self._position

    @property
    def state(self) -> BoardState | None:
        return self._state

    @property
    def run(self) -> int | None:
        return self._run

    @property
    def ms(self) -> int | None:
        return self._ms

    @property
    def speed(self) -> int | float | None:
        return self._speed

    @property
    def matrix_speed(self) -> int | float | None:
        return self._matrix_speed

    @property
    def acceleration(self) -> int | None:
        return self._acceleration

    # --- Подключение и отправка команд ---

    def connect_port(self, name: str) -> bool:
        """Открывает COM-порт и запускает рукопожатие `*IDN? -> INIT -> POS? -> READ?`."""
        if self._connection != "disconnected":
            return self._reject("Последовательный порт уже открыт.")
        if not name:
            return self._reject("Выберите COM-порт платы.")

        self._set_connection("connecting")
        self._port.setPortName(name)
        self._port.setBaudRate(BAUD_RATE)
        self._port.setDataBits(QSerialPort.DataBits.Data8)
        self._port.setParity(QSerialPort.Parity.NoParity)
        self._port.setStopBits(QSerialPort.StopBits.OneStop)
        self._port.setFlowControl(QSerialPort.FlowControl.NoFlowControl)
        if not self._port.open(QIODevice.OpenModeFlag.ReadWrite):
            if self._connection != "disconnected":
                self._close(f"Не удалось открыть {name}. {self._port.errorString()}", "ERROR")
            return False

        self.log_line.emit("INFO", f"Открыт {name}. Проверка платы на скорости {BAUD_RATE} бод.")
        self._start_checks("handshake", ("*IDN?", "INIT", *_SNAPSHOT))
        return self._connection != "disconnected"

    def disconnect_port(self) -> None:
        """Закрывает последовательный порт, если он открыт."""
        if self._connection != "disconnected":
            self._close("Порт закрыт.")

    def send(self, command: str, value: int | None = None) -> bool:
        """Проверяет состояние платы и отправляет пользовательскую команду."""
        try:
            wire = encode_command(command, value)
        except ValueError as error:
            return self._reject(str(error))

        if self._connection != "connected":
            return self._reject("Сначала подключите плату.")
        if command == "STOP":
            return self._send_stop(wire)
        if self._activity == "uncertain" and command in _SNAPSHOT:
            self._start_checks("verify", _SNAPSHOT)
            return self._connection == "connected"
        if self._activity != "idle":
            return self._reject("Дождитесь завершения текущей операции с платой.")
        if command in _MOVE_COMMANDS and self._run != 1:
            return self._reject("Перед перемещением включите драйверы кнопкой RUN 1.")
        if command in _HOME_COMMANDS:
            self._homing = True
            self._run = None

        timeout = HOME_TIMEOUT_MS if command in _HOME_COMMANDS else REPLY_TIMEOUT_MS
        return self._write(_Pending(command, value, "user"), wire, timeout)

    def _send_stop(self, wire: bytes) -> bool:
        """Немедленно отправляет `STOP`, сбрасывая текущую очередь ожиданий."""
        previous = self._pending
        if previous is not None and previous.command == "STOP":
            return False

        self._timeout.stop()
        self._pending = None
        self._checks.clear()
        self._sequence_role = None
        self._refresh_needed = False

        timeout = HOME_TIMEOUT_MS if self._homing else REPLY_TIMEOUT_MS
        accepted = self._write(_Pending("STOP", None, "user"), wire, timeout)
        if previous is not None and previous.role == "user":
            self.command_completed.emit(previous.command, False, "Ожидание ответа прервано командой STOP.")
        return accepted

    def _start_checks(self, role: str, commands: tuple[str, ...]) -> None:
        self._sequence_role = role
        self._checks = deque(commands)
        self._advance_checks()

    def _advance_checks(self) -> None:
        if self._checks:
            command = self._checks.popleft()
            timeout = IDENTITY_TIMEOUT_MS if command == "*IDN?" else REPLY_TIMEOUT_MS
            self._write(_Pending(command, None, self._sequence_role), encode_command(command), timeout)
        else:
            role = self._sequence_role
            self._sequence_role = None
            self._uncertain = False
            # Текущая прошивка отвечает на POS?/READ? только вне режима HOME.
            self._homing = False
            if role == "handshake":
                self._set_connection("connected")
                self.log_line.emit("INFO", "Плата подтверждена. Начальное состояние получено.")
            self._maybe_refresh()

    def _write(self, pending: _Pending, wire: bytes, timeout: int) -> bool:
        self._pending = pending
        self._timeout.start(timeout)
        self._update_activity()
        self.log_line.emit("TX", wire.decode("ascii").rstrip("\n"))
        accepted = self._port.write(wire)
        if accepted != len(wire) and self._connection != "disconnected":
            self._close(f"Не удалось отправить {pending.command}. {self._port.errorString()}", "ERROR")
        return self._connection != "disconnected"

    # --- Приём и разбор сообщений ---

    def _receive(self) -> None:
        """Читает байты из порта, разбирает строки и обновляет состояние и ожидания."""
        dropped = self._framer.dropped_lines
        lines = self._framer.feed(bytes(self._port.readAll()))
        if dropped != self._framer.dropped_lines:
            self.log_line.emit("ERROR", "Пропущена слишком длинная строка от платы.")
        for line in lines:
            if self._connection == "disconnected":
                break
            message = parse_line(line)
            # Частый поток телеметрии POS: не засоряет журнал.
            if message.kind != "telemetry":
                self.log_line.emit("RX", message.text)
            self._apply_message(message)
            if self._pending is not None and self._pending.matches(message):
                self._complete(message)
            else:
                self._maybe_refresh()

    def _apply_message(self, message: Message) -> None:
        kind, value = message.kind, message.value
        if kind == "telemetry":
            self._set_encoder(value)
        elif kind == "position":
            self._set_position(value)
        elif kind == "state":
            self._state = value
            self._run = value.run
            if value.run == 0:
                self._backoff = False
            self._speed = value.prism_speed
            self._matrix_speed = value.x_speed
            self._set_encoder(value.encoder)
            self.state_changed.emit(value)
        elif kind == "run":
            self._run = value
            if value == 0:
                self._backoff = False
        elif kind == "ms":
            self._ms = value
        elif kind == "speed":
            self._speed = value
        elif kind == "speed_matrix":
            self._matrix_speed = value
        elif kind == "accel":
            self._acceleration = value
        elif kind == "home_started":
            self._homing = True
            self._backoff = False
            self._run = None
        elif kind in {"home_complete", "home_error"}:
            self._homing = False
            self._refresh_needed = True
            if self._pending is not None and self._pending.command == "STOP":
                self._timeout.start(REPLY_TIMEOUT_MS)
        elif kind == "limit_start":
            self._backoff = True
            self._run = 1
            self.limit_event.emit(message.text)
        elif kind in {"limit_complete", "limit_error", "limit_notice", "stop"}:
            self._backoff = False
            self._run = 0
            if kind == "stop":
                self._homing = False
            self._refresh_needed = True
            if kind in {"limit_error", "limit_notice"}:
                self.limit_event.emit(message.text)
        elif kind == "target_reached":
            if isinstance(value, Position):
                self._set_position(value)
            self.target_reached.emit()
        elif kind == "matrix_target_reached":
            self.matrix_target_reached.emit(*value)
        elif kind == "motion_error":
            self.limit_event.emit(message.text)
        elif kind == "init":
            self._homing = False
            self._backoff = False
            self._run = 0
            self._ms = 0
            self._acceleration = None
            if self._sequence_role != "handshake":
                self._refresh_needed = True

    def _set_encoder(self, encoder: int) -> None:
        position = replace(self._position, encoder=encoder) if self._position else Position(encoder)
        self._set_position(position)

    def _set_position(self, position: Position) -> None:
        if position != self._position:
            self._position = position
            self.position_changed.emit(position)

    def _complete(self, message: Message) -> None:
        pending = self._pending
        self._pending = None
        self._timeout.stop()
        if pending.role != "user":
            self._advance_checks()
            return

        ok = message.kind not in {"home_error", "reply_error"}
        self._maybe_refresh()
        self.command_completed.emit(pending.command, ok, message.text)

    def _maybe_refresh(self) -> None:
        if (
            self._refresh_needed
            and self._connection == "connected"
            and self._pending is None
            and self._sequence_role is None
            and (self._uncertain or not (self._homing or self._backoff))
        ):
            self._refresh_needed = False
            self._start_checks("verify", _SNAPSHOT)
        else:
            self._update_activity()

    # --- Состояние и таймауты ---

    def _command_timeout(self) -> None:
        pending = self._pending
        if pending is None:
            return
        self._pending = None
        self._checks.clear()
        self._sequence_role = None
        reason = f"Истекло время ожидания ответа на {pending.command}."

        if pending.role == "handshake":
            self._close(reason, "ERROR")
            return

        self._uncertain = True
        self.log_line.emit("ERROR", reason)
        if pending.role == "user":
            self._forget_confirmation(pending.command)
            self._refresh_needed = True
            self._maybe_refresh()
            self.command_completed.emit(pending.command, False, reason)
        else:
            self._refresh_needed = False
            self._update_activity()

    def _forget_confirmation(self, command: str) -> None:
        """Сбрасывает кешированный параметр, если подтверждение команды истекло по таймауту."""
        if command in _HOME_COMMANDS | {"RUN", "STOP"}:
            self._run = None
        elif command == "MS":
            self._ms = None
        elif command == "SPEEDP":
            self._speed = None
        elif command == "SPEEDM":
            self._matrix_speed = None
        elif command == "ACCELP":
            self._acceleration = None

    def _serial_error(self, error) -> None:
        if error != QSerialPort.SerialPortError.NoError and self._connection != "disconnected":
            self._close(f"Ошибка последовательного порта. {self._port.errorString()}", "ERROR")

    def _close(self, reason: str, level: str = "INFO") -> None:
        """Закрывает порт, сбрасывает состояние сессии и уведомляет подписчиков."""
        pending = self._pending
        self._timeout.stop()
        self._reset_session_state()
        self._set_connection("disconnected")
        if self._port.isOpen():
            self._port.close()
        self._update_activity()
        self.position_changed.emit(None)
        self.state_changed.emit(None)
        self.log_line.emit(level, reason)
        if pending is not None and pending.role == "user":
            self.command_completed.emit(pending.command, False, reason)

    def _reject(self, reason: str) -> bool:
        self.log_line.emit("ERROR", reason)
        return False

    def _set_connection(self, connection: str) -> None:
        if connection != self._connection:
            self._connection = connection
            self.connection_changed.emit(connection)

    def _update_activity(self) -> None:
        """Вычисляет текущее состояние занятости платы по приоритету флагов."""
        pending = self._pending
        if pending is not None and pending.command == "STOP":
            activity = "stopping"
        elif self._sequence_role is not None:
            activity = "verifying"
        elif self._uncertain:
            activity = "uncertain"
        elif self._homing:
            activity = "homing"
        elif self._backoff:
            activity = "backoff"
        elif pending is not None:
            activity = "waiting"
        else:
            activity = "idle"
        if activity != self._activity:
            self._activity = activity
            self.activity_changed.emit(activity)
