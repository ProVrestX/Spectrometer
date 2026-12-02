import os
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QByteArray, QObject, Signal
from PySide6.QtGui import QImage
from PySide6.QtSerialPort import QSerialPort
from PySide6.QtTest import QSignalSpy
from PySide6.QtWidgets import QApplication

from board_protocol import IDENTITY, MAX_MOVE_DELTA, LineFramer, encode_command, parse_line
from board_serial import BoardSerial
from camera import CameraDevice
from main_window import MainWindow


POSITION = b"PRISM ENC: 0, STEP: 0, TARGET: 0\r\n"


def state_line(run):
    return (
        f"P=0 (ENC=0, spd=1000.0), X=0 (spd=2000.0), Y=0 (spd=2000.0), "
        f"RUN={run}, SW_MIN=1, SW_MAX=1\r\n"
    ).encode("ascii")


class FakePort(QObject):
    readyRead = Signal()
    bytesWritten = Signal(int)
    errorOccurred = Signal(QSerialPort.SerialPortError)

    def __init__(self):
        super().__init__()
        self.settings = {}
        self.outgoing = []
        self.incoming = b""
        self.opened = False

    def __getattr__(self, name):
        if name in {"setBaudRate", "setDataBits", "setParity", "setStopBits", "setFlowControl"}:
            return lambda value: self.settings.setdefault(name, value) is not None
        raise AttributeError(name)

    def setPortName(self, value):
        self.name = value

    def portName(self):
        return self.name

    def errorString(self):
        return "Тестовый сбой COM"

    def open(self, mode):
        self.opened = True
        return True

    def isOpen(self):
        return self.opened

    def close(self):
        self.opened = False

    def clear(self, *_):
        self.incoming = b""
        return True

    def bytesToWrite(self):
        return 0

    def write(self, data):
        self.outgoing.append(bytes(data))
        return len(data)

    def readAll(self):
        data, self.incoming = self.incoming, b""
        return QByteArray(data)

    def receive(self, data):
        self.incoming += data
        self.readyRead.emit()


class FakeCamera(QObject):
    devices_changed = Signal(object)
    ready_changed = Signal(bool)
    image_captured = Signal(QImage)
    error_occurred = Signal(str)

    def devices(self):
        return [CameraDevice(b"test-camera", "Тестовая камера")]

    def select_device(self, device_id):
        self.ready_changed.emit(device_id == b"test-camera")

    def capture(self):
        return True

    def close(self):
        self.ready_changed.emit(False)


def connect_board(board, port, run=0):
    assert board.connect_port("COM99")
    port.receive(IDENTITY.encode("ascii") + b"\r\n")
    port.receive(POSITION)
    port.receive(state_line(run))


class ProtocolTests(unittest.TestCase):
    def test_fragmented_telemetry_and_responses(self):
        framer = LineFramer()
        self.assertEqual(framer.feed(b"POS: -"), [])
        self.assertEqual(framer.feed(b"12\r"), ["POS: -12"])
        lines = framer.feed(b"\n" + POSITION + state_line(1) + b"new firmware message\n")
        position, state, unknown = [parse_line(line) for line in lines]
        self.assertEqual((position.value.encoder, position.value.target), (0, 0))
        self.assertEqual((state.value.run, state.value.prism_speed, state.value.sw_min), (1, 1000.0, 1))
        self.assertEqual((unknown.kind, unknown.text), ("unknown", "new firmware message"))
        self.assertEqual(parse_line("POS: -12").value, -12)

    def test_validation(self):
        self.assertEqual(encode_command("MOVP", -12), b"MOVP -12\n")
        self.assertEqual(encode_command("MS", 1), b"MS 1\n")
        self.assertEqual(encode_command("SPEEDP", 1000), b"SPEEDP 1000\n")
        self.assertEqual(encode_command("ACCELP", 5000), b"ACCELP 5000\n")
        self.assertEqual(encode_command("STOP"), b"STOP\n")
        for command, value in [("MOVP", MAX_MOVE_DELTA + 1), ("RUN", 2), ("ACCELP", 0), ("STOP", 1)]:
            with self.subTest(command=command, value=value), self.assertRaises(ValueError):
                encode_command(command, value)


class QtTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.port = FakePort()

    def new_board(self):
        board = BoardSerial(serial_port=self.port)
        self.addCleanup(board.disconnect_port)
        return board

    def new_window(self):
        with (
            patch("main_window.BoardSerial", side_effect=lambda parent: BoardSerial(parent, serial_port=self.port)),
            patch("main_window.CameraController", FakeCamera),
        ):
            window = MainWindow()
        self.addCleanup(window.close)
        window.show()
        return window

    def test_interleaved_move_confirmation_and_telemetry(self):
        board = self.new_board()
        completions = []
        board.command_completed.connect(lambda *args: completions.append(args))
        connect_board(board, self.port, run=1)
        self.assertEqual(board.connection, "connected")
        self.assertEqual(board.run, 1)
        self.assertEqual(self.port.outgoing, [b"*IDN?\n", b"POS?\n", b"READ?\n"])
        self.assertTrue(board.send("MOVP", -10))
        self.port.receive(b"POS: -")
        self.port.receive(b"5\r\nMove Prism delta = -10\r\nPOS: -7\r\n")
        self.assertIn(("MOVP", True, "Move Prism delta = -10"), completions)
        self.assertEqual(board.position.encoder, -7)

    def test_stop_does_not_wait_for_home_and_requires_its_own_reply(self):
        board = self.new_board()
        completions = []
        board.command_completed.connect(lambda *args: completions.append(args))
        connect_board(board, self.port)
        self.assertTrue(board.send("HOME"))
        self.port.receive(b"Homing prism...\r\n")
        self.assertEqual(board.activity, "homing")
        self.assertTrue(board.send("STOP"))
        self.assertEqual(self.port.outgoing[-2:], [b"HOME\n", b"STOP\n"])
        self.port.receive(b"Prism homing complete.\r\n")
        self.assertEqual(board.activity, "stopping")
        self.assertFalse(any(command == "STOP" for command, _, _ in completions))
        self.port.receive(b"All motors stopped.\r\n")
        self.assertIn(("STOP", True, "All motors stopped."), completions)
        self.assertEqual(board.run, 0)

    def test_limit_recovery_and_usb_disconnect(self):
        board = self.new_board()
        connect_board(board, self.port, run=1)
        self.port.receive(b"Limit switch MIN triggered! Backing off...\r\n")
        self.assertEqual(board.activity, "backoff")
        self.assertFalse(board.send("MOVP", -1))
        self.port.receive(b"Backoff from limit switch MIN complete.\r\n")
        self.assertEqual(board.run, 0)
        self.port.errorOccurred.emit(QSerialPort.SerialPortError.ResourceError)
        self.assertEqual(board.connection, "disconnected")
        self.assertIsNone(board.position)
        self.assertIsNone(board.run)

    def test_move_timeout_verifies_state_without_repeating_motion(self):
        board = self.new_board()
        connect_board(board, self.port, run=1)
        completions = QSignalSpy(board.command_completed)
        with patch("board_serial.REPLY_TIMEOUT_MS", 15):
            self.assertTrue(board.send("MOVP", 10))
        self.assertTrue(completions.wait(1000))
        self.assertEqual(self.port.outgoing[-2:], [b"MOVP 10\n", b"POS?\n"])
        self.assertEqual(completions.at(0)[:2], ["MOVP", False])
        self.port.receive(POSITION)
        self.port.receive(state_line(1))
        self.assertEqual(board.activity, "idle")
        self.assertEqual(self.port.outgoing.count(b"MOVP 10\n"), 1)

    def test_window_controls_send_the_firmware_commands(self):
        window = self.new_window()
        connect_board(window.board, self.port)
        window.delta.setText("-10")
        self.assertFalse(window.move.isEnabled())
        self.assertFalse(window.set_speed.isEnabled())
        window.speed.setText("1000")
        window.acceleration.setText("5000")
        window.microstep_mode.setCurrentIndex(1)
        for button, command, reply in [
            (window.enable_drivers, b"RUN 1", b"Run: 1"),
            (window.move, b"MOVP -10", b"Move Prism delta = -10"),
            (window.disable_drivers, b"RUN 0", b"Run: 0"),
            (window.set_microstep, b"MS 1", b"Prism MS = 1"),
            (window.set_speed, b"SPEEDP 1000", b"Set Prism max speed = 1000"),
            (window.set_acceleration, b"ACCELP 5000", b"Set Prism accel = 5000"),
            (window.read_position, b"POS?", POSITION.rstrip()),
            (window.read_state, b"READ?", state_line(0).rstrip()),
        ]:
            with self.subTest(command=command):
                self.assertTrue(button.isEnabled())
                button.click()
                self.assertEqual(self.port.outgoing[-1], command + b"\n")
                self.port.receive(reply + b"\r\n")
        window.home.click()
        self.assertEqual(self.port.outgoing[-1], b"HOME\n")
        window.stop.click()
        self.assertEqual(self.port.outgoing[-1], b"STOP\n")
        self.assertIn("При HOME", window.board_status.text())

    def test_window_capture_during_telemetry_and_preserves_photo_after_camera_error(self):
        window = self.new_window()
        position_refresh = QSignalSpy(window._position_timer.timeout)
        connect_board(window.board, self.port, run=1)
        window.cameras.setCurrentIndex(1)
        self.assertTrue(window.take_photo.isEnabled())
        window.take_photo.click()
        self.assertFalse(window.take_photo.isEnabled())
        self.port.receive(b"POS: -8\r\nPOS: -9\r\n")
        image = QImage(16, 8, QImage.Format.Format_RGB32)
        image.fill(0x224488)
        window.camera.image_captured.emit(image)
        self.assertTrue(position_refresh.wait(1000))
        self.assertIn("-9", window.encoder.text())
        self.assertNotIn("POS: -9", window.journal.toPlainText())
        self.assertEqual(window.photo._image, image)
        self.assertTrue(window.stop.isEnabled())
        window.take_photo.click()
        window.camera.error_occurred.emit("Ошибка тестовой камеры")
        self.assertEqual(window.photo._image, image)
        self.assertEqual(window.camera_status.text(), "Ошибка тестовой камеры")
        self.assertTrue(window.take_photo.isEnabled())


if __name__ == "__main__":
    unittest.main()
