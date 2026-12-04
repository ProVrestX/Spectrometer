import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QByteArray, QObject, Signal
from PySide6.QtGui import QImage
from PySide6.QtMultimedia import QVideoFrame
from PySide6.QtSerialPort import QSerialPort
from PySide6.QtTest import QSignalSpy
from PySide6.QtWidgets import QApplication

from board_protocol import IDENTITY, MAX_MOVE_DELTA, LineFramer, encode_command, parse_line
from board_serial import BoardSerial
from camera import CameraController, CameraDevice
from main_window import PHOTO_DIR, MainWindow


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
    video_frame_received = Signal(QImage)
    error_occurred = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.selected_device = None
        self.video_enabled = False

    def devices(self):
        return [CameraDevice(b"test-camera", "Тестовая камера")]

    def select_device(self, device_id):
        self.selected_device = device_id
        self.video_enabled = False
        self.ready_changed.emit(device_id == b"test-camera")

    def set_video_enabled(self, enabled: bool) -> bool:
        if not enabled:
            self.video_enabled = False
            return False
        if self.selected_device != b"test-camera":
            self.error_occurred.emit("Камера ещё не готова к видео.")
            return False
        self.video_enabled = True
        return True

    def capture(self):
        return True

    def close(self):
        self.video_enabled = False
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
        self.assertEqual(parse_line("Prism reached target").kind, "target_reached")
        self.assertEqual(parse_line("Prism reached target.").kind, "target_reached")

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

    def test_window_video_toggle_and_interaction_with_photo(self):
        window = self.new_window()
        self.assertFalse(window.take_photo.isEnabled())
        self.assertFalse(window.toggle_video.isEnabled())
        self.assertEqual(window.toggle_video.text(), "Включить видео")

        window.cameras.setCurrentIndex(1)
        self.assertTrue(window.take_photo.isEnabled())
        self.assertTrue(window.toggle_video.isEnabled())

        photo_1 = QImage(16, 8, QImage.Format.Format_RGB32)
        photo_1.fill(0x112233)
        window.take_photo.click()
        window.camera.image_captured.emit(photo_1)
        self.assertEqual(window.photo._image, photo_1)

        window.toggle_video.click()
        self.assertTrue(window.camera.video_enabled)
        self.assertEqual(window.toggle_video.text(), "Выключить видео")
        self.assertEqual(window.camera_status.text(), "Видео включено")

        frame_1 = QImage(16, 8, QImage.Format.Format_RGB32)
        frame_1.fill(0x445566)
        window.camera.video_frame_received.emit(frame_1)
        self.assertEqual(window.photo._image, frame_1)

        window.toggle_video.click()
        self.assertFalse(window.camera.video_enabled)
        self.assertEqual(window.toggle_video.text(), "Включить видео")
        self.assertEqual(window.camera_status.text(), "Видео выключено")
        self.assertEqual(window.photo._image, photo_1)

        frame_2 = QImage(16, 8, QImage.Format.Format_RGB32)
        frame_2.fill(0x778899)
        window.camera.video_frame_received.emit(frame_2)
        self.assertEqual(window.photo._image, photo_1)

        window.toggle_video.click()
        window.camera.video_frame_received.emit(frame_2)
        self.assertEqual(window.photo._image, frame_2)

        window.take_photo.click()
        self.assertFalse(window.camera.video_enabled)
        self.assertEqual(window.toggle_video.text(), "Включить видео")
        self.assertFalse(window.take_photo.isEnabled())
        self.assertFalse(window.toggle_video.isEnabled())

        photo_2 = QImage(16, 8, QImage.Format.Format_RGB32)
        photo_2.fill(0xAABBCC)
        window.camera.image_captured.emit(photo_2)
        self.assertEqual(window.photo._image, photo_2)
        self.assertTrue(window.take_photo.isEnabled())
        self.assertTrue(window.toggle_video.isEnabled())

        window.toggle_video.click()
        window.camera.video_frame_received.emit(frame_1)
        window.camera.error_occurred.emit("Ошибка видео")
        self.assertFalse(window.camera.video_enabled)
        self.assertEqual(window.photo._image, photo_2)
        self.assertEqual(window.camera_status.text(), "Ошибка видео")

    def test_camera_controller_video_frame_gating(self):
        controller = CameraController()
        self.addCleanup(controller.close)
        errors = []
        frames = []
        controller.error_occurred.connect(errors.append)
        controller.video_frame_received.connect(frames.append)

        self.assertFalse(controller.set_video_enabled(True))
        self.assertEqual(errors, ["Камера ещё не готова к видео."])

        image = QImage(16, 8, QImage.Format.Format_RGBA8888)
        image.fill(0x112233)
        frame = QVideoFrame(image)

        controller._on_video_frame_changed(frame)
        self.assertEqual(frames, [])

        controller._video_enabled = True
        controller._on_video_frame_changed(frame)
        self.assertEqual(len(frames), 1)
        self.assertFalse(frames[0].isNull())

        controller.close()
        self.assertFalse(controller._video_enabled)

    def test_window_save_photo_saves_automatically_to_photo_folder(self):
        window = self.new_window()
        self.assertFalse(window.save_photo.isEnabled())
        self.assertEqual(window._photo_dir, PHOTO_DIR)

        with tempfile.TemporaryDirectory() as tmpdir:
            photo_dir = Path(tmpdir) / "photo"
            window._photo_dir = photo_dir

            window.cameras.setCurrentIndex(1)
            photo_img = QImage(16, 8, QImage.Format.Format_RGB32)
            photo_img.fill(0x112233)
            window.take_photo.click()
            window.camera.image_captured.emit(photo_img)
            self.assertTrue(window.save_photo.isEnabled())

            window.save_photo.click()
            self.assertTrue(photo_dir.is_dir())
            saved_files = sorted(photo_dir.glob("*.png"))
            self.assertEqual(len(saved_files), 1)
            saved_1 = saved_files[0]
            loaded_1 = QImage(str(saved_1))
            self.assertFalse(loaded_1.isNull())
            self.assertEqual((loaded_1.width(), loaded_1.height()), (16, 8))
            self.assertEqual(window.camera_status.text(), f"Фото сохранено: photo/{saved_1.name}")

            window.toggle_video.click()
            frame_img = QImage(24, 12, QImage.Format.Format_RGB32)
            frame_img.fill(0x445566)
            window.camera.video_frame_received.emit(frame_img)
            window.save_photo.click()

            saved_files = sorted(photo_dir.glob("*.png"))
            self.assertEqual(len(saved_files), 2)
            saved_2 = [p for p in saved_files if p != saved_1][0]
            loaded_2 = QImage(str(saved_2))
            self.assertFalse(loaded_2.isNull())
            self.assertEqual((loaded_2.width(), loaded_2.height()), (24, 12))
            self.assertEqual(window.camera_status.text(), f"Фото сохранено: photo/{saved_2.name}")

            window._photo_dir = saved_1
            window.save_photo.click()
            self.assertEqual(window.camera_status.text(), "Не удалось сохранить фото")

    def test_window_calibration_full_sequence(self):
        window = self.new_window()
        self.assertEqual(window.calibrate.text(), "Калибровка")
        self.assertFalse(window.calibrate.isEnabled())

        connect_board(window.board, self.port)
        self.assertFalse(window.calibrate.isEnabled())

        window.cameras.setCurrentIndex(1)
        self.assertTrue(window.calibrate.isEnabled())

        with tempfile.TemporaryDirectory() as tmpdir:
            window._photo_dir = Path(tmpdir) / "photo"
            window.calibrate.click()

            self.assertTrue(window.camera.video_enabled)
            self.assertEqual(self.port.outgoing[-1], b"HOME\n")
            self.assertFalse(window.calibrate.isEnabled())
            self.assertFalse(window.home.isEnabled())
            self.assertFalse(window.take_photo.isEnabled())
            self.assertFalse(window.toggle_video.isEnabled())
            self.assertTrue(window.stop.isEnabled())

            cal_dirs = list((Path(tmpdir) / "photo").glob("calibration_*"))
            self.assertEqual(len(cal_dirs), 1)
            cal_dir = cal_dirs[0]

            # A pre-HOME frame must not be reused as position 0 after HOME.
            stale_frame = QImage(8, 8, QImage.Format.Format_RGB32)
            stale_frame.fill(0x010203)
            window.camera.video_frame_received.emit(stale_frame)

            self.port.receive(b"Homing prism...\r\n")
            self.port.receive(b"Prism homing complete.\r\n")
            self.assertEqual(self.port.outgoing[-1], b"POS?\n")
            self.port.receive(POSITION)
            self.assertEqual(self.port.outgoing[-1], b"READ?\n")
            self.port.receive(state_line(1))

            self.assertEqual(self.port.outgoing[-1], b"MS 1\n")
            self.port.receive(b"Prism MS = 1\r\n")
            self.assertEqual(self.port.outgoing[-1], b"SPEEDP 1000\n")
            self.port.receive(b"Set Prism max speed = 1000\r\n")
            self.assertEqual(self.port.outgoing[-1], b"ACCELP 5000\n")
            self.port.receive(b"Set Prism accel = 5000\r\n")

            # Waiting for a fresh camera frame at position 0 before sending MOVP 10000.
            self.assertEqual(self.port.outgoing[-1], b"ACCELP 5000\n")
            frame_0 = QImage(16, 8, QImage.Format.Format_RGB32)
            frame_0.fill(0x112233)
            window.camera.video_frame_received.emit(frame_0)
            self.assertTrue((cal_dir / "0.png").exists())
            self.assertEqual(self.port.outgoing[-1], b"MOVP 10000\n")

            self.port.receive(b"Move Prism delta = 10000\r\n")
            self.port.receive(b"POS: 5\r\n")
            self.assertEqual(len(list(cal_dir.glob("*.png"))), 1)

            frame_10 = QImage(20, 10, QImage.Format.Format_RGB32)
            frame_10.fill(0x445566)
            window.camera.video_frame_received.emit(frame_10)
            self.port.receive(b"POS: 10\r\n")
            self.assertTrue((cal_dir / "10.png").exists())

            # Encoder jitter back to 9 and up to 10 again must not overwrite 10.png.
            window.camera.video_frame_received.emit(stale_frame)
            self.port.receive(b"POS: 9\r\nPOS: 10\r\n")

            frame_20 = QImage(24, 12, QImage.Format.Format_RGB32)
            frame_20.fill(0x778899)
            window.camera.video_frame_received.emit(frame_20)
            self.port.receive(b"POS: 22\r\n")
            self.assertTrue((cal_dir / "20.png").exists())

            self.port.receive(b"Prism reached target\r\n")
            self.assertEqual(self.port.outgoing[-1], b"RUN 0\n")
            self.port.receive(b"Run: 0\r\n")

            self.assertFalse(window._calibrating)
            self.assertFalse(window.camera.video_enabled)
            self.assertTrue(window.calibrate.isEnabled())
            self.assertIn("Калибровка завершена", window.camera_status.text())
            self.assertEqual(
                (QImage(str(cal_dir / "0.png")).size().toTuple(),
                 QImage(str(cal_dir / "10.png")).size().toTuple(),
                 QImage(str(cal_dir / "20.png")).size().toTuple()),
                ((16, 8), (20, 10), (24, 12)),
            )

    def test_window_calibration_stop_cancels_cleanly(self):
        window = self.new_window()
        connect_board(window.board, self.port)
        window.cameras.setCurrentIndex(1)

        with tempfile.TemporaryDirectory() as tmpdir:
            window._photo_dir = Path(tmpdir) / "photo"
            window.calibrate.click()
            self.assertTrue(window._calibrating)
            self.assertTrue(window.camera.video_enabled)

            self.port.receive(b"Homing prism...\r\n")
            window.stop.click()
            self.assertFalse(window._calibrating)
            self.assertFalse(window.camera.video_enabled)
            self.assertEqual(window.camera_status.text(), "Калибровка остановлена")
            self.assertEqual(self.port.outgoing[-1], b"STOP\n")

            self.port.receive(b"Prism homing complete.\r\n")
            self.port.receive(b"All motors stopped.\r\n")
            self.port.receive(POSITION)
            self.port.receive(state_line(0))
            self.assertTrue(window.calibrate.isEnabled())


if __name__ == "__main__":
    unittest.main()
