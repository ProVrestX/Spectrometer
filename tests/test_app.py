import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QByteArray, QObject, QSize, Signal
from PySide6.QtGui import QImage
from PySide6.QtMultimedia import QVideoFrame, QVideoFrameFormat
from PySide6.QtSerialPort import QSerialPort
from PySide6.QtTest import QSignalSpy
from PySide6.QtWidgets import QApplication

from board_protocol import IDENTITY, LONG_MAX, MAX_MOVE_DELTA, LineFramer, encode_command, parse_line
from board_serial import BoardSerial
from camera import VIDEO_FPS, VIDEO_FRAME_INTERVAL_S, CameraController, CameraDevice, _select_camera_format
from main_window import PHOTO_DIR, SERIES_PHOTO_COUNT, MainWindow


POSITION = b"PRISM ENC: 0, STEP: 0, TARGET: 0\r\n"


def state_line(run):
    return (
        f"P=0 (ENC=0, spd=1000.0), X=0 (spd=2000.0), Y=0 (spd=2000.0), "
        f"RUN={run}, SW_MIN=1, SW_MAX=1, SW_MAT=1\r\n"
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
    port.receive(b"Motors initialized.\r\n")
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
        self.assertEqual((state.value.run, state.value.prism_speed, state.value.sw_min, state.value.sw_mat), (1, 1000.0, 1, 1))
        self.assertEqual((unknown.kind, unknown.text), ("unknown", "new firmware message"))
        self.assertEqual(parse_line("POS: -12").value, -12)
        self.assertEqual(parse_line("Prism reached target").kind, "target_reached")
        self.assertEqual(parse_line("Prism reached target.").kind, "target_reached")

    def test_state_sw_mat_optional(self):
        with_mat_0 = parse_line("P=10 (ENC=1, spd=1000.0), X=20 (spd=500.0), Y=30 (spd=500.0), RUN=1, SW_MIN=1, SW_MAX=1, SW_MAT=0")
        self.assertEqual(with_mat_0.kind, "state")
        self.assertEqual(with_mat_0.value.sw_mat, 0)

        legacy = parse_line("P=10 (ENC=1, spd=1000.0), X=20 (spd=500.0), Y=30 (spd=500.0), RUN=0, SW_MIN=1, SW_MAX=1")
        self.assertEqual(legacy.kind, "state")
        self.assertIsNone(legacy.value.sw_mat)

    def test_homing_messages(self):
        for line, expected_kind in [
            ("Homing prism...", "home_started"),
            ("Prism homing complete.", "home_complete"),
            ("Prism homing stopped.", "home_error"),
            ("ERROR: Prism homing timeout.", "home_error"),
            ("Homing matrix...", "home_started"),
            ("Matrix homing complete.", "home_complete"),
            ("Matrix homing stopped.", "home_error"),
            ("ERROR: Matrix homing timeout.", "home_error"),
        ]:
            with self.subTest(line=line):
                self.assertEqual(parse_line(line).kind, expected_kind)

    def test_matrix_messages(self):
        for line, expected_kind, expected_value in [
            ("Move Prism encoder delta = -15", "move_encoder", -15),
            ("Set Prism encoder target = 42", "set_encoder", 42),
            ("Move Matrix(X+Y) delta = -25", "move_matrix", -25),
            ("Set Matrix(X+Y) target = 100", "set_matrix", 100),
            ("Set Matrix(X+Y) max speed = 1500", "speed_matrix", 1500),
            ("Limit switch MATRIX_MIN triggered! Backing off...", "limit_start", None),
            ("Limit switch MATRIX_MIN triggered!", "limit_notice", None),
            ("Backoff from limit switch MATRIX_MIN complete.", "limit_complete", None),
            ("ERROR: Backoff timeout from limit switch MATRIX_MIN!", "limit_error", None),
        ]:
            with self.subTest(line=line):
                msg = parse_line(line)
                self.assertEqual((msg.kind, msg.value), (expected_kind, expected_value))

    def test_validation(self):
        self.assertEqual(encode_command("MOVP", -12), b"MOVP -12\n")
        self.assertEqual(encode_command("MOVPE", -15), b"MOVPE -15\n")
        self.assertEqual(encode_command("SETPE", 42), b"SETPE 42\n")
        self.assertEqual(encode_command("MOVM", -25), b"MOVM -25\n")
        self.assertEqual(encode_command("SETM", 100), b"SETM 100\n")
        self.assertEqual(encode_command("MS", 1), b"MS 1\n")
        self.assertEqual(encode_command("SPEEDP", 1000), b"SPEEDP 1000\n")
        self.assertEqual(encode_command("SPEEDM", 1500), b"SPEEDM 1500\n")
        self.assertEqual(encode_command("ACCELP", 5000), b"ACCELP 5000\n")
        self.assertEqual(encode_command("HOMEM"), b"HOMEM\n")
        self.assertEqual(encode_command("STOP"), b"STOP\n")
        for command, value in [
            ("MOVP", MAX_MOVE_DELTA + 1),
            ("MOVPE", LONG_MAX + 1),
            ("SETPE", -LONG_MAX - 1),
            ("MOVM", LONG_MAX + 1),
            ("SETM", -LONG_MAX - 1),
            ("RUN", 2),
            ("SPEEDM", 0),
            ("ACCELP", 0),
            ("HOMEM", 1),
            ("STOP", 1),
        ]:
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
        self.assertEqual(board.ms, 0)
        self.assertEqual(board.activity, "idle")
        self.assertEqual(self.port.outgoing, [b"*IDN?\n", b"INIT\n", b"POS?\n", b"READ?\n"])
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
        self.assertFalse(hasattr(window, "acceleration"))
        self.assertFalse(hasattr(window, "set_acceleration"))
        connect_board(window.board, self.port)
        window.delta.setText("-10")
        window.encoder_delta.setText("-15")
        window.matrix_delta.setText("-25")
        self.assertFalse(window.move.isEnabled())
        self.assertFalse(window.move_encoder.isEnabled())
        self.assertFalse(window.matrix_move.isEnabled())
        self.assertFalse(window.set_speed.isEnabled())
        self.assertFalse(window.set_matrix_speed.isEnabled())
        window.speed.setText("1000")
        window.matrix_speed.setText("1500")
        window.microstep_mode.setCurrentIndex(1)
        for button, command, reply in [
            (window.enable_drivers, b"RUN 1", b"Run: 1"),
            (window.move, b"MOVP -10", b"Move Prism delta = -10"),
            (window.move_encoder, b"MOVPE -15", b"Move Prism encoder delta = -15"),
            (window.matrix_move, b"MOVM -25", b"Move Matrix(X+Y) delta = -25"),
            (window.disable_drivers, b"RUN 0", b"Run: 0"),
            (window.set_microstep, b"MS 1", b"Prism MS = 1"),
            (window.set_speed, b"SPEEDP 1000", b"Set Prism max speed = 1000"),
            (window.set_matrix_speed, b"SPEEDM 1500", b"Set Matrix(X+Y) max speed = 1500"),
            (window.read_position, b"POS?", POSITION.rstrip()),
            (window.read_state, b"READ?", state_line(0).rstrip()),
        ]:
            with self.subTest(command=command):
                self.assertTrue(button.isEnabled())
                button.click()
                self.assertEqual(self.port.outgoing[-1], command + b"\n")
                self.port.receive(reply + b"\r\n")
        self.assertNotIn("шаг/с²", window.settings.text())
        self.assertEqual(window.matrix_settings.text(), "На плате: 2000 шаг/с")
        window.home.click()
        self.assertEqual(self.port.outgoing[-1], b"HOME\n")
        window.stop.click()
        self.assertEqual(self.port.outgoing[-1], b"STOP\n")
        self.assertIn("При HOME", window.board_status.text())

    def test_window_home_matrix_sends_homem_and_completes(self):
        window = self.new_window()
        self.assertEqual(window.home_matrix.text(), "HOME Matrix")
        self.assertFalse(window.home_matrix.isEnabled())

        connect_board(window.board, self.port)
        self.assertTrue(window.home_matrix.isEnabled())

        completions = []
        window.board.command_completed.connect(lambda *args: completions.append(args))
        window.home_matrix.click()
        self.assertEqual(self.port.outgoing[-1], b"HOMEM\n")
        self.assertEqual(window.board.activity, "homing")
        self.assertFalse(window.home_matrix.isEnabled())
        self.assertTrue(window.stop.isEnabled())

        self.port.receive(b"Homing matrix...\r\n")
        self.assertEqual(window.board.activity, "homing")

        self.port.receive(b"Matrix homing complete.\r\n")
        self.assertIn(("HOMEM", True, "Matrix homing complete."), completions)
        self.assertEqual(self.port.outgoing[-1], b"POS?\n")
        self.port.receive(POSITION)
        self.assertEqual(self.port.outgoing[-1], b"READ?\n")
        self.port.receive(state_line(0))
        self.assertEqual(window.board.activity, "idle")
        self.assertTrue(window.home_matrix.isEnabled())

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

    def test_camera_format_selection_prefers_yuyv(self):
        self.assertGreater(VIDEO_FPS, 0)
        self.assertAlmostEqual(VIDEO_FRAME_INTERVAL_S, 1.0 / VIDEO_FPS)

        def make_fmt(pixel_fmt, w, h, min_fps):
            return SimpleNamespace(
                pixelFormat=lambda: pixel_fmt,
                resolution=lambda: QSize(w, h),
                minFrameRate=lambda: min_fps,
            )

        jpeg_4k = make_fmt(QVideoFrameFormat.PixelFormat.Format_Jpeg, 2560, 1440, 25.0)
        yuyv_sd = make_fmt(QVideoFrameFormat.PixelFormat.Format_YUYV, 640, 480, 25.0)
        yuyv_hd = make_fmt(QVideoFrameFormat.PixelFormat.Format_YUYV, 1280, 720, 25.0)

        self.assertIs(_select_camera_format([jpeg_4k, yuyv_sd, yuyv_hd]), yuyv_hd)
        self.assertIsNone(_select_camera_format([jpeg_4k]))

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

    def test_window_save_series_captures_frames_to_folder(self):
        self.assertEqual(SERIES_PHOTO_COUNT, 16)
        window = self.new_window()
        self.assertEqual(window.save_series.text(), "Сохранить серию фото")
        self.assertFalse(window.save_series.isEnabled())

        window.cameras.setCurrentIndex(1)
        self.assertTrue(window.save_series.isEnabled())
        self.assertFalse(window.camera.video_enabled)

        with tempfile.TemporaryDirectory() as tmpdir:
            photo_dir = Path(tmpdir) / "photo"
            window._photo_dir = photo_dir

            window.save_series.click()
            self.assertTrue(window.camera.video_enabled)
            self.assertFalse(window.save_series.isEnabled())
            self.assertFalse(window.take_photo.isEnabled())
            self.assertFalse(window.toggle_video.isEnabled())
            self.assertFalse(window.save_photo.isEnabled())

            series_dirs = sorted(photo_dir.glob("frames_*"))
            self.assertEqual(len(series_dirs), 1)
            series_dir = series_dirs[0]

            for index in range(1, SERIES_PHOTO_COUNT + 1):
                frame = QImage(16, 8, QImage.Format.Format_RGB32)
                frame.fill(0x101010 * index)
                window.camera.video_frame_received.emit(frame)

            self.assertFalse(window.camera.video_enabled)
            self.assertTrue(window.save_series.isEnabled())
            self.assertTrue(window.save_photo.isEnabled())
            self.assertEqual(
                window.camera_status.text(),
                f"Серия сохранена ({SERIES_PHOTO_COUNT} фото): photo/{series_dir.name}",
            )
            saved_names = sorted((p.name for p in series_dir.glob("*.png")), key=lambda n: int(n[:-4]))
            self.assertEqual(saved_names, [f"{i}.png" for i in range(1, SERIES_PHOTO_COUNT + 1)])

            # Starting a second series while video is already enabled keeps video active afterwards.
            window.toggle_video.click()
            self.assertTrue(window.camera.video_enabled)
            window.save_series.click()
            for index in range(1, SERIES_PHOTO_COUNT + 1):
                frame = QImage(12, 6, QImage.Format.Format_RGB32)
                frame.fill(0x050505 * index)
                window.camera.video_frame_received.emit(frame)

            self.assertTrue(window.camera.video_enabled)
            self.assertEqual(len(list(photo_dir.glob("frames_*"))), 2)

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

            self.assertEqual(self.port.outgoing[-1], b"MS 0\n")
            self.port.receive(b"Prism MS = 0\r\n")
            self.assertEqual(self.port.outgoing[-1], b"SPEEDP 1000\n")
            self.port.receive(b"Set Prism max speed = 1000\r\n")
            self.assertEqual(self.port.outgoing[-1], b"ACCELP 5000\n")
            self.port.receive(b"Set Prism accel = 5000\r\n")
            self.assertEqual(self.port.outgoing[-1], b"SETP 7000\n")
            self.port.receive(b"Set Prism target = 7000\r\n")

            # A frame received during prepositioning must be discarded before MS 1.
            window.camera.video_frame_received.emit(stale_frame)
            self.port.receive(b"Prism reached target: STEP=7000, ENC=164\r\n")
            self.assertEqual(self.port.outgoing[-1], b"MS 1\n")
            self.port.receive(b"Prism MS = 1\r\n")

            # Waiting for a fresh camera frame at start position 164 before sending MOVP 10000.
            self.assertEqual(self.port.outgoing[-1], b"MS 1\n")
            frame_start = QImage(16, 8, QImage.Format.Format_RGB32)
            frame_start.fill(0x112233)
            window.camera.video_frame_received.emit(frame_start)
            self.assertTrue((cal_dir / "164.png").exists())
            self.assertEqual(self.port.outgoing[-1], b"MOVP 10000\n")

            self.port.receive(b"Move Prism delta = 10000\r\n")
            self.port.receive(b"POS: 166\r\n")
            self.assertEqual(len(list(cal_dir.glob("*.png"))), 1)

            frame_168 = QImage(20, 10, QImage.Format.Format_RGB32)
            frame_168.fill(0x445566)
            window.camera.video_frame_received.emit(frame_168)
            self.port.receive(b"POS: 168\r\n")
            self.assertTrue((cal_dir / "168.png").exists())

            # Encoder jitter back to 167 and up to 168 again must not overwrite 168.png.
            window.camera.video_frame_received.emit(stale_frame)
            self.port.receive(b"POS: 167\r\nPOS: 168\r\n")

            frame_176 = QImage(24, 12, QImage.Format.Format_RGB32)
            frame_176.fill(0x778899)
            window.camera.video_frame_received.emit(frame_176)
            self.port.receive(b"POS: 176\r\n")
            self.assertTrue((cal_dir / "176.png").exists())

            self.port.receive(b"Prism reached target\r\n")
            self.assertEqual(self.port.outgoing[-1], b"RUN 0\n")
            self.port.receive(b"Run: 0\r\n")

            self.assertFalse(window.calibration.active)
            self.assertFalse(window.camera.video_enabled)
            self.assertTrue(window.calibrate.isEnabled())
            self.assertIn("Калибровка завершена", window.camera_status.text())
            self.assertEqual(
                (QImage(str(cal_dir / "164.png")).size().toTuple(),
                 QImage(str(cal_dir / "168.png")).size().toTuple(),
                 QImage(str(cal_dir / "176.png")).size().toTuple()),
                ((16, 8), (20, 10), (24, 12)),
            )

    def test_window_calibration_stop_cancels_cleanly(self):
        window = self.new_window()
        connect_board(window.board, self.port)
        window.cameras.setCurrentIndex(1)

        with tempfile.TemporaryDirectory() as tmpdir:
            window._photo_dir = Path(tmpdir) / "photo"
            window.calibrate.click()
            self.assertTrue(window.calibration.active)
            self.assertTrue(window.camera.video_enabled)

            self.port.receive(b"Homing prism...\r\n")
            window.stop.click()
            self.assertFalse(window.calibration.active)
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
