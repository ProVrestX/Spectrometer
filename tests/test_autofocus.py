import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
from PySide6.QtCore import QObject, Signal
from PySide6.QtGui import QImage
from PySide6.QtSerialPort import QSerialPort
from PySide6.QtWidgets import QApplication

from autofocus import AutofocusController, focus_score
from board_protocol import IDENTITY
from board_serial import BoardSerial


class SerialPort(QObject):
    readyRead = Signal()
    errorOccurred = Signal(QSerialPort.SerialPortError)

    def __init__(self):
        super().__init__()
        self.sent = []
        self.incoming = b""
        self.opened = False

    def setPortName(self, value):
        pass

    setBaudRate = setDataBits = setParity = setStopBits = setFlowControl = setPortName

    def open(self, mode):
        self.opened = True
        return True

    def isOpen(self):
        return self.opened

    def close(self):
        self.opened = False

    def write(self, data):
        self.sent.append(data.decode().strip())
        return len(data)

    def readAll(self):
        data, self.incoming = self.incoming, b""
        return data

    def receive(self, *lines):
        self.incoming = ("\r\n".join(lines) + "\r\n").encode()
        self.readyRead.emit()


class Camera(QObject):
    video_frame_received = Signal(QImage)
    error_occurred = Signal(str)


def spectral_line(width):
    pixels = np.full((80, 640), 4, dtype=np.uint8)
    line = np.concatenate((np.linspace(0, 200, width), np.linspace(200, 0, width)))
    pixels[:, 320 - width:320 + width] += line.astype(np.uint8)
    return QImage(pixels.tobytes(), 640, 80, 640, QImage.Format.Format_Grayscale8).copy()


class AutofocusTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.port = SerialPort()
        self.board = BoardSerial(serial_port=self.port)
        self.camera = Camera()
        self.focus = AutofocusController(self.board, self.camera)
        self.messages = []
        self.focus.camera_status_changed.connect(self.messages.append)
        self.addCleanup(self.board.disconnect_port)
        self.assertTrue(self.board.connect_port("COM1"))
        self.port.receive(IDENTITY)
        self.port.receive("Motors initialized.")
        self.snapshot(run=0)

    def snapshot(self, *, run):
        self.assertEqual(self.port.sent[-1], "POS?")
        self.port.receive("PRISM ENC: 0, STEP: 0, TARGET: 0")
        self.assertEqual(self.port.sent[-1], "READ?")
        self.port.receive(
            "P=0 (ENC=0, spd=1000.0), X=0 (spd=500.0), Y=0 (spd=500.0), "
            f"RUN={run}, SW_MIN=1, SW_MAX=1, SW_MAT=1"
        )

    def begin_focus(self):
        self.assertTrue(self.focus.start(100, 300, 100))
        self.assertEqual(self.port.sent[-1], "STOP")
        self.port.receive("All motors stopped.")
        self.snapshot(run=0)
        self.assertEqual(self.port.sent[-1], "HOMEM")
        self.port.receive("Homing matrix...", "Matrix homing complete.")
        self.snapshot(run=1)

    def frames(self, image):
        for _ in range(3):
            self.camera.video_frame_received.emit(image)

    def sample(self, position, image):
        self.assertEqual(self.port.sent[-1], f"SETM {position}")
        self.port.receive(f"Set Matrix(X+Y) target = {position}")
        self.port.receive(f"Matrix(X+Y) reached target: X={position}, Y={position + 1}")
        self.frames(image)
        self.assertFalse(self.focus._settle.isActive())
        self.port.receive(f"Matrix(X+Y) reached target: X={position}, Y={position}")
        self.assertTrue(self.focus._settle.isActive())
        self.frames(image)
        self.assertEqual(self.port.sent[-1], f"SETM {position}")
        self.focus._settle.stop()
        self.focus._begin_capture()
        self.frames(image)

    def test_selects_sharpest_fresh_frames_and_returns_matrix(self):
        sharp = spectral_line(5)
        blurred = spectral_line(35)
        self.assertGreater(focus_score(sharp), focus_score(blurred))
        self.begin_focus()
        self.sample(100, blurred)
        self.sample(200, sharp)
        self.sample(300, blurred)
        self.sample(150, blurred)
        self.sample(250, blurred)
        self.assertEqual(self.port.sent[-1], "SETM 200")
        self.port.receive("Matrix(X+Y) reached target: X=200, Y=200")
        self.assertEqual(self.port.sent[-1], "SETM 200")
        self.port.receive("Set Matrix(X+Y) target = 200")
        self.assertEqual(self.port.sent[-1], "RUN 0")
        self.port.receive("Run: 0")
        self.assertFalse(self.focus.active)
        self.assertTrue(self.messages[-1].endswith("200"))

    def test_camera_error_stops_matrix_motion(self):
        self.begin_focus()
        self.assertEqual(self.port.sent[-1], "SETM 100")
        self.camera.error_occurred.emit("Camera unplugged")
        self.assertEqual(self.port.sent[-1], "STOP")
        self.assertFalse(self.focus.active)
        self.assertIn("Camera unplugged", self.messages[-1])


if __name__ == "__main__":
    unittest.main()
