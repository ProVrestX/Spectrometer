import json
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest
import zlib

from PySide6.QtCore import QByteArray, QObject, Signal
from PySide6.QtGui import QColor, QImage
from PySide6.QtWidgets import QApplication

from board_serial import BoardSerial
from calibration import CalibrationController, scan_positions


class FakePort(QObject):
    readyRead = Signal()
    errorOccurred = Signal(object)

    def __init__(self):
        super().__init__()
        self.sent = []
        self.opened = False

    def __getattr__(self, name):
        if name.startswith("set"):
            return lambda value: True
        raise AttributeError(name)

    def open(self, mode):
        self.opened = True
        return True

    def close(self):
        self.opened = False

    def isOpen(self):
        return self.opened

    def write(self, data):
        self.sent.append(bytes(data).decode().rstrip())
        return len(data)

    def feed(self, *lines):
        self.data = QByteArray(("\r\n".join(lines) + "\r\n").encode())
        self.readyRead.emit()

    def readAll(self):
        return self.data


class FakeCamera(QObject):
    video_frame_received = Signal(QImage)

    def frame(self, color):
        image = QImage(3, 2, QImage.Format.Format_RGB888)
        image.fill(QColor(*color))
        self.video_frame_received.emit(image)


class ScanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(["test_scan", "-platform", "offscreen"])

    def setUp(self):
        self.port = FakePort()
        self.board = BoardSerial(serial_port=self.port)
        self.camera = FakeCamera()
        self.scan = CalibrationController(self.board, self.camera)
        self.addCleanup(self.scan.close)
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.assertTrue(self.board.connect_port("COM1"))
        self.port.feed("Lab_ust_Spectrometer interface v. 1.0 (C) 2026")
        self.port.feed("Motors initialized.")
        self.feed_snapshot(run=0)

    def feed_snapshot(self, run):
        self.port.feed("PRISM ENC: 0, STEP: 0, TARGET: 0")
        self.port.feed(
            "P=0 (ENC=0, spd=1000.0), X=0 (spd=500.0), Y=0 (spd=500.0), "
            f"RUN={run}, SW_MIN=1, SW_MAX=1, SW_MAT=1"
        )

    def start_scan(self, start, end, step, **options):
        self.assertTrue(self.scan.start(self.root, start, end, step, **options))
        self.assertEqual(self.port.sent[-1], "STOP")
        self.port.feed("All motors stopped.")
        self.feed_snapshot(run=0)
        self.assertEqual(self.port.sent[-1], "HOME")
        self.port.feed("Homing prism...", "Prism homing complete.")
        self.feed_snapshot(run=1)
        self.port.feed("Prism MS = 0")

    def reach(self, target, actual):
        self.assertEqual(self.port.sent[-1], f"SETPE {target}")
        self.port.feed(
            f"Set Prism encoder target = {target}",
            f"Prism reached target: STEP=101, ENC={actual}",
        )
        self.scan._on_timer()
        self.assertEqual(self.port.sent[-1], "POS?")
        self.port.feed(f"PRISM ENC: {actual}, STEP: 101, TARGET: 101")

    def flush_write(self):
        self.scan._write_task.result(timeout=3)
        self.scan._on_timer()

    def test_inclusive_ranges_and_validation(self):
        self.assertEqual(scan_positions(-5, 6, 4), [-5, -1, 3, 6])
        self.assertEqual(scan_positions(12, 6, 4), [12, 8, 6])
        with self.assertRaises(ValueError):
            scan_positions(0, 100000, 1)
        with self.assertRaises(ValueError):
            scan_positions(1, 3, 0)

    def test_measurement_saves_mean_rgb16_at_each_stop(self):
        self.start_scan(12, 6, 4, frames_per_position=2, measurement=True)
        for target in (12, 8, 6):
            self.camera.frame((255, 255, 255))  # Motion frames are ignored.
            self.reach(target, target)
            self.camera.frame((0, 0, 0))  # The first queued frame is discarded.
            self.camera.frame((1, 42, 255))
            self.camera.frame((2, 43, 255))
            self.flush_write()
        self.assertEqual(self.port.sent[-1], "RUN 0")
        self.port.feed("Run: 0")
        self.assertFalse(self.scan.active)

        folder, = self.root.iterdir()
        manifest = json.loads((folder / "positions.json").read_text(encoding="utf-8"))
        records = manifest["positions"]
        self.assertEqual([row["actual_encoder_ticks"] for row in records], [12, 8, 6])
        self.assertEqual([row["file"] for row in records], ["1.png", "2.png", "3.png"])
        png = (folder / "1.png").read_bytes()
        self.assertEqual(png[24:26], b"\x10\x02")  # 16-bit RGB PNG.
        length = struct.unpack_from(">I", png, 33)[0]
        self.assertEqual(png[37:41], b"IDAT")
        raw_pixels = zlib.decompress(png[41:41 + length])
        self.assertEqual(struct.unpack_from(">3H", raw_pixels, 1), (386, 10923, 65535))

    def test_out_of_range_aborts_and_keeps_captured_positions(self):
        self.start_scan(-10, -4, 4)
        self.reach(-10, -10)
        self.camera.frame((0, 0, 0))
        self.camera.frame((1, 42, 255))
        self.flush_write()
        self.reach(-6, -2)
        self.assertFalse(self.scan.active)
        self.assertEqual(self.port.sent[-1], "STOP")
        folder, = self.root.iterdir()
        self.assertTrue((folder / "-10.png").exists())
        manifest = json.loads((folder / "positions.json").read_text(encoding="utf-8"))
        self.assertEqual(len(manifest["positions"]), 1)

    def test_adaptive_measurement_waits_then_records_confirmed_exposure_at_each_stop(self):
        ready = []

        def prepare(callback):
            ready.append(callback)
            return True

        self.camera.prepare_spectral_exposure = prepare
        self.start_scan(12, 22, 10, frames_per_position=2, measurement=True, adaptive_exposure=True)
        for target, exposure in ((12, 7.8125), (22, 31.25)):
            self.reach(target, target)
            self.assertEqual(self.scan._stage, "exposure")
            for _ in range(5):
                self.camera.frame((255, 255, 255))
            self.assertIsNone(self.scan._write_task)
            self.camera.exposure_ms = exposure
            ready.pop()()
            self.camera.frame((0, 0, 0))
            self.camera.frame((1, 42, 255))
            self.camera.frame((2, 43, 255))
            self.flush_write()
        self.port.feed("Run: 0")

        folder, = self.root.iterdir()
        manifest = json.loads((folder / "positions.json").read_text(encoding="utf-8"))
        self.assertEqual([row["exposure_ms"] for row in manifest["positions"]], [7.8125, 31.25])

    def test_cancel_during_metering_releases_the_camera_request(self):
        pending = []

        def prepare(callback):
            pending.append(callback)
            return True

        self.camera.prepare_spectral_exposure = prepare
        self.camera.cancel_spectral_exposure = pending.clear
        self.start_scan(12, 22, 10, measurement=True, adaptive_exposure=True)
        self.reach(12, 12)
        self.assertEqual(len(pending), 1)
        self.scan.cancel()
        self.assertEqual(pending, [])
        self.assertFalse(self.scan.active)


if __name__ == "__main__":
    unittest.main()
