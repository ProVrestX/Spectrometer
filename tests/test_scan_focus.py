import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from PySide6.QtWidgets import QApplication

from board_serial import BoardSerial
from calibration import CalibrationController
from test_scan import FakeCamera, FakePort


class ScanFocusTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(["test_scan_focus", "-platform", "offscreen"])

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)
        self.port = FakePort()
        self.board = BoardSerial(serial_port=self.port)
        self.camera = FakeCamera()
        self.scan = CalibrationController(self.board, self.camera)
        self.addCleanup(self.scan.close)
        self.assertTrue(self.board.connect_port("COM1"))
        self.port.feed("Lab_ust_Spectrometer interface v. 1.0 (C) 2026", "Motors initialized.")
        self.snapshot(run=0)

    def snapshot(self, run):
        self.port.feed(
            "PRISM ENC: 0, STEP: 0, TARGET: 0",
            "P=0 (ENC=0, spd=1000.0), X=0 (spd=500.0), Y=0 (spd=500.0), "
            f"RUN={run}, SW_MIN=1, SW_MAX=1, SW_MAT=1",
        )

    def reach(self, target, actual):
        self.assertEqual(self.port.sent[-1], f"SETPE {target}")
        self.port.feed(
            f"Set Prism encoder target = {target}",
            f"Prism reached target: STEP=101, ENC={actual}",
        )
        self.scan._on_timer()
        self.port.feed(f"PRISM ENC: {actual}, STEP: 101, TARGET: 101")

    def capture(self):
        self.camera.frame((0, 0, 0))
        self.camera.frame((1, 42, 255))
        self.scan._write_task.result(timeout=3)
        self.scan._on_timer()

    def test_rejects_outside_focus_before_moving_or_creating_output(self):
        initial = self.port.sent.copy()
        self.assertFalse(self.scan.start(
            self.directory, 12, 6, 4, measurement=True,
            focus_target=lambda encoder: 7401 if encoder == 8 else 300,
        ))
        self.assertEqual(self.port.sent, initial)
        self.assertEqual(list(self.directory.iterdir()), [])

    def test_focus_tracks_actual_encoder_and_reports_completed_run(self):
        finished = []
        self.scan.spectrum_saved.connect(lambda path: finished.append((path, self.scan.active)))
        self.assertTrue(self.scan.start(
            self.directory, 12, 6, 4, measurement=True,
            focus_target=lambda encoder: 100 if encoder == 12 else (200 if encoder == 8 else 150),
        ))
        self.port.feed("All motors stopped.")
        self.snapshot(run=0)
        self.port.feed("Homing prism...", "Prism homing complete.")
        self.snapshot(run=1)
        self.assertEqual(self.port.sent[-1], "HOMEM")
        self.port.feed("Homing matrix...", "Matrix homing complete.")
        self.snapshot(run=1)
        self.port.feed("Prism MS = 0")

        self.reach(12, 12)
        self.assertEqual(self.port.sent[-1], "SETM 100")
        self.port.feed("Matrix(X+Y) reached target: X=100, Y=100")
        self.camera.frame((0, 0, 0))
        self.assertIsNone(self.scan._write_task)
        self.port.feed("Set Matrix(X+Y) target = 100")
        self.scan._on_timer()
        self.capture()

        self.reach(8, 7)
        self.assertEqual(self.port.sent[-1], "SETM 150")
        self.port.feed("Set Matrix(X+Y) target = 150")
        self.port.feed("Matrix(X+Y) reached target: X=150, Y=150")
        self.scan._on_timer()
        self.capture()

        self.reach(6, 6)
        self.assertEqual(self.port.sent[-1], "POS?")
        self.capture()
        self.assertEqual(finished, [])
        self.assertEqual(self.port.sent[-1], "RUN 0")
        self.port.feed("Run: 0")
        output, = self.directory.iterdir()
        self.assertEqual(finished, [(output, False)])
        self.assertEqual(self.port.sent.count("HOMEM"), 1)
        self.assertEqual(self.port.sent.count("SETM 150"), 1)
        manifest = json.loads((output / "positions.json").read_text(encoding="utf-8"))
        self.assertEqual([row["matrix_steps"] for row in manifest["positions"]], [100, 150, 150])
