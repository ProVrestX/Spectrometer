import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from PySide6.QtWidgets import QApplication

from board_serial import BoardSerial
from calibration import CalibrationController
from test_scan import FakeCamera, FakePort


class AutoCalibrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(["test_autocalibration", "-platform", "offscreen"])

    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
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

    def start_scan(self, end=22):
        self.assertTrue(self.scan.start(self.folder, 12, end, 10, autofocus=(20, 240, 100)))
        self.port.feed("All motors stopped.")
        self.snapshot(run=0)
        self.port.feed("Homing prism...", "Prism homing complete.")
        self.snapshot(run=1)
        self.assertEqual(self.port.sent[-1], "HOMEM")
        self.port.feed("Homing matrix...", "Matrix homing complete.")
        self.snapshot(run=1)
        self.port.feed("Prism MS = 0")

    def reach(self, encoder):
        self.assertEqual(self.port.sent[-1], f"SETPE {encoder}")
        self.port.feed(
            f"Set Prism encoder target = {encoder}",
            f"Prism reached target: STEP=101, ENC={encoder}",
        )
        self.scan._on_timer()
        self.port.feed(f"PRISM ENC: {encoder}, STEP: 101, TARGET: 101")

    def focus_and_capture(self, best):
        def score(_image):
            return None if best is None else 5000 / (1 + (self.scan._matrix_position - best) ** 2)

        with patch("calibration.focus_score", side_effect=score):
            for attempt in range(80):
                if self.scan._stage == "moving_matrix":
                    target = int(self.port.sent[-1].split()[-1])
                    self.port.feed(f"Set Matrix(X+Y) target = {target}")
                    self.port.feed(f"Matrix(X+Y) reached target: X={target}, Y={target}")
                    self.scan._on_timer()
                elif self.scan._stage == "focus_frames":
                    self.camera.frame((255, 0, 0))
                elif self.scan._stage == "frames":
                    self.assertIsNotNone(best)
                    self.camera.frame((0, 0, 0))
                    self.camera.frame((1, 42, 255))
                    self.scan._write_task.result(timeout=3)
                    self.scan._on_timer()
                    return
                elif best is None and self.scan._stage in {"move_ack", "run_off"}:
                    return
                else:
                    self.fail(f"Unexpected stage {self.scan._stage} at attempt {attempt}")
        self.fail("Focus search did not finish")

    def test_records_both_axes_and_builds_from_confirmed_csv(self):
        completed = []
        self.scan.calibration_saved.connect(lambda output: completed.append((output, self.scan.active)))
        self.start_scan(end=32)
        self.reach(12)
        self.focus_and_capture(None)
        self.reach(22)
        self.focus_and_capture(70)
        output, = self.folder.iterdir()
        with (output / "focus_samples.csv").open(newline="", encoding="utf-8") as file:
            partial = list(csv.DictReader(file))
        self.assertEqual(len(partial), 1)
        self.assertEqual(partial[0]["scan_position"], "22")
        self.assertEqual(partial[0]["focus_position"], "70")

        self.reach(32)
        self.focus_and_capture(170)
        self.assertEqual(completed, [])
        self.assertEqual(self.port.sent[-1], "RUN 0")
        self.port.feed("Run: 0")
        self.assertEqual(completed, [(output, False)])
        self.assertEqual(self.port.sent.count("HOMEM"), 1)
        model = json.loads((output / "positions.json").read_text(encoding="utf-8"))
        with (output / "focus_samples.csv").open(newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        self.assertEqual([int(row["focus_position"]) for row in rows], [row["matrix_steps"] for row in model["positions"]])
        self.assertEqual(rows[-1]["focus_position"], "170")
        self.assertEqual([row["target_encoder_ticks"] for row in model["positions"]], [22, 32])
        self.assertTrue((output / "32.png").is_file())

    def test_no_lines_in_range_finishes_without_error_or_fit(self):
        completed = []
        logs = []
        self.scan.calibration_saved.connect(completed.append)
        self.scan.log_message.connect(lambda level, message: logs.append((level, message)))
        self.start_scan()
        for encoder in (12, 22):
            self.reach(encoder)
            self.focus_and_capture(None)
        self.assertEqual(self.port.sent[-1], "RUN 0")
        self.port.feed("Run: 0")
        self.assertFalse(self.scan.active)
        self.assertFalse(completed)
        self.assertFalse(any(level == "ERROR" for level, _ in logs))

    def test_stop_during_focus_ignores_later_motor_ack_and_frames(self):
        self.start_scan()
        self.reach(12)
        self.assertEqual(self.scan._stage, "moving_matrix")
        last_target = int(self.port.sent[-1].split()[-1])
        self.scan.cancel()
        self.assertTrue(self.board.send("STOP"))
        self.port.feed(f"Set Matrix(X+Y) target = {last_target}")
        self.port.feed(f"Matrix(X+Y) reached target: X={last_target}, Y={last_target}")
        self.camera.frame((0, 0, 0))
        self.assertEqual(self.port.sent[-1], "STOP")
        output, = self.folder.iterdir()
        self.assertEqual(list(output.iterdir()), [])
