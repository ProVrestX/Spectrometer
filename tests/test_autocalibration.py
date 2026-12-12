import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from PySide6.QtCore import Qt
from PySide6.QtGui import QImage, QPainter
from PySide6.QtWidgets import QApplication

from board_serial import BoardSerial
from calibration import CalibrationController
from spectral_pipeline.focus import fit_focus, focus_position
from spectral_pipeline.frames import scan_sources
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
        self.assertTrue(self.scan.start(self.folder, 12, end, 10, autofocus=True))
        self.port.feed("All motors stopped.")
        self.snapshot(run=0)
        self.port.feed("Homing prism...", "Prism homing complete.")
        self.snapshot(run=1)
        self.assertEqual(self.port.sent[-1], "HOMEM")
        self.port.feed("Homing matrix...", "Matrix homing complete.")
        self.snapshot(run=1)
        self.port.feed("Prism MS = 0")
        self.assertEqual(self.port.sent[-1], "SETM 7400")
        self.settle_matrix()

    def settle_matrix(self):
        target = int(self.port.sent[-1].split()[-1])
        self.port.feed(f"Set Matrix(X+Y) target = {target}")
        self.port.feed(f"Matrix(X+Y) reached target: X={target}, Y={target}")
        self.scan._on_timer()

    def reach(self, encoder):
        self.assertEqual(self.port.sent[-1], f"SETPE {encoder}")
        self.port.feed(
            f"Set Prism encoder target = {encoder}",
            f"Prism reached target: STEP=101, ENC={encoder}",
        )
        self.scan._on_timer()
        self.port.feed(f"PRISM ENC: {encoder}, STEP: 101, TARGET: 101")

    def line_frame(self, visible):
        image = QImage(160, 90, QImage.Format.Format_RGB888)
        image.fill(Qt.GlobalColor.black)
        if visible:
            with QPainter(image) as painter:
                painter.fillRect(60, 10, 4, 70, Qt.GlobalColor.red)
        self.camera.video_frame_received.emit(image)

    def manifest(self):
        output, = self.folder.iterdir()
        return output / "positions.json"

    def focus_and_capture(self, start_focus, best, *, visible=True, expect_focus=None):
        if expect_focus is None:
            expect_focus = visible
        sampled = []

        def score(_image):
            sampled.append(self.scan._matrix_position)
            return 0.0 if best is None else 5000 / (1 + (self.scan._matrix_position - best) ** 2)

        self.assertEqual(self.scan._matrix_position, start_focus)
        sent = len(self.port.sent)
        with patch("calibration.focus_score", side_effect=score):
            for attempt in range(200):
                if self.scan._stage == "moving_matrix":
                    self.settle_matrix()
                elif self.scan._stage in {"detect_line", "focus_frames"}:
                    self.line_frame(visible)
                elif self.scan._stage in {"writing", "writing_focus"}:
                    self.scan._write_task.result(timeout=3)
                    if self.scan._stage == "writing" and visible:
                        record = json.loads(self.manifest().read_text(encoding="utf-8"))["positions"][-1]
                        self.assertTrue((self.manifest().parent / record["file"]).is_file())
                        self.assertIsNone(record["matrix_steps"])
                        self.assertEqual(sampled, [])
                    self.scan._on_timer()
                elif self.scan._stage in {"move_ack", "run_off"}:
                    upper = min(7400, start_focus + 1500)
                    self.assertEqual(self.scan._matrix_position, best if best is not None else start_focus)
                    moves = [int(cmd.split()[1]) for cmd in self.port.sent[sent:] if cmd.startswith("SETM ")]
                    self.assertTrue(all(target <= upper for target in moves))
                    self.assertNotIn(0, moves)
                    if expect_focus:
                        self.assertEqual(sampled[0], upper)
                        if best is None:
                            expected = [upper, upper - 500, upper - 1000, start_focus] if upper > start_focus else [
                                start_focus - 500, start_focus - 1000, start_focus,
                            ]
                            self.assertEqual(moves, expected)
                    else:
                        self.assertEqual(sampled, [])
                        self.assertEqual(moves, [])
                    return
                else:
                    self.fail(f"Unexpected stage {self.scan._stage} at attempt {attempt}")
        self.fail("Focus search did not finish")

    def test_carries_last_focus_forward_and_builds_from_positions_manifest(self):
        completed = []
        self.scan.calibration_saved.connect(lambda output: completed.append((output, self.scan.active)))
        self.start_scan(end=42)
        self.reach(12)
        self.focus_and_capture(7400, 6200)
        self.reach(22)
        self.focus_and_capture(6200, None, visible=False)
        self.reach(32)
        self.focus_and_capture(6200, None, expect_focus=False)
        self.reach(42)
        self.focus_and_capture(6200, 5400)
        manifest = self.manifest()
        self.assertEqual(completed, [])
        self.assertEqual(self.port.sent[-1], "RUN 0")
        self.port.feed("Run: 0")
        self.assertEqual(completed, [(manifest.parent, False)])
        self.assertEqual(self.port.sent.count("HOMEM"), 1)
        self.assertEqual(self.port.sent.count("SETM 7400"), 2)
        rows = json.loads(manifest.read_text(encoding="utf-8"))["positions"]
        self.assertEqual([row["target_encoder_ticks"] for row in rows], [12, 22, 32, 42])
        self.assertEqual([row["matrix_steps"] for row in rows], [6200, None, None, 5400])
        self.assertEqual([row["file"] for row in rows], ["12.png", None, "32.png", "42.png"])
        self.assertFalse((manifest.parent / "focus_samples.csv").exists())
        focus = fit_focus(manifest)
        self.assertEqual(focus["type"], "polynomial")
        self.assertAlmostEqual(focus_position(12, {"focus": focus}), 6200.0)
        self.assertAlmostEqual(focus_position(27, {"focus": focus}), 5800.0)
        self.assertAlmostEqual(focus_position(42, {"focus": focus}), 5400.0)
        with scan_sources(manifest.parent) as (frames, _):
            self.assertEqual(list(frames), [12, 32, 42])

    def test_no_lines_in_range_finishes_without_error_or_fit(self):
        completed = []
        logs = []
        self.scan.calibration_saved.connect(completed.append)
        self.scan.log_message.connect(lambda level, message: logs.append((level, message)))
        self.start_scan()
        for encoder in (12, 22):
            self.reach(encoder)
            self.focus_and_capture(7400, None, visible=False)
        self.assertEqual(self.port.sent[-1], "RUN 0")
        self.port.feed("Run: 0")
        self.assertFalse(self.scan.active)
        self.assertFalse(completed)
        self.assertFalse(any(level == "ERROR" for level, _ in logs))
        self.assertIsNone(fit_focus(self.manifest()))

    def test_stop_during_focus_ignores_later_motor_ack_and_frames(self):
        self.start_scan()
        self.reach(12)
        for _ in range(4):
            self.line_frame(True)
        self.scan._write_task.result(timeout=3)
        self.scan._on_timer()
        with patch("calibration.focus_score", return_value=1):
            for _ in range(4):
                self.line_frame(True)
        self.assertEqual(self.scan._stage, "moving_matrix")
        last_target = int(self.port.sent[-1].split()[-1])
        self.assertEqual(last_target, 6900)
        self.scan.cancel()
        self.assertTrue(self.board.send("STOP"))
        self.port.feed(f"Set Matrix(X+Y) target = {last_target}")
        self.port.feed(f"Matrix(X+Y) reached target: X={last_target}, Y={last_target}")
        self.camera.frame((0, 0, 0))
        self.assertEqual(self.port.sent[-1], "STOP")
        self.assertEqual({file.name for file in self.manifest().parent.iterdir()}, {"12.png", "positions.json"})
