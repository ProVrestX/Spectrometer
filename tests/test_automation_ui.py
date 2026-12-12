import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication

from main_window import MainWindow, WavelengthCalibration


class WavelengthConversionTests(unittest.TestCase):
    def test_inverts_center_wavelength_on_working_branch(self):
        calibration = WavelengthCalibration(1279, 62.265315, 843.4678523, -0.68885538, -0.000024993)
        for ticks in (0, 100, 400, 900):
            with self.subTest(ticks=ticks):
                wavelength = calibration.frame_wavelengths_nm(ticks)[1]
                self.assertEqual(calibration.encoder_for_center(wavelength), ticks)
        with self.assertRaises(ValueError):
            calibration.encoder_for_center(999)


class AutomationUITests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt = QApplication.instance() or QApplication([])

    def setUp(self):
        self.window = MainWindow()
        self.addCleanup(self.window.close)
        self.folder = TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.window._photo_dir = Path(self.folder.name)
        self.window.board._connection = "connected"
        self.window._camera_ready_changed(True)

    def test_calibration_passes_entered_range_and_locks_manual_controls(self):
        window = self.window
        window.calibration_from.setText("120")
        window.calibration_to.setText("100")
        window.calibration_step.setText("7")
        with patch.object(window.camera, "set_video_enabled", return_value=True), patch.object(
            window.board, "send", return_value=True
        ) as send:
            window.calibrate.click()
            self.assertTrue(window.calibration.active)
            self.assertEqual(window.calibration._positions, [120, 113, 106, 100])
            self.assertFalse(window.autofocus.isEnabled())
            self.assertFalse(window.home.isEnabled())
            self.assertTrue(window.stop.isEnabled())
            window.stop.click()
            self.assertFalse(window.calibration.active)
            self.assertEqual([call.args for call in send.call_args_list], [("STOP", None), ("STOP",)])

    def test_auto_calibration_is_ready_with_default_prism_range(self):
        window = self.window
        self.assertEqual((window.calibration_from.text(), window.calibration_to.text()), ("155", "370"))
        self.assertTrue(window.auto_calibrate.isEnabled())

    def test_spectrum_passes_nm_boundaries_and_frame_count(self):
        window = self.window
        wavelength = window._wavelength_calibration.frame_wavelengths_nm
        window.spectrum_from.setText(f"{wavelength(200)[1]:.3f}")
        window.spectrum_to.setText(f"{wavelength(215)[1]:.3f}")
        window.spectrum_step.setText("8")
        window.spectrum_frames.setText("4")
        with patch.object(window.camera, "set_video_enabled", return_value=True), patch.object(
            window.calibration, "start", return_value=False
        ) as start:
            window.measure_spectrum.click()
            start.assert_called_once_with(window._photo_dir, 200, 215, 8, frames_per_position=4, measurement=True)

    def test_autofocus_button_passes_matrix_limits(self):
        window = self.window
        window.focus_from.setText("1500")
        window.focus_to.setText("3000")
        window.focus_step.setText("125")
        with patch.object(window.camera, "set_video_enabled", return_value=True), patch.object(
            window.focus, "start", return_value=False
        ) as start:
            window.autofocus.click()
            start.assert_called_once_with(1500, 3000, 125)

    def test_adaptive_exposure_checkbox_enables_metering_for_autofocus(self):
        window = self.window
        window.focus_from.setText("100")
        window.focus_to.setText("300")
        window.focus_step.setText("100")
        window.adaptive_exposure.setChecked(True)
        self.assertFalse(window.camera_exposure.isEnabled())
        with patch.object(window.camera, "set_video_enabled", return_value=True), patch.object(
            window.focus, "start", return_value=False
        ) as start:
            window.autofocus.click()
            start.assert_called_once_with(100, 300, 100, adaptive_exposure=True)

    def test_auto_calibration_ignores_standalone_focus_fields(self):
        window = self.window
        window.calibration_from.setText("170")
        window.calibration_to.setText("370")
        window.calibration_step.setText("7")
        window.focus_from.clear()
        window.focus_to.setText("3000")
        window.focus_step.setText("125")
        with patch.object(window.camera, "set_video_enabled", return_value=True), patch.object(
            window.calibration, "start", return_value=False
        ) as start:
            window.auto_calibrate.click()
            start.assert_called_once_with(window._photo_dir, 170, 370, 7, autofocus=True)

    def test_auto_calibration_launches_model_fit_on_spectrum_tab(self):
        window = self.window
        result = window._photo_dir / "calibration"
        with patch.object(
            window.spectrum_view, "process_calibration",
            side_effect=lambda _folder: window.spectrum_view.busy_changed.emit(True),
        ) as process:
            window.calibration.calibration_saved.emit(result)
            process.assert_called_once_with(result)
            self.assertIs(window.bottom_tabs.currentWidget(), window.spectrum_view)
