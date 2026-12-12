import os
import sys
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtMultimedia import QCamera
from PySide6.QtWidgets import QApplication

import camera_settings
from camera import CameraController
from camera_settings import WHITE_BALANCE_TEMPERATURE


class CameraWhiteBalanceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.controller = CameraController()
        self.camera = Mock(spec=QCamera)
        self.camera.isActive.return_value = True
        self.controller._camera = self.camera
        self.controller._device_id = b"test-camera"
        self.statuses = []
        self.errors = []
        self.controller.white_balance_status_changed.connect(self.statuses.append)
        self.controller.error_occurred.connect(self.errors.append)
        self.addCleanup(self.controller.close)

    def test_activation_sets_fixed_temperature_in_manual_mode(self):
        mode = QCamera.WhiteBalanceMode.WhiteBalanceManual
        self.camera.isWhiteBalanceModeSupported.return_value = True
        self.camera.whiteBalanceMode.return_value = QCamera.WhiteBalanceMode.WhiteBalanceAuto
        self.camera.colorTemperature.return_value = 0

        def set_temperature(value):
            self.camera.whiteBalanceMode.return_value = mode
            self.camera.colorTemperature.return_value = value

        self.camera.setColorTemperature.side_effect = set_temperature
        with patch("camera.sys.platform", "darwin"), patch.object(self.controller, "sender", return_value=self.camera):
            self.controller._on_camera_active_changed(True)

        self.camera.setColorTemperature.assert_called_once_with(WHITE_BALANCE_TEMPERATURE)
        self.assertIn(f"{WHITE_BALANCE_TEMPERATURE} К", self.statuses[-1])
        self.assertEqual(self.errors, [])

    def test_starting_preview_reapplies_white_balance_after_connecting_sink(self):
        with patch.object(self.controller, "_session") as session, patch.object(
            self.controller, "lock_white_balance",
            side_effect=lambda: session.setVideoSink.assert_called_once_with(self.controller._video_sink),
        ) as lock:
            self.assertTrue(self.controller.set_video_enabled(True))
            lock.assert_called_once_with()

    def test_failing_to_set_manual_balance_reports_warning_without_stopping_camera(self):
        self.camera.isWhiteBalanceModeSupported.return_value = True
        self.camera.whiteBalanceMode.return_value = QCamera.WhiteBalanceMode.WhiteBalanceAuto
        self.camera.colorTemperature.return_value = 0
        with patch("camera.sys.platform", "darwin"):
            self.controller.lock_white_balance()

        self.assertIn("не зафиксирован", self.statuses[-1])
        self.assertEqual(self.errors, [])
        self.camera.stop.assert_not_called()

    def test_linux_uses_native_readback_from_selected_video_device(self):
        self.controller._device_id = b"/dev/video7"
        with patch("camera.sys.platform", "linux"), patch("camera.lock_v4l2_white_balance", return_value=3950) as lock:
            self.controller.lock_white_balance()

        lock.assert_called_once_with(b"/dev/video7", WHITE_BALANCE_TEMPERATURE)
        self.camera.setColorTemperature.assert_not_called()
        self.assertIn("3950 К", self.statuses[-1])

    def test_windows_uses_selected_device_when_qt_lacks_manual_mode(self):
        device_id = br"\\?\usb#vid_1d6c&pid_0103#test-camera"
        self.controller._device_id = device_id
        self.camera.isWhiteBalanceModeSupported.return_value = False
        with patch("camera.sys.platform", "win32"), patch(
            "camera_white_balance_windows.lock_white_balance", return_value=4000
        ) as lock:
            self.controller.lock_white_balance()

        lock.assert_called_once_with(device_id, WHITE_BALANCE_TEMPERATURE)
        self.camera.setColorTemperature.assert_not_called()
        self.assertIn("4000 К", self.statuses[-1])


class V4L2WhiteBalanceTest(unittest.TestCase):
    def test_manual_exposure_switches_mode_and_uses_reported_time(self):
        mode = camera_settings._V4L2_CID_EXPOSURE_AUTO
        absolute = camera_settings._V4L2_CID_EXPOSURE_ABSOLUTE
        read = camera_settings._VIDIOC_G_CTRL
        write = camera_settings._VIDIOC_S_CTRL

        def fake_driver(request, control, value=0):
            return {(read, mode): 1, (read, absolute): 195}.get((request, control), value)

        with patch("camera_settings._v4l2_controls") as controls:
            driver = controls.return_value.__enter__.return_value
            driver.side_effect = fake_driver
            self.assertEqual(camera_settings.set_v4l2_exposure(b"/dev/video7", 20.0), 19.5)
            self.assertEqual(
                [entry.args for entry in driver.call_args_list if entry.args[0] == write],
                [(write, mode, 1), (write, absolute, 200)],
            )

    def test_disables_auto_before_setting_temperature_and_reads_back_both(self):
        auto = camera_settings._V4L2_CID_AUTO_WHITE_BALANCE
        kelvin = camera_settings._V4L2_CID_WHITE_BALANCE_TEMPERATURE
        read_control = camera_settings._VIDIOC_G_CTRL
        write_control = camera_settings._VIDIOC_S_CTRL
        nonblock = 0x800

        for accepts_manual in (True, False):
            with self.subTest(accepts_manual=accepts_manual):
                values = {auto: 1, kelvin: 5100}
                calls = []

                def ioctl(fd, request, data, mutate):
                    self.assertEqual(fd, 9)
                    self.assertTrue(mutate)
                    control, value = data
                    calls.append((request, control, value))
                    if request == write_control:
                        if control == auto and accepts_manual:
                            values[auto] = value
                        elif control == kelvin:
                            self.assertEqual(values[auto], 0)
                            values[kelvin] = 3950
                    elif request == read_control:
                        data[1] = values[control]

                with (
                    patch.dict(sys.modules, {"fcntl": Mock(ioctl=ioctl)}),
                    patch.object(os, "O_NONBLOCK", nonblock, create=True),
                    patch("camera_settings.os.open", return_value=9) as open_device,
                    patch("camera_settings.os.close") as close,
                ):
                    if accepts_manual:
                        self.assertEqual(camera_settings.lock_v4l2_white_balance(b"/dev/video7", 4000), 3950)
                        self.assertEqual(calls[-2:], [(read_control, kelvin, 0), (read_control, auto, 0)])
                    else:
                        with self.assertRaisesRegex(OSError, "автоматический режим"):
                            camera_settings.lock_v4l2_white_balance(b"/dev/video7", 4000)
                        self.assertNotIn((write_control, kelvin, 4000), calls)

                open_device.assert_called_once_with(b"/dev/video7", os.O_RDWR | nonblock)
                close.assert_called_once_with(9)
