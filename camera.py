"""Работа с камерой через Qt Multimedia: снимки, видеопоток и фиксация баланса белого."""

import sys
import time
from collections.abc import Sequence
from dataclasses import dataclass

from PySide6.QtCore import QObject, QTimer, Signal, Slot
from PySide6.QtGui import QImage
from PySide6.QtMultimedia import (
    QCamera,
    QCameraFormat,
    QImageCapture,
    QMediaCaptureSession,
    QMediaDevices,
    QVideoFrame,
    QVideoFrameFormat,
    QVideoSink,
)

from camera_settings import WHITE_BALANCE_TEMPERATURE, lock_v4l2_white_balance


CAPTURE_TIMEOUT_MS = 8_000
VIDEO_FPS = 30
VIDEO_FRAME_INTERVAL_S = 1.0 / VIDEO_FPS
PREFERRED_PIXEL_FORMAT = QVideoFrameFormat.PixelFormat.Format_YUYV


# --- Выбор формата и устройства ---

def _select_camera_format(formats: Sequence[QCameraFormat]) -> QCameraFormat | None:
    """Выбирает несжатый формат YUYV наибольшего разрешения (без JPEG-артефактов)."""
    yuyv = [fmt for fmt in formats if fmt.pixelFormat() == PREFERRED_PIXEL_FORMAT]
    if not yuyv:
        return None
    return max(
        yuyv,
        key=lambda fmt: (fmt.resolution().width() * fmt.resolution().height(), -fmt.minFrameRate()),
    )


@dataclass(frozen=True)
class CameraDevice:
    """Краткое описание доступной камеры для списка в интерфейсе."""
    id: bytes
    description: str


class CameraController(QObject):
    """Управляет выбранной камерой, одиночной съёмкой, потоком кадров и ручным ББ."""
    devices_changed = Signal(object)
    ready_changed = Signal(bool)
    image_captured = Signal(QImage)
    video_frame_received = Signal(QImage)
    error_occurred = Signal(str)
    white_balance_status_changed = Signal(str)

    def __init__(self, parent: QObject | None = None):
        super().__init__(parent)
        self._media_devices = QMediaDevices(self)
        self._media_devices.videoInputsChanged.connect(self._on_devices_changed)
        self._session = QMediaCaptureSession(self)
        self._video_sink = QVideoSink(self)
        self._video_sink.videoFrameChanged.connect(self._on_video_frame_changed)
        self._camera = None
        self._image_capture = None
        self._device_id = None
        self._pending = False
        self._request_id = None
        self._ready = False
        self._video_enabled = False
        self._last_frame_time = 0.0
        self._capture_timer = QTimer(self)
        self._capture_timer.setSingleShot(True)
        self._capture_timer.timeout.connect(self._on_capture_timeout)

    # --- Управление камерой и съёмкой ---

    def devices(self) -> list[CameraDevice]:
        return [
            CameraDevice(bytes(device.id()), device.description())
            for device in self._media_devices.videoInputs()
        ]

    def select_device(self, device_id: bytes | None) -> None:
        if (
            device_id == self._device_id
            and self._camera is not None
            and self._camera.isActive()
        ):
            return

        interrupted = self._pending
        self.close()
        if interrupted:
            self.error_occurred.emit("Съёмка прервана при смене камеры.")
        if device_id is None:
            return

        device = next(
            (item for item in self._media_devices.videoInputs() if bytes(item.id()) == device_id),
            None,
        )
        if device is None:
            self.error_occurred.emit("Выбранная камера недоступна.")
            return

        camera = QCamera(device, self)
        preferred = _select_camera_format(device.videoFormats())
        if preferred is not None:
            camera.setCameraFormat(preferred)
        self._camera = camera
        self._device_id = device_id
        camera.activeChanged.connect(self._on_camera_active_changed)
        camera.errorOccurred.connect(self._on_camera_error)
        self._session.setCamera(camera)
        self._replace_image_capture()
        camera.start()
        self._update_ready()

    def capture(self) -> bool:
        image_capture = self._image_capture
        if image_capture is None or not self._ready:
            self.error_occurred.emit("Камера ещё не готова к съёмке.")
            return False

        self._pending = True
        self._update_ready()
        request_id = image_capture.capture()
        if request_id < 0:
            if self._pending:
                self._finish_capture()
                self.error_occurred.emit(image_capture.errorString() or "Не удалось сделать фото.")
            return False

        # Бэкенд может вернуть снимок ещё до выхода из capture().
        if self._pending:
            self._request_id = request_id
            self._capture_timer.start(CAPTURE_TIMEOUT_MS)
        return True

    def _disable_video(self) -> None:
        """Отключает приём видеокадров от сессии Qt."""
        self._video_enabled = False
        self._session.setVideoSink(None)

    def set_video_enabled(self, enabled: bool) -> bool:
        """Включает или выключает передачу кадров в `video_frame_received`."""
        if not enabled:
            self._disable_video()
            return False
        if self._camera is None or not self._camera.isActive():
            self._disable_video()
            self.error_occurred.emit("Камера ещё не готова к видео.")
            return False
        self._last_frame_time = 0.0
        self._video_enabled = True
        self._session.setVideoSink(self._video_sink)
        # Повторно фиксируем ББ после подключения sink: драйвер может сбросить настройки при старте потока.
        self.lock_white_balance()
        return True

    def lock_white_balance(self) -> None:
        """Фиксирует ручную цветовую температуру (через V4L2 на Linux, Qt или Windows KS)."""
        camera = self._camera
        if camera is None or not camera.isActive() or self._device_id is None:
            return
        manual = QCamera.WhiteBalanceMode.WhiteBalanceManual
        temperature = WHITE_BALANCE_TEMPERATURE
        try:
            if temperature <= 0:
                raise ValueError("задайте положительную температуру в кельвинах")
            if sys.platform == "linux" and self._device_id.startswith(b"/dev/video"):
                actual = lock_v4l2_white_balance(self._device_id, temperature)
            elif camera.isWhiteBalanceModeSupported(manual):
                if camera.whiteBalanceMode() != manual or camera.colorTemperature() != temperature:
                    camera.setColorTemperature(temperature)
                actual = camera.colorTemperature()
                if camera.whiteBalanceMode() != manual or actual <= 0:
                    raise OSError("Qt не подтвердил ручной режим и температуру")
            elif sys.platform == "win32":
                from camera_white_balance_windows import lock_white_balance

                actual = lock_white_balance(self._device_id, temperature)
            else:
                raise OSError("камера не предоставила управление ручным режимом")
        except (OSError, ValueError) as error:
            status = f"Баланс белого не зафиксирован. {error}"
        else:
            status = f"Баланс белого зафиксирован · {actual} К"
        self.white_balance_status_changed.emit(status)

    def close(self) -> None:
        camera, image_capture = self._camera, self._image_capture
        self._camera = None
        self._image_capture = None
        self._device_id = None
        self._capture_timer.stop()
        self._pending = False
        self._request_id = None
        self._last_frame_time = 0.0
        self._disable_video()
        if camera is not None:
            camera.stop()
            self._session.setImageCapture(None)
            self._session.setCamera(None)
            camera.deleteLater()
        if image_capture is not None:
            image_capture.deleteLater()
        self.white_balance_status_changed.emit("")
        self._update_ready()

    # --- Обработка событий Qt Multimedia ---

    def _replace_image_capture(self) -> None:
        previous = self._image_capture
        image_capture = QImageCapture(self)
        self._image_capture = image_capture
        image_capture.readyForCaptureChanged.connect(self._on_readiness_change)
        image_capture.imageCaptured.connect(self._on_image_captured)
        image_capture.errorOccurred.connect(self._on_capture_error)
        self._session.setImageCapture(image_capture)
        if previous is not None:
            previous.deleteLater()

    @Slot()
    def _on_devices_changed(self) -> None:
        devices = self.devices()
        if self._device_id is not None and all(device.id != self._device_id for device in devices):
            self.close()
            self.error_occurred.emit("Камера отключена.")
        self.devices_changed.emit(devices)

    @Slot(bool)
    def _on_readiness_change(self, _ready: bool) -> None:
        self._update_ready()

    @Slot(bool)
    def _on_camera_active_changed(self, active: bool) -> None:
        if self.sender() is not self._camera:
            return
        if active:
            self.lock_white_balance()
        else:
            self.white_balance_status_changed.emit("")
            if self._video_enabled:
                self._disable_video()
            if self._pending:
                self._abort_capture("Камера остановилась во время съёмки.")
                return
        self._update_ready()

    @Slot(QVideoFrame)
    def _on_video_frame_changed(self, frame: QVideoFrame) -> None:
        if not self._video_enabled or not frame.isValid():
            return
        now = time.monotonic()
        if now - self._last_frame_time < VIDEO_FRAME_INTERVAL_S:
            return
        image = frame.toImage()
        if image.isNull():
            return
        self._last_frame_time = now
        self.video_frame_received.emit(image)

    def _update_ready(self) -> None:
        ready = (
            self._camera is not None
            and self._camera.isActive()
            and self._image_capture is not None
            and self._image_capture.isReadyForCapture()
            and not self._pending
        )
        if ready != self._ready:
            self._ready = ready
            self.ready_changed.emit(ready)

    @Slot(int, QImage)
    def _on_image_captured(self, request_id: int, image: QImage) -> None:
        if not self._is_current_request(request_id):
            return
        self._finish_capture()
        if image.isNull():
            self.error_occurred.emit("Камера вернула пустой кадр.")
        else:
            self.image_captured.emit(image)

    @Slot(int, QImageCapture.Error, str)
    def _on_capture_error(self, request_id: int, _error: QImageCapture.Error, message: str) -> None:
        if self._is_current_request(request_id):
            self._finish_capture()
            self.error_occurred.emit(message or "Не удалось сделать фото.")

    @Slot(QCamera.Error, str)
    def _on_camera_error(self, _error: QCamera.Error, message: str) -> None:
        if self.sender() is self._camera:
            self.close()
            self.error_occurred.emit(message or "Не удалось запустить камеру.")

    def _is_current_request(self, request_id: int) -> bool:
        return (
            self.sender() is self._image_capture
            and self._pending
            and (request_id < 0 or self._request_id is None or request_id == self._request_id)
        )

    def _finish_capture(self) -> None:
        self._capture_timer.stop()
        self._pending = False
        self._request_id = None
        self._update_ready()

    @Slot()
    def _on_capture_timeout(self) -> None:
        if self._pending:
            self._abort_capture(f"Камера не вернула кадр за {CAPTURE_TIMEOUT_MS // 1000} с.")

    def _abort_capture(self, message: str) -> None:
        """Сбрасывает текущую съёмку и пересоздаёт `QImageCapture`, чтобы запоздавший кадр не сбил следующий запрос."""
        self._replace_image_capture()
        self._finish_capture()
        self.error_occurred.emit(message)
