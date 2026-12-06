"""Configuration and on-demand camera scanning for station pickup holds."""

import json
import tempfile
import threading
import time
from pathlib import Path

from .pickup_qr_preview import PickupQrPreview

CAMERA_DEVICE = '/dev/v4l/by-id/usb-LRCP_AR0234_LRCP_AR0234_01.00.00-video-index0'
MISMATCH_DISPLAY_SECONDS = 3.0
MATCH_DISPLAY_SECONDS = 4.0


class PickupQrSettings:
    def __init__(self, path):
        self.path = Path(path)
        self._lock = threading.Lock()
        try:
            data = json.loads(self.path.read_text(encoding='utf-8'))
            self._enabled = not (isinstance(data, dict) and data.get('enabled') is False)
        except FileNotFoundError:
            self._enabled = False
        except (OSError, ValueError):
            self._enabled = True

    def snapshot(self):
        with self._lock:
            return {'enabled': self._enabled}

    def save(self, payload):
        if not isinstance(payload, dict) or type(payload.get('enabled')) is not bool:
            raise ValueError('enabled 必须为 true 或 false')
        enabled = payload['enabled']
        with self._lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = None
            try:
                with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8',
                                                 dir=self.path.parent, delete=False) as stream:
                    temporary = Path(stream.name)
                    json.dump({'enabled': enabled}, stream)
                temporary.replace(self.path)
            except OSError as error:
                raise RuntimeError('保存二维码设置失败') from error
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)
            self._enabled = enabled
        return {'enabled': enabled}


class PickupQrScanner:
    def __init__(self, device=CAMERA_DEVICE, clock=time.monotonic, preview=None):
        self.device = device
        self._clock = clock
        self._preview = preview if preview is not None else PickupQrPreview()
        self._lock = threading.Lock()
        self._target = None
        self._status = None
        self._matched_at = None
        self._mismatch_until = 0.0
        self._match_ready_at = None
        self._stop = None
        self._worker = None

    def update(self, target):
        """Poll from the ROS thread. Only a fresh match to this hold can release it."""
        with self._lock:
            if target != self._target:
                if self._stop is not None:
                    self._stop.set()
                self._target = target
                if target:
                    self._status = {'state': 'scanning', 'expected': target[1]}
                    self._matched_at = None
                    self._mismatch_until = 0.0
                    self._match_ready_at = None
                elif not self._status or self._status['state'] != 'matched':
                    self._status = None
            if target is None or self._status is None:
                return False
            if self._match_ready_at is not None:
                now = self._clock()
                if now >= self._match_ready_at:
                    self._status = {'state': 'matched', 'expected': target[1], 'received': target[1][:120]}
                    self._matched_at = now
                    self._match_ready_at = None
                return False
            if self._matched_at is not None:
                return self._clock() - self._matched_at >= MATCH_DISPLAY_SECONDS
            if self._worker is None or not self._worker.is_alive():
                self._stop = threading.Event()
                self._worker = threading.Thread(target=self._scan, args=(target[1], self._stop),
                                                daemon=True, name='pickup-qr-camera')
                self._worker.start()
            return False

    def snapshot(self, target):
        with self._lock:
            if target is not None and (target != self._target or self._status is None):
                return {'state': 'scanning', 'expected': target[1]}
            if target is None and self._status and self._status['state'] != 'matched':
                return None
            return dict(self._status) if self._status else None

    def clear(self):
        with self._lock:
            if self._stop is not None:
                self._stop.set()
            self._status = None
            self._target = None
            self._matched_at = None
            self._mismatch_until = 0.0
            self._match_ready_at = None
        self._preview.clear()

    def _report(self, stop, expected, state, received=''):
        with self._lock:
            if stop.is_set():
                return
            previous = (self._status or {}).get('state')
            now = self._clock()
            if state == 'mismatch' and previous != 'mismatch':
                self._mismatch_until = now + MISMATCH_DISPLAY_SECONDS
            if state == 'matched' and previous == 'mismatch' and now < self._mismatch_until:
                self._match_ready_at = self._mismatch_until
                return
            self._status = {'state': state, 'expected': expected}
            if received:
                self._status['received'] = received[:120]
            if state == 'matched':
                self._matched_at = now

    def _scan(self, expected, stop):
        try:
            import cv2
        except ImportError:
            self._report(stop, expected, 'camera_error')
            stop.wait(1.0)
            return
        while not stop.is_set():
            camera = None
            try:
                device = str(Path(self.device).resolve(strict=True))
                camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
                if not camera.isOpened():
                    raise OSError('Camera is unavailable')
                camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
                camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
                camera.set(cv2.CAP_PROP_FPS, 30)
                decoder = cv2.QRCodeDetector()
                self._report(stop, expected, 'scanning')
                next_scan = self._clock() + 0.2
                while not stop.is_set():
                    ok, frame = camera.read()
                    if not ok:
                        raise OSError('Unable to read camera frame')
                    now = self._clock()
                    if now < next_scan:
                        continue
                    next_scan = now + 0.25
                    self._preview.publish(frame, cv2)
                    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    try:
                        value, _, _ = decoder.detectAndDecode(gray)
                    except UnicodeDecodeError:
                        self._report(stop, expected, 'mismatch')
                        continue
                    if value == expected:
                        self._report(stop, expected, 'matched', value)
                        return
                    if value:
                        self._report(stop, expected, 'mismatch', value)
            except (OSError, cv2.error):
                self._report(stop, expected, 'camera_error')
            finally:
                if camera is not None:
                    camera.release()
                if stop.is_set():
                    self._preview.clear()
            stop.wait(1.0)
