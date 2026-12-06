import os
import sys
import time
from types import SimpleNamespace

import pytest

from gdut_patrol.pickup_qr import (
    MATCH_DISPLAY_SECONDS, MISMATCH_DISPLAY_SECONDS, PickupQrScanner, PickupQrSettings,
)
from gdut_patrol.pickup_qr_preview import FRAME_MAX_AGE_SECONDS, PickupQrPreview


def test_pickup_qr_settings_survive_restart(tmp_path):
    path = tmp_path / 'pickup-qr.json'
    settings = PickupQrSettings(path)
    assert settings.snapshot() == {'enabled': False}
    with pytest.raises(ValueError):
        settings.save({'enabled': 'false'})
    settings.save({'enabled': True})
    assert PickupQrSettings(path).snapshot() == {'enabled': True}
    settings.save({'enabled': False})
    assert PickupQrSettings(path).snapshot() == {'enabled': False}
    path.write_text('invalid', encoding='utf-8')
    assert PickupQrSettings(path).snapshot() == {'enabled': True}


def test_scanner_reports_mismatch_then_match_and_discards_previous_job(tmp_path, monkeypatch):
    device = tmp_path / 'camera'
    device.touch()
    decoded = ['不匹配']

    class FakeCamera:
        def isOpened(self):
            return True

        def set(self, *args):
            pass

        def read(self):
            time.sleep(0.01)
            return True, object()

        def release(self):
            pass

    fake_cv = SimpleNamespace(
        CAP_V4L2=0, CAP_PROP_FOURCC=1, CAP_PROP_FRAME_WIDTH=2,
        CAP_PROP_FRAME_HEIGHT=3, CAP_PROP_FPS=4, COLOR_BGR2GRAY=5,
        error=type('CameraError', (Exception,), {}),
        VideoCapture=lambda *args: FakeCamera(), VideoWriter_fourcc=lambda *args: 0,
        cvtColor=lambda frame, mode: frame,
        QRCodeDetector=lambda: SimpleNamespace(detectAndDecode=lambda frame: (decoded[0], None, None)),
    )
    monkeypatch.setitem(sys.modules, 'cv2', fake_cv)
    offset = [0]
    scanner = PickupQrScanner(device, clock=lambda: time.monotonic() + offset[0],
                              preview=PickupQrPreview(tmp_path / 'preview'))
    target = ('job-1', '一号位')

    def wait_for(state):
        until = time.monotonic() + 2
        while time.monotonic() < until:
            if scanner.snapshot(target)['state'] == state:
                return
            time.sleep(0.02)
        pytest.fail(f'scanner did not report {state}')

    try:
        assert scanner.update(target) is False
        wait_for('mismatch')
        assert scanner.snapshot(target)['received'] == '不匹配'
        assert scanner.update(target) is False
        decoded[0] = target[1]
        scanner._worker.join(timeout=2)
        assert not scanner._worker.is_alive()
        assert scanner.snapshot(target)['state'] == 'mismatch'
        assert scanner.update(target) is False
        offset[0] += MISMATCH_DISPLAY_SECONDS
        assert scanner.update(target) is False
        assert scanner.snapshot(target)['state'] == 'matched'
        offset[0] += MATCH_DISPLAY_SECONDS - 0.2
        assert scanner.update(target) is False
        offset[0] += 0.3
        assert scanner.update(target) is True
        assert scanner.update(None) is False
        assert scanner.snapshot(None)['state'] == 'matched'
        assert scanner.update(('job-2', target[1])) is False
    finally:
        scanner.clear()
        scanner._worker.join(timeout=2)


def test_preview_shares_frames_only_with_a_current_viewer(tmp_path):
    preview = PickupQrPreview(tmp_path)
    frame = SimpleNamespace(shape=(720, 1280, 3))
    encoded = SimpleNamespace(tobytes=lambda: b'jpeg')
    cv = SimpleNamespace(
        error=type('PreviewError', (Exception,), {}),
        INTER_AREA=0, IMWRITE_JPEG_QUALITY=0,
        resize=lambda source, size, interpolation: source,
        imencode=lambda *args: (True, encoded),
    )
    preview.publish(frame, cv)
    assert preview.read_latest() is None

    (tmp_path / 'viewer-1').touch()
    preview.publish(frame, cv)
    assert preview.read_latest() == b'jpeg'

    stale = time.time() - FRAME_MAX_AGE_SECONDS - 1.0
    os.utime(preview.frame_path, (stale, stale))
    assert preview.read_latest() is None
    preview.clear()
    assert not preview.frame_path.exists()
