"""A local preview of frames already captured by the QR scanner."""

import argparse
import os
import tempfile
import time
from pathlib import Path


VIEWER_LEASE_SECONDS = 3.0
FRAME_MAX_AGE_SECONDS = 1.25


class PickupQrPreview:
    def __init__(self, directory=None):
        if directory is None:
            fallback = f'/run/user/{os.getuid()}' if os.name == 'posix' else tempfile.gettempdir()
            directory = Path(os.environ.get('XDG_RUNTIME_DIR') or fallback) / 'gdut-pickup-qr'
        self.directory = Path(directory)
        self.frame_path = self.directory / 'frame.jpg'

    def publish(self, frame, cv2):
        try:
            for lease in self.directory.glob('viewer-*'):
                try:
                    if 0 <= time.time() - lease.stat().st_mtime < VIEWER_LEASE_SECONDS:
                        break
                except FileNotFoundError:
                    continue
            else:
                return
            height, width = frame.shape[:2]
            small = cv2.resize(frame, (640, max(1, height * 640 // width)),
                               interpolation=cv2.INTER_AREA)
            ok, encoded = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                temporary = self.frame_path.with_suffix('.tmp')
                temporary.write_bytes(encoded.tobytes())
                temporary.replace(self.frame_path)
        except (OSError, cv2.error):
            # Preview is optional. A viewer or filesystem failure must not interrupt scanning.
            pass

    def clear(self):
        try:
            self.frame_path.unlink(missing_ok=True)
        except OSError:
            pass

    def read_latest(self):
        try:
            with self.frame_path.open('rb') as image:
                age = time.time() - os.fstat(image.fileno()).st_mtime
                if 0 <= age < FRAME_MAX_AGE_SECONDS:
                    return image.read()
        except OSError:
            pass
        return None


def main():
    parser = argparse.ArgumentParser(description='Preview the camera while a QR scan is active.')
    parser.parse_args()
    if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
        parser.exit(1, '找不到图形显示。请在 MobaXterm 启用 X11 转发后重新连接。\n')

    import cv2
    import numpy as np

    preview = PickupQrPreview()
    preview.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    lease = preview.directory / f'viewer-{os.getpid()}'
    title = 'Pickup QR camera'
    waiting = np.zeros((360, 640, 3), dtype=np.uint8)
    cv2.putText(waiting, 'Waiting for a QR scan...', (100, 180),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (230, 230, 230), 2)
    print('已打开扫码预览。等待小车到站扫码，按 q 或 Ctrl+C 退出。', flush=True)
    try:
        while True:
            lease.touch(mode=0o600)
            data = preview.read_latest()
            frame = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR) if data else None
            cv2.imshow(title, waiting if frame is None else frame)
            if (cv2.waitKey(150) & 0xFF) == ord('q'):
                break
            if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        lease.unlink(missing_ok=True)
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
