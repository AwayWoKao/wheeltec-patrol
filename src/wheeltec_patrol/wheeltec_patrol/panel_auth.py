"""触屏面板密码与会话（PBKDF2 哈希，默认密码 92956611）。"""
import hashlib
import json
import secrets
import time
from pathlib import Path

DEFAULT_PASSWORD = "92956611"
SESSION_SECONDS = 12 * 3600


class PanelAuth:
    def __init__(self, path=None):
        self.path = Path(path or Path.home() / ".config/wheeltec_patrol_panel.json")
        self._sessions = {}
        if not self.path.exists():
            self.set_password(DEFAULT_PASSWORD)

    def _write(self, password):
        salt = secrets.token_hex(16)
        digest = hashlib.pbkdf2_hmac(
            "sha256", password.encode("utf-8"), salt.encode("utf-8"), 200000).hex()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix(".json.tmp")
        temporary.write_text(json.dumps({"salt": salt, "digest": digest,
                                         "updated_at": time.time()}),
                             encoding="utf-8")
        temporary.chmod(0o600)
        temporary.replace(self.path)

    def set_password(self, password):
        password = str(password or "")
        if len(password) < 6:
            raise ValueError("面板密码至少 6 位")
        self._write(password)

    def check(self, password):
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return False
        digest = hashlib.pbkdf2_hmac(
            "sha256", str(password).encode("utf-8"),
            str(data.get("salt") or "").encode("utf-8"), 200000).hex()
        return secrets.compare_digest(digest, str(data.get("digest") or ""))

    def login(self, password):
        if not self.check(password):
            return None
        token = secrets.token_urlsafe(24)
        self._sessions[token] = time.time() + SESSION_SECONDS
        return token

    def valid(self, token):
        expiry = self._sessions.get(token)
        if expiry is None:
            return False
        if expiry < time.time():
            self._sessions.pop(token, None)
            return False
        return True