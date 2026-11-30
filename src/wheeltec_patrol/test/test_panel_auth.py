from wheeltec_patrol.panel_auth import PanelAuth


def test_default_password_and_login(tmp_path):
    auth = PanelAuth(tmp_path / "panel.json")
    token = auth.login("92956611")
    assert token
    assert auth.valid(token)
    assert auth.login("wrong") is None
    assert not auth.valid("bogus")


def test_change_password(tmp_path):
    auth = PanelAuth(tmp_path / "panel.json")
    auth.set_password("newpass1")
    assert auth.login("newpass1")
    assert auth.login("92956611") is None


def test_rejects_short_password(tmp_path):
    import pytest
    auth = PanelAuth(tmp_path / "panel.json")
    with pytest.raises(ValueError):
        auth.set_password("123")