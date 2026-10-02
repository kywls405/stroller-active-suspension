from app.config import settings


def test_default_frontend_origins_cover_dev_ports() -> None:
    assert "http://localhost:3000" in settings.frontend_origins
    assert "http://localhost:3001" in settings.frontend_origins
    assert "http://127.0.0.1:3000" in settings.frontend_origins
    assert "http://127.0.0.1:3001" in settings.frontend_origins
