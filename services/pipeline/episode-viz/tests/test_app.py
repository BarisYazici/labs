"""Tests for the episode-viz FastAPI app."""

from fastapi.testclient import TestClient

from main import app


def test_healthz() -> None:
    """GET /healthz returns 200 with {"status": "ok"}."""
    client = TestClient(app)

    response = client.get("/healthz")

    assert response.status_code == 200
    assert response.json() == {"status": "ok"}
