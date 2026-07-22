from concurrent.futures import ThreadPoolExecutor

from fastapi import FastAPI
from fastapi.testclient import TestClient

from dependencies import get_ui_event_service
from handlers.vr_ui_events import router
from services.vr_ui_events import UiEventService


def _client(event_service: UiEventService) -> TestClient:
    app = FastAPI()
    app.include_router(router)
    app.dependency_overrides[get_ui_event_service] = lambda: event_service
    return TestClient(app)


def test_invalid_events_are_ignored_without_consuming_sequence() -> None:
    service = UiEventService()

    assert service.ingest("unexpected") is None
    assert service.ingest("left").sequence == 1
    assert [event.model_dump() for event in service.events_after(0)] == [{"sequence": 1, "event": "left"}]


def test_backlog_is_bounded_and_returns_events_newer_than_after() -> None:
    service = UiEventService(backlog_size=2)
    for event in ("left", "right", "up"):
        service.ingest(event)

    assert [event.model_dump() for event in service.events_after(0)] == [
        {"sequence": 2, "event": "right"},
        {"sequence": 3, "event": "up"},
    ]
    assert [event.model_dump() for event in service.events_after(2)] == [{"sequence": 3, "event": "up"}]


def test_concurrent_ingestion_assigns_unique_monotonic_sequences() -> None:
    service = UiEventService(backlog_size=64)
    with ThreadPoolExecutor(max_workers=8) as executor:
        events = list(executor.map(service.ingest, ["activate"] * 64))

    assert sorted(event.sequence for event in events if event is not None) == list(range(1, 65))


def test_long_poll_wakes_when_a_new_event_arrives() -> None:
    service = UiEventService()
    with ThreadPoolExecutor(max_workers=1) as executor:
        waiting = executor.submit(service.wait_for_events, 0, 1.0)
        service.ingest("right")

    assert [event.model_dump() for event in waiting.result()] == [{"sequence": 1, "event": "right"}]


def test_ui_events_api_filters_and_validates_after() -> None:
    service = UiEventService()
    service.ingest("left")
    service.ingest("activate")

    with _client(service) as client:
        response = client.get("/api/v1/vr/ui-events?after=1")
        assert response.status_code == 200
        assert response.json() == {"events": [{"sequence": 2, "event": "activate"}]}

        assert client.get("/api/v1/vr/ui-events?after=-1").status_code == 422
        assert client.get("/api/v1/vr/ui-events?after=abc").status_code == 422
