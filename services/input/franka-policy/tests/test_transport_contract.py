"""Contract tests for the franka-policy transport layer (design doc s5.3 / s5.4 / s9).

Covered:
  * msgpack-numpy round-trip of an Observation (state + 3 jpeg blobs + task):
    dtype / shape / raw bytes preserved.
  * round-trip of a contract-native float32 action array.
  * FakeTransport satisfies the TransportClient ABC.
  * OPTIONAL: a localhost echo server proves WebsocketMsgpackClient speaks the
    wire format, using the SAME codec the server imports (guarded by
    importorskip("websockets")).
"""

from __future__ import annotations

import abc
import sys
from pathlib import Path

import pytest

# Make the src-layout package importable without an install step.
_SRC = Path(__file__).resolve().parents[1] / "src"
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

# msgpack + numpy are required for the codec; prefer no-skip but guard cleanly.
np = pytest.importorskip("numpy")
pytest.importorskip("msgpack")

from franka_policy.transport import (  # noqa: E402
    FakeTransport,
    Observation,
    ServerMetadata,
    TransportClient,
    WebsocketMsgpackClient,
    pack_array,
    pack_request,
    packb,
    unpack_array,
    unpack_response,
    unpack_response_with_latency,
    unpackb,
)


# --------------------------------------------------------------------------- #
# msgpack-numpy round-trip                                                     #
# --------------------------------------------------------------------------- #


def test_ndarray_roundtrip_preserves_dtype_shape_bytes():
    arr = np.arange(7, dtype=np.float32) * 1.5
    out = unpackb(packb(arr))
    assert isinstance(out, np.ndarray)
    assert out.dtype == np.float32
    assert out.shape == (7,)
    assert out.tobytes() == arr.tobytes()
    np.testing.assert_array_equal(out, arr)


def test_action_chunk_roundtrip():
    actions = np.random.default_rng(0).standard_normal((5, 10)).astype(np.float32)
    out = unpackb(packb(actions))
    assert out.dtype == np.float32
    assert out.shape == (5, 10)
    assert out.tobytes() == actions.tobytes()


def test_observation_roundtrip_state_jpegs_task():
    state = np.arange(10, dtype=np.float32) / 10.0
    jpegs = {
        "wrist": b"\xff\xd8wrist-jpeg\x00\xff\xd9",
        "exterior_1": bytes(range(256)),
        "exterior_2": b"",
    }
    obs = Observation(state=state, jpegs=jpegs, task="pick up the object")

    frame = pack_request(obs)
    decoded = unpackb(frame)

    assert decoded["kind"] == "predict"
    assert decoded["task"] == "pick up the object"

    rt_state = decoded["state"]
    assert rt_state.dtype == np.float32
    assert rt_state.shape == (10,)
    assert rt_state.tobytes() == state.tobytes()

    assert set(decoded["images"]) == {"wrist", "exterior_1", "exterior_2"}
    for key, blob in jpegs.items():
        got = decoded["images"][key]
        assert isinstance(got, bytes)
        assert got == blob  # exact bytes preserved


def test_unpack_response_is_dimension_agnostic_and_normalizes_float32():
    actions = np.zeros((3, 13), dtype=np.float64)  # arbitrary width on purpose
    frame = packb({"actions": actions, "predict_ms": 12.5})
    out = unpack_response(frame)
    assert out.dtype == np.float32
    assert out.shape == (3, 13)


def test_unpack_response_preserves_1d_for_node_boundary_validation():
    frame = packb({"actions": np.zeros(10, dtype=np.float32)})
    out = unpack_response(frame)
    assert out.shape == (10,)


def test_unpack_response_raises_on_string_error():
    with pytest.raises(RuntimeError):
        unpack_response(packb("boom: checkpoint not loaded"))


def test_unpack_response_raises_structured_server_error():
    with pytest.raises(RuntimeError, match="predict failed"):
        unpack_response(
            packb({"ok": False, "error": "predict failed: malformed request"})
        )


# ---------------------------------------------- predict_ms plumbing (Change 2a)
def test_unpack_response_with_latency_returns_actions_and_predict_ms():
    actions = np.zeros((3, 10), dtype=np.float32)
    frame = packb({"actions": actions, "predict_ms": 12.5})
    out, predict_ms = unpack_response_with_latency(frame)
    assert out.dtype == np.float32
    assert out.shape == (3, 10)
    assert predict_ms == pytest.approx(12.5)


def test_unpack_response_with_latency_predict_ms_none_when_absent():
    frame = packb({"actions": np.zeros((1, 10), dtype=np.float32)})
    out, predict_ms = unpack_response_with_latency(frame)
    assert out.shape == (1, 10)
    assert predict_ms is None


def test_unpack_response_still_returns_bare_ndarray():
    # unpack_response's return type/API stays frozen for existing callers even
    # though it now shares the decode path with unpack_response_with_latency.
    frame = packb({"actions": np.zeros((2, 10), dtype=np.float32), "predict_ms": 3.0})
    out = unpack_response(frame)
    assert isinstance(out, np.ndarray)
    assert out.shape == (2, 10)


def test_pack_array_rejects_unsupported_dtype():
    with pytest.raises(ValueError):
        pack_array(np.zeros(3, dtype=np.complex64))


def test_pack_unpack_array_hooks_are_inverse():
    arr = np.array([[1, 2, 3]], dtype=np.int16)
    enc = pack_array(arr)
    assert enc[b"__ndarray__"] is True
    back = unpack_array(enc)
    np.testing.assert_array_equal(back, arr)
    assert back.dtype == np.int16


# --------------------------------------------------------------------------- #
# FakeTransport satisfies the ABC                                             #
# --------------------------------------------------------------------------- #


def test_fake_transport_is_transport_client():
    fake = FakeTransport(contract_name="droid_ft5")
    assert isinstance(fake, TransportClient)
    # Concrete: no abstract methods left unimplemented.
    assert getattr(FakeTransport, "__abstractmethods__", frozenset()) == frozenset()


def test_transport_client_is_abstract():
    assert issubclass(TransportClient, abc.ABC)
    with pytest.raises(TypeError):
        TransportClient()  # cannot instantiate the ABC


def test_fake_predict_echoes_state():
    state = np.arange(10, dtype=np.float32)
    fake = FakeTransport(contract_name="droid_ft5")
    obs = Observation(state=state, jpegs={}, task="")
    out = fake.predict(obs)
    assert out.dtype == np.float32
    assert out.shape == (1, 10)
    np.testing.assert_array_equal(out[0], state)
    assert fake.predict_calls == [obs]


def test_fake_canned_action():
    canned = np.ones((4, 10), dtype=np.float32)
    fake = FakeTransport(canned=canned, contract_name="droid_ft5")
    out = fake.predict(Observation(state=np.zeros(10, dtype=np.float32)))
    assert out.shape == (4, 10)
    np.testing.assert_array_equal(out, canned)


def test_fake_records_lifecycle_calls():
    fake = FakeTransport(contract_name="droid_ft5")
    fake.reset()
    fake.close()
    assert fake.reset_calls == 1
    assert fake.close_calls == 1


def test_fake_metadata_is_constructor_configured_and_deterministic():
    expected = ServerMetadata(
        protocol_version=1,
        contract_name="fr3_station_rot6d10",
        state_dim=10,
        action_dim=10,
        checkpoint_identity="fixture://station",
    )
    fake = FakeTransport(metadata_value=expected)
    assert fake.metadata() == expected
    assert fake.metadata_calls == 1


def test_all_concrete_transports_implement_metadata():
    assert getattr(FakeTransport, "__abstractmethods__", frozenset()) == frozenset()
    assert (
        getattr(WebsocketMsgpackClient, "__abstractmethods__", frozenset())
        == frozenset()
    )


@pytest.mark.parametrize(
    "override",
    [
        {"protocol_version": 2},
        {"protocol_version": True},
        {"contract_name": 123},
        {"state_dim": "10"},
        {"state_dim": True},
        {"action_dim": 0},
        {"checkpoint_identity": ""},
        {"checkpoint_identity": None},
    ],
)
def test_websocket_metadata_rejects_malformed_fields(monkeypatch, override):
    payload = {
        "protocol_version": 1,
        "contract_name": "droid_ft5",
        "state_dim": 10,
        "action_dim": 10,
        "checkpoint_identity": "fixture://checkpoint",
    }
    payload.update(override)
    client = WebsocketMsgpackClient("ws://unused")
    monkeypatch.setattr(client, "_roundtrip", lambda _frame: packb(payload))
    with pytest.raises(ValueError):
        client.metadata()


# --------------------------------------------------------------------------- #
# OPTIONAL: localhost websocket echo server proves wire compatibility          #
# --------------------------------------------------------------------------- #


def test_websocket_client_speaks_wire_format():
    websockets = pytest.importorskip("websockets")
    from websockets.sync.server import serve

    import threading

    # A trivial server using the SAME codec (as the GPU server would).
    def handler(conn):
        for raw in conn:
            req = unpackb(raw)
            kind = req.get("kind")
            if kind == "predict":
                # Echo state back as a two-row chunk to prove ndarray round-trips.
                state = np.asarray(req["state"], dtype=np.float32).reshape(1, 10)
                actions = np.repeat(state, 2, axis=0)
                conn.send(packb({"actions": actions, "predict_ms": 1.0}))
            elif kind == "reset":
                conn.send(packb({"ok": True}))
            elif kind == "metadata":
                conn.send(packb({
                    "protocol_version": 1,
                    "contract_name": "droid_ft5",
                    "state_dim": 10,
                    "action_dim": 10,
                    "checkpoint_identity": "test://checkpoint",
                }))
            else:
                conn.send(packb("unknown kind"))

    server = serve(handler, "127.0.0.1", 0)
    host, port = server.socket.getsockname()[:2]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        client = WebsocketMsgpackClient(f"ws://{host}:{port}", timeout_s=5.0)
        assert client.metadata() == ServerMetadata(
            protocol_version=1,
            contract_name="droid_ft5",
            state_dim=10,
            action_dim=10,
            checkpoint_identity="test://checkpoint",
        )
        client.reset()

        state = np.arange(10, dtype=np.float32) / 10.0
        obs = Observation(
            state=state,
            jpegs={"wrist": b"j1", "exterior_1": b"j2", "exterior_2": b"j3"},
            task="t",
        )
        assert client.last_predict_ms is None  # nothing predicted yet
        actions = client.predict(obs)
        assert actions.dtype == np.float32
        assert actions.shape == (2, 10)
        np.testing.assert_allclose(actions[0], state, rtol=0, atol=1e-6)
        np.testing.assert_allclose(actions[1], state, rtol=0, atol=1e-6)
        # predict() stashes the server-reported predict_ms (Change 2a design: an
        # optional attribute, not part of the TransportClient ABC's return type).
        assert client.last_predict_ms == pytest.approx(1.0)
        client.close()
    finally:
        server.shutdown()
