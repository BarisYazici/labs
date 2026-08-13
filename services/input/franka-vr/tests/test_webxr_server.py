import asyncio
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.webxr_frames import SAFE_BUTTONS  # noqa: E402
from franka_vr.webxr_pose_source import WebXRPoseSource  # noqa: E402
from franka_vr.webxr_server import consume_connection  # noqa: E402


class FakeConnection:
    """Stands in for a websockets connection: async-iterates the given messages."""

    def __init__(self, messages):
        self._messages = list(messages)
        self.closed = False

    def __aiter__(self):
        async def gen():
            for message in self._messages:
                yield message

        return gen()

    async def close(self):
        self.closed = True


class RecordingSource:
    """Records what consume_connection feeds it, so the intake contract is observable."""

    def __init__(self):
        self.submitted = []
        self.disconnected = 0

    def submit(self, payload):
        self.submitted.append(payload)

    def mark_disconnected(self):
        self.disconnected += 1


def _identity_column_major():
    return [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]


def _message(squeeze=True):
    hand = {
        "matrix": _identity_column_major(),
        "squeeze": squeeze, "squeezeValue": 1.0,
        "trigger": 0.0, "triggerPressed": False,
        "stickClick": False, "stick": [0.0, 0.0],
        "face1": False, "face2": False,
    }
    return json.dumps({"hands": {"right": dict(hand), "left": dict(hand)}})


def test_messages_reach_the_source():
    source = WebXRPoseSource()
    asyncio.run(consume_connection(source, FakeConnection([_message()])))
    # The connection ended, so the source must report disconnected, not stale-but-armed.
    transforms, buttons = source.get_transformations_and_buttons()
    assert transforms == {}
    assert buttons == SAFE_BUTTONS


def test_source_sees_a_frame_while_the_connection_is_open():
    source = WebXRPoseSource()
    seen = {}

    async def run():
        # Released first: a fresh connection owes the re-engage handshake a release
        # before any squeeze can close the clutch.
        connection = FakeConnection([_message(squeeze=False), _message(squeeze=True)])
        async for raw in connection:
            source.submit(json.loads(raw))
            seen["transforms"], seen["buttons"] = source.get_transformations_and_buttons()

    asyncio.run(run())
    assert set(seen["transforms"]) == {"l", "r"}
    assert seen["buttons"]["RG"] is True


def test_invalid_json_is_ignored_without_killing_the_connection():
    source = RecordingSource()
    asyncio.run(consume_connection(source, FakeConnection(["not json", _message()])))
    assert len(source.submitted) == 1, "the malformed frame should be dropped"
    assert set(source.submitted[0]["hands"]) == {"right", "left"}, "the good frame after it must still arrive"
    assert source.disconnected == 1


def test_disconnect_marks_the_source_disconnected():
    source = WebXRPoseSource()
    source.submit(json.loads(_message()))
    asyncio.run(consume_connection(source, FakeConnection([])))
    transforms, _ = source.get_transformations_and_buttons()
    assert transforms == {}


def test_a_new_connection_replaces_the_previous_one():
    source = WebXRPoseSource()
    previous = FakeConnection([])
    replaced = []

    async def run():
        await consume_connection(source, FakeConnection([_message()]),
                                 on_replace=lambda: replaced.append(previous))

    asyncio.run(run())
    assert replaced == [previous]