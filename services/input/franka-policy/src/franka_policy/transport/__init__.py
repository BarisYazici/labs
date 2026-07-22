"""Transport layer for franka-policy remote ACT inference.

Public surface:
    Observation            -- frozen obs dataclass sent over the wire (s5.3)
    TransportClient        -- the swap-seam ABC (s5.3)
    WebsocketMsgpackClient -- websocket+msgpack adapter A (s5.4)
    FakeTransport          -- in-process stub for node tests / CI

The msgpack-numpy codec (pack_array/unpack_array, pack_request/unpack_response,
packb/unpackb/Packer/Unpacker) lives in ``base`` so the labs client and the GPU
server import the SAME wire codec from a single source of truth.
"""

from .base import (
    Observation,
    Packer,
    ServerMetadata,
    TransportClient,
    Unpacker,
    pack_array,
    pack_request,
    packb,
    unpack_array,
    unpack_response,
    unpack_response_with_latency,
    unpackb,
)
from .fake import FakeTransport
from .websocket_msgpack import WebsocketMsgpackClient

__all__ = [
    "Observation",
    "ServerMetadata",
    "TransportClient",
    "WebsocketMsgpackClient",
    "FakeTransport",
    # codec
    "pack_array",
    "unpack_array",
    "pack_request",
    "unpack_response",
    "unpack_response_with_latency",
    "packb",
    "unpackb",
    "Packer",
    "Unpacker",
]
