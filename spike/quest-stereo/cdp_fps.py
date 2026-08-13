"""THROWAWAY SPIKE helper. Samples the immersive render rate and stream rate over time."""

from __future__ import annotations

import asyncio
import json
import urllib.request

import websockets

_next_id = [200]


def page_socket() -> str:
    with urllib.request.urlopen("http://localhost:9222/json/list", timeout=5) as resp:  # noqa: S310
        for target in json.load(resp):
            if target.get("url", "").startswith("http://localhost:4100"):
                return target["webSocketDebuggerUrl"]
    raise SystemExit("spike page not open in the headset browser")


async def ev(ws, expression: str):
    _next_id[0] += 1
    msg_id = _next_id[0]
    await ws.send(
        json.dumps(
            {
                "id": msg_id,
                "method": "Runtime.evaluate",
                "params": {"expression": expression, "awaitPromise": True, "returnByValue": True},
            }
        )
    )
    while True:
        msg = json.loads(await ws.recv())
        if msg.get("id") == msg_id:
            return msg.get("result", {}).get("result", {}).get("value")


async def main() -> None:
    async with websockets.connect(page_socket(), max_size=None) as ws:
        print("state =", await ev(ws, "xrState"), "| visibility =", await ev(ws, 'xrSession?xrSession.visibilityState:"none"'))
        for i in range(5):
            before = await ev(ws, "xrFrames")
            left_before = await ev(ws, "streams.left.count")
            await asyncio.sleep(3)
            after = await ev(ws, "xrFrames")
            left_after = await ev(ws, "streams.left.count")
            print(
                f"sample {i + 1}: render {(after - before) / 3:5.1f} fps | "
                f"left stream {(left_after - left_before) / 3:5.1f} Hz"
            )


if __name__ == "__main__":
    asyncio.run(main())
