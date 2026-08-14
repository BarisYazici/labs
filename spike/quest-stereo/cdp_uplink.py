"""THROWAWAY SPIKE helper. Measures the headset's pose uplink rate and video rate.

Used to confirm the pose stream is steady rather than churning: a reconnect loop shows
up here as a near-zero uplink rate with the socket flipping out of OPEN.
"""

from __future__ import annotations

import asyncio
import json
import urllib.request

import websockets


def page_socket() -> str:
    with urllib.request.urlopen("http://localhost:9222/json/list", timeout=5) as resp:  # noqa: S310
        for target in json.load(resp):
            if target.get("url", "").startswith("http://localhost:4100"):
                return target["webSocketDebuggerUrl"]
    raise SystemExit("spike page not open in the headset browser")


async def evaluate(ws, msg_id: int, expression: str):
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
    window_s = 6
    async with websockets.connect(page_socket(), max_size=None) as ws:
        before = await evaluate(ws, 1, "posesSent")
        await asyncio.sleep(window_s)
        after = await evaluate(ws, 2, "posesSent")
        state = await evaluate(ws, 3, "poseSocket ? poseSocket.readyState : -1")
        video = await evaluate(ws, 4, "+streams.left.hz.toFixed(1)")
        xr = await evaluate(ws, 5, "xrState")

    rate = (after - before) / window_s if isinstance(before, int) and isinstance(after, int) else float("nan")
    print(f"pose uplink : {rate:6.1f} frames/s   socket readyState={state} (1=OPEN, 3=CLOSED)")
    print(f"video       : {video} Hz per eye")
    print(f"xr session  : {xr}")


if __name__ == "__main__":
    asyncio.run(main())
