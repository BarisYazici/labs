"""THROWAWAY SPIKE helper. Re-enters immersive-vr while streaming the page's console and
exceptions back over the DevTools Protocol, so a stalled render loop can be told apart from
a JavaScript error.
"""

from __future__ import annotations

import asyncio
import json
import time
import urllib.request

import websockets

_next_id = [100]


def page_socket() -> str:
    with urllib.request.urlopen("http://localhost:9222/json/list", timeout=5) as resp:  # noqa: S310
        for target in json.load(resp):
            if target.get("url", "").startswith("http://localhost:4100"):
                return target["webSocketDebuggerUrl"]
    raise SystemExit("spike page not open in the headset browser")


def show(msg: dict) -> None:
    method = msg.get("method")
    if method == "Runtime.consoleAPICalled":
        args = " ".join(str(a.get("value")) for a in msg["params"].get("args", []))
        print(f"  [console.{msg['params']['type']}] {args}")
    elif method == "Runtime.exceptionThrown":
        details = msg["params"]["exceptionDetails"]
        desc = (details.get("exception") or {}).get("description", "")
        print(f"  [EXCEPTION] {details.get('text')} :: {desc[:400]}")


async def ev(ws, expression: str, *, gesture: bool = False):
    _next_id[0] += 1
    msg_id = _next_id[0]
    await ws.send(
        json.dumps(
            {
                "id": msg_id,
                "method": "Runtime.evaluate",
                "params": {
                    "expression": expression,
                    "awaitPromise": True,
                    "returnByValue": True,
                    "userGesture": gesture,
                },
            }
        )
    )
    while True:
        msg = json.loads(await ws.recv())
        if msg.get("id") == msg_id:
            result = msg.get("result", {})
            if "exceptionDetails" in result:
                return f"JSERR {result['exceptionDetails'].get('text')}"
            return result.get("result", {}).get("value")
        show(msg)


async def main() -> None:
    async with websockets.connect(page_socket(), max_size=None) as ws:
        for method in ("Runtime.enable", "Log.enable"):
            _next_id[0] += 1
            await ws.send(json.dumps({"id": _next_id[0], "method": method}))
        await asyncio.sleep(1)

        print("end existing session:", await ev(ws, 'xrSession?(xrSession.end(),"ended"):"none"'))
        await asyncio.sleep(2)
        print("click:", await ev(ws, 'document.getElementById("enter").click(); "ok"', gesture=True))

        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            try:
                show(json.loads(await asyncio.wait_for(ws.recv(), timeout=1)))
            except TimeoutError:
                pass

        for label, expr in [
            ("xrState", "xrState"),
            ("xrFrames", "xrFrames"),
            ("baseLayer", 'xrSession?!!xrSession.renderState.baseLayer:"nosession"'),
            ("glError", 'typeof gl!=="undefined"?gl.getError():"nogl"'),
            ("contextLost", 'typeof gl!=="undefined"?gl.isContextLost():"nogl"'),
            ("visibility", 'xrSession?xrSession.visibilityState:"nosession"'),
            ("views", "JSON.stringify(window.__views||null)"),
        ]:
            print(f"{label:12s} = {await ev(ws, expr)}")


if __name__ == "__main__":
    asyncio.run(main())
