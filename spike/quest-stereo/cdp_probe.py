"""THROWAWAY SPIKE helper. Drives the page on the headset over the Chrome DevTools Protocol.

Lets the probe answer "does immersive-vr actually start and render stereo?" without anyone
wearing the headset. Requires `adb forward tcp:9222 localabstract:chrome_devtools_remote`.
"""

from __future__ import annotations

import asyncio
import json
import sys
import urllib.request

import websockets

CDP = "http://localhost:9222"


def page_socket() -> str:
    with urllib.request.urlopen(f"{CDP}/json/list", timeout=5) as resp:  # noqa: S310
        for target in json.load(resp):
            if target.get("url", "").startswith("http://localhost:4100"):
                return target["webSocketDebuggerUrl"]
    raise SystemExit("spike page not open in the headset browser")


class Session:
    def __init__(self, ws: websockets.WebSocketClientProtocol) -> None:
        self.ws = ws
        self.next_id = 0

    async def evaluate(self, expression: str, *, user_gesture: bool = False) -> object:
        self.next_id += 1
        msg_id = self.next_id
        await self.ws.send(
            json.dumps(
                {
                    "id": msg_id,
                    "method": "Runtime.evaluate",
                    "params": {
                        "expression": expression,
                        "awaitPromise": True,
                        "returnByValue": True,
                        "userGesture": user_gesture,
                    },
                }
            )
        )
        while True:
            reply = json.loads(await self.ws.recv())
            if reply.get("id") != msg_id:
                continue
            if "error" in reply:
                return f"CDP-ERROR {reply['error']}"
            result = reply["result"]
            if "exceptionDetails" in result:
                return f"JS-EXCEPTION {result['exceptionDetails'].get('text')}"
            return result["result"].get("value")


async def main() -> None:
    async with websockets.connect(page_socket(), max_size=None) as ws:
        s = Session(ws)

        print("-- environment --")
        for label, expr in [
            ("origin", "location.origin"),
            ("isSecureContext", "window.isSecureContext"),
            ("navigator.xr", "!!navigator.xr"),
            ("immersive-vr supported", "navigator.xr.isSessionSupported('immersive-vr')"),
            ("userAgent", "navigator.userAgent"),
        ]:
            print(f"{label:24s} = {await s.evaluate(expr)}")

        print("-- streams reaching the headset --")
        print(await s.evaluate("JSON.stringify(EYES.map(e=>({eye:e,frames:streams[e].count,hz:+streams[e].hz.toFixed(1),kb:Math.round(streams[e].bytes/1024),decoded:!!streams[e].bitmap,w:streams[e].bitmap&&streams[e].bitmap.width})))"))

        if "--enter-vr" not in sys.argv:
            print("\n(pass --enter-vr to attempt an immersive session)")
            return

        print("-- entering immersive-vr (synthetic user gesture) --")
        print("click:", await s.evaluate("document.getElementById('enter').click(); 'clicked'", user_gesture=True))
        await asyncio.sleep(6)
        print("xrState =", await s.evaluate("xrState"))
        first = await s.evaluate("xrFrames")
        await asyncio.sleep(4)
        second = await s.evaluate("xrFrames")
        print(f"xrFrames {first} -> {second}")
        if isinstance(first, int) and isinstance(second, int) and second > first:
            print(f"RENDERING at ~{(second - first) / 4:.0f} fps in stereo")
        print("views =", await s.evaluate("JSON.stringify((window.__views||null))"))


if __name__ == "__main__":
    asyncio.run(main())
