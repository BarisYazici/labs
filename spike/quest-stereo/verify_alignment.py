"""THROWAWAY SPIKE verification. Asserts the stereo view is geometrically fusable.

Reloads the page on the headset, enters immersive-vr, then checks the two things that made
the first attempt unfusable:

  1. Both eyes must place the image at the same viewing angle. Any difference is spurious
     divergence; the old raw-NDC render loop produced 14 deg here, far past the ~1-2 deg the
     eyes can fuse.
  2. The image must subtend the camera's own field of view, so the mapping is 1:1 angular
     rather than stretched.
"""

from __future__ import annotations

import asyncio
import json
import sys
import urllib.request

import websockets

DIVERGENCE_TOLERANCE_DEG = 0.10
FOV_TOLERANCE_DEG = 0.50

_next_id = [300]


def page_socket() -> str:
    with urllib.request.urlopen("http://localhost:9222/json/list", timeout=5) as resp:  # noqa: S310
        for target in json.load(resp):
            if target.get("url", "").startswith("http://localhost:4100"):
                return target["webSocketDebuggerUrl"]
    raise SystemExit("spike page not open in the headset browser")


async def send(ws, method: str, params: dict | None = None):
    _next_id[0] += 1
    msg_id = _next_id[0]
    await ws.send(json.dumps({"id": msg_id, "method": method, "params": params or {}}))
    while True:
        msg = json.loads(await ws.recv())
        if msg.get("id") == msg_id:
            return msg.get("result", {})


async def ev(ws, expression: str, *, gesture: bool = False):
    result = await send(
        ws,
        "Runtime.evaluate",
        {
            "expression": expression,
            "awaitPromise": True,
            "returnByValue": True,
            "userGesture": gesture,
        },
    )
    if "exceptionDetails" in result:
        return f"JSERR {result['exceptionDetails'].get('text')}"
    return result.get("result", {}).get("value")


async def main() -> int:
    async with websockets.connect(page_socket(), max_size=None) as ws:
        await send(ws, "Page.reload", {"ignoreCache": True})
        await asyncio.sleep(8)

        intrinsics = await ev(ws, "JSON.stringify(window.__intrinsics||null)")
        print("intrinsics from camera_info:", intrinsics)
        if not intrinsics or intrinsics == "null":
            print("FAIL: page never received intrinsics")
            return 1

        # The first session after a page load reliably renders one frame and then stalls;
        # ending it and re-entering starts a healthy 90 fps loop. Retry rather than hand-drive.
        healthy = False
        for attempt in range(1, 4):
            # Always start from no session, and wait for that to actually take effect, or the
            # next requestSession races the teardown.
            await ev(ws, 'xrSession?(xrSession.end(),"ending"):"none"')
            for _ in range(10):
                await asyncio.sleep(1)
                if await ev(ws, "!xrSession"):
                    break

            print(f"entering immersive-vr (attempt {attempt})…")
            await ev(ws, 'document.getElementById("enter").click(); "ok"', gesture=True)

            for _ in range(15):
                await asyncio.sleep(1)
                frames = await ev(ws, "xrFrames")
                if isinstance(frames, int) and frames > 2:
                    healthy = True
                    break
            state = await ev(ws, "xrState")
            print(f"  xrState={state} xrFrames={await ev(ws, 'xrFrames')}")
            if healthy:
                break
        if not healthy:
            print("FAIL: no live immersive session to measure")
            return 1

        raw = await ev(ws, "JSON.stringify(window.__alignment())")
        alignment = json.loads(raw) if raw and raw != "null" else None
        if not alignment or "left" not in alignment or "right" not in alignment:
            print(f"FAIL: no alignment data ({raw})")
            return 1

        for eye, data in alignment.items():
            print(
                f"  {eye:5s} centre={data['centre_deg']:+.3f} deg  "
                f"edges=[{data['left_edge_deg']:+.2f}, {data['right_edge_deg']:+.2f}]  "
                f"hfov={data['hfov_deg']:.2f} deg  (centre at NDC x={data['centre_ndc_x']:+.4f})"
            )

        k = json.loads(intrinsics)
        import math

        expected_hfov = math.degrees(math.atan((k["width"] - k["cx"]) / k["fx"]) + math.atan(k["cx"] / k["fx"]))

        divergence = abs(alignment["left"]["centre_deg"] - alignment["right"]["centre_deg"])
        failures = []
        print(f"\ndivergence between eyes: {divergence:.4f} deg (tolerance {DIVERGENCE_TOLERANCE_DEG})")
        if divergence > DIVERGENCE_TOLERANCE_DEG:
            failures.append(f"eyes diverge by {divergence:.3f} deg")

        print(f"camera hfov {expected_hfov:.2f} deg vs rendered:")
        for eye, data in alignment.items():
            err = abs(data["hfov_deg"] - expected_hfov)
            print(f"  {eye:5s} {data['hfov_deg']:.2f} deg (error {err:.3f})")
            if err > FOV_TOLERANCE_DEG:
                failures.append(f"{eye} hfov off by {err:.3f} deg")

        if failures:
            print("\nFAIL: " + "; ".join(failures))
            return 1
        print("\nPASS: both eyes agree and the image subtends the camera's own field of view")
        return 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
