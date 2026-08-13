"""THROWAWAY SPIKE diagnostic. Reads the headset's configured IPD from WebXR.

Uses the 3D distance between the two eye transforms, not their x difference, so the answer
does not depend on which way the head happens to be facing.
"""

from __future__ import annotations

import asyncio
import json
import math
import urllib.request

import websockets

CAPTURE = """
new Promise((resolve) => {
  if (!xrSession || !xrRefSpace) return resolve(JSON.stringify({error: 'no active session'}));
  xrSession.requestAnimationFrame((t, frame) => {
    const pose = frame.getViewerPose(xrRefSpace);
    if (!pose) return resolve(JSON.stringify({error: 'no viewer pose'}));
    resolve(JSON.stringify({
      views: pose.views.map((v) => ({
        eye: v.eye,
        pos: {x: v.transform.position.x, y: v.transform.position.y, z: v.transform.position.z},
      })),
      head: {
        x: pose.transform.position.x, y: pose.transform.position.y, z: pose.transform.position.z,
      },
    }));
  });
});
"""


def page_socket() -> str:
    with urllib.request.urlopen("http://localhost:9222/json/list", timeout=5) as resp:  # noqa: S310
        for target in json.load(resp):
            if target.get("url", "").startswith("http://localhost:4100"):
                return target["webSocketDebuggerUrl"]
    raise SystemExit("spike page not open in the headset browser")


async def main() -> None:
    async with websockets.connect(page_socket(), max_size=None) as ws:
        await ws.send(
            json.dumps(
                {
                    "id": 1,
                    "method": "Runtime.evaluate",
                    "params": {"expression": CAPTURE, "awaitPromise": True, "returnByValue": True},
                }
            )
        )
        while True:
            msg = json.loads(await ws.recv())
            if msg.get("id") == 1:
                payload = json.loads(msg["result"]["result"]["value"])
                break

    if "error" in payload:
        raise SystemExit(payload["error"])

    a, b = (v["pos"] for v in payload["views"])
    ipd = math.dist((a["x"], a["y"], a["z"]), (b["x"], b["y"], b["z"])) * 1000
    print(f"headset IPD reported by WebXR: {ipd:.1f} mm")

    baseline = 62.9
    print(f"ZED stereo baseline:           {baseline:.1f} mm")
    print(f"mismatch:                     {abs(ipd - baseline):.1f} mm  ({abs(ipd - baseline) / baseline * 100:.1f}%)")

    # A lens/pupil offset shifts where an on-axis pixel appears, by offset / virtual image
    # distance. The Quest's virtual image sits at roughly 1.3 m.
    per_eye_mm = abs(ipd - baseline) / 2
    vergence_deg = math.degrees(math.atan(per_eye_mm / 1300))
    print(f"\nif the setting were off by this much, the vergence error would be {vergence_deg:.3f} deg/eye")
    print("for scale: the bug just fixed was 14 deg, and fusion tolerates roughly 1-2 deg")
    print(f"depth-scale error from the baseline/IPD ratio: {abs(1 - baseline / ipd) * 100:.1f}%")


if __name__ == "__main__":
    asyncio.run(main())
