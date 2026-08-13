"""THROWAWAY SPIKE diagnostic. Reads the Quest's real per-eye projection matrices.

The viewer draws its quad straight into NDC, which silently assumes each eye's frustum is
symmetric and centred. This checks that assumption against the headset instead of trusting
it, and reports the angular error that assumption introduces per eye.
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
    const layer = xrSession.renderState.baseLayer;
    resolve(JSON.stringify({views: pose.views.map((v) => {
      const vp = layer.getViewport(v);
      return {
        eye: v.eye,
        proj: Array.from(v.projectionMatrix),
        pos: {x: v.transform.position.x, y: v.transform.position.y, z: v.transform.position.z},
        viewport: {x: vp.x, y: vp.y, w: vp.width, h: vp.height},
      };
    })}));
  });
});
"""


def page_socket() -> str:
    with urllib.request.urlopen("http://localhost:9222/json/list", timeout=5) as resp:  # noqa: S310
        for target in json.load(resp):
            if target.get("url", "").startswith("http://localhost:4100"):
                return target["webSocketDebuggerUrl"]
    raise SystemExit("spike page not open in the headset browser")


async def evaluate(ws, expression: str):
    await ws.send(
        json.dumps(
            {
                "id": 1,
                "method": "Runtime.evaluate",
                "params": {"expression": expression, "awaitPromise": True, "returnByValue": True},
            }
        )
    )
    while True:
        msg = json.loads(await ws.recv())
        if msg.get("id") == 1:
            result = msg.get("result", {})
            if "exceptionDetails" in result:
                raise SystemExit(f"JS error: {result['exceptionDetails'].get('text')}")
            return result.get("result", {}).get("value")


def frustum(proj: list[float]) -> dict[str, float]:
    """Recover frustum edge tangents from a column-major WebXR projection matrix."""
    tan_right = (proj[8] + 1.0) / proj[0]
    tan_left = (proj[8] - 1.0) / proj[0]
    tan_up = (proj[9] + 1.0) / proj[5]
    tan_down = (proj[9] - 1.0) / proj[5]
    return {
        "left_deg": math.degrees(math.atan(tan_left)),
        "right_deg": math.degrees(math.atan(tan_right)),
        "down_deg": math.degrees(math.atan(tan_down)),
        "up_deg": math.degrees(math.atan(tan_up)),
        "hfov": math.degrees(math.atan(tan_right) - math.atan(tan_left)),
        "vfov": math.degrees(math.atan(tan_up) - math.atan(tan_down)),
        # Where the optical axis sits inside the viewport, in NDC. 0 means centred.
        "ndc_center_x": -(tan_right + tan_left) / (tan_right - tan_left),
        "ndc_center_y": -(tan_up + tan_down) / (tan_up - tan_down),
    }


async def main() -> None:
    async with websockets.connect(page_socket(), max_size=None) as ws:
        payload = json.loads(await evaluate(ws, CAPTURE))
    if "error" in payload:
        raise SystemExit(f"could not capture a frame: {payload['error']}")

    frusta = {}
    for view in payload["views"]:
        f = frustum(view["proj"])
        frusta[view["eye"]] = f
        print(f"-- {view['eye']} eye --")
        print(f"  viewport      {view['viewport']['w']}x{view['viewport']['h']} at ({view['viewport']['x']},{view['viewport']['y']})")
        print(f"  eye offset x  {view['pos']['x'] * 1000:+.1f} mm")
        print(f"  frustum       left={f['left_deg']:+.2f} right={f['right_deg']:+.2f} deg   hfov={f['hfov']:.2f}")
        print(f"                down={f['down_deg']:+.2f} up={f['up_deg']:+.2f} deg   vfov={f['vfov']:.2f}")
        print(f"  optical axis in NDC: x={f['ndc_center_x']:+.4f} y={f['ndc_center_y']:+.4f}")

    if "left" in frusta and "right" in frusta:
        left, right = frusta["left"], frusta["right"]
        ipd = abs(payload["views"][0]["pos"]["x"] - payload["views"][1]["pos"]["x"]) * 1000
        print("\n-- consequence of drawing the quad in raw NDC --")
        print(f"  measured IPD: {ipd:.1f} mm")
        # NDC x=0 is the viewport centre. The angle that direction actually points differs
        # per eye by exactly this much, and it is pure error: it is not real disparity.
        left_center = (left["left_deg"] + left["right_deg"]) / 2
        right_center = (right["left_deg"] + right["right_deg"]) / 2
        print(f"  NDC x=0 points at {left_center:+.2f} deg (left eye) vs {right_center:+.2f} deg (right eye)")
        print(f"  => spurious horizontal divergence: {abs(left_center - right_center):.2f} deg")
        print(f"  => hfov mismatch between eyes: {abs(left['hfov'] - right['hfov']):.2f} deg")
        print(f"  => vertical axis offset: left {left['ndc_center_y']:+.4f} vs right {right['ndc_center_y']:+.4f} NDC")


if __name__ == "__main__":
    asyncio.run(main())
