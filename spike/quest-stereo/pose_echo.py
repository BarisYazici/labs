"""Verify the browser half of the pose uplink without franka-vr or the robot stack.

Run this, open the page in the headset, and move each controller in a known
direction. Nothing here can command a robot: it only prints.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import sys
from pathlib import Path

import websockets

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "services" / "input" / "franka-vr" / "src"))

from franka_vr.webxr_frames import decode_frame  # noqa: E402


async def handler(connection, args):
    count = 0
    async for raw in connection:
        count += 1
        if count % args.every:
            continue
        try:
            payload = json.loads(raw)
        except (TypeError, ValueError):
            # Same rule as the real intake (webxr_server.consume_connection): one bad
            # frame must not cost the stream the operator is watching.
            print(f"[{count:6d}] malformed JSON frame -> ignored")
            continue
        transforms, buttons = decode_frame(payload)
        if not transforms:
            print(f"[{count:6d}] partial or malformed frame -> no transforms")
            continue
        left, right = transforms["l"][:3, 3], transforms["r"][:3, 3]
        print(
            f"[{count:6d}] "
            f"L xyz=({left[0]:+.3f},{left[1]:+.3f},{left[2]:+.3f}) "
            f"R xyz=({right[0]:+.3f},{right[1]:+.3f},{right[2]:+.3f}) "
            f"LG={int(buttons['LG'])} RG={int(buttons['RG'])} "
            f"trig L={buttons['leftTrig'][0]:.2f} R={buttons['rightTrig'][0]:.2f} "
            f"JS L={buttons['leftJS']} R={buttons['rightJS']}"
        )


async def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=4102)
    parser.add_argument("--every", type=int, default=15, help="print one in N frames")
    args = parser.parse_args()
    if args.every < 1:
        # `count % 0` raises inside the frame loop, i.e. after the headset is already
        # connected and streaming -- reject it here instead.
        parser.error("--every must be 1 or more")
    print(f"pose echo listening on ws://0.0.0.0:{args.port} (adb reverse tcp:{args.port} first)")
    async with websockets.serve(lambda c: handler(c, args), "0.0.0.0", args.port):  # noqa: S104
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())
