"""THROWAWAY SPIKE diagnostic. Identifies which host on the network sends the ZED stream.

Domain 34 is shared by several developers, so "the robot PC" is not a safe assumption. This
sniffs UDP on the robot network and attributes bytes to source addresses, so the publisher can
be named rather than guessed.
"""

from __future__ import annotations

import argparse
import socket
import struct
import time
from collections import Counter

ETH_P_IP = 0x0800


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--iface", default=None)
    args = parser.parse_args()

    sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(ETH_P_IP))
    if args.iface:
        sock.bind((args.iface, 0))
    sock.settimeout(1.0)

    by_source: Counter[str] = Counter()
    packets: Counter[str] = Counter()
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        try:
            frame = sock.recv(65535)
        except TimeoutError:
            continue
        if len(frame) < 34:
            continue
        ip = frame[14:]
        version_ihl = ip[0]
        if version_ihl >> 4 != 4:
            continue
        ihl = (version_ihl & 0x0F) * 4
        proto = ip[9]
        if proto != socket.IPPROTO_UDP:
            continue
        src = socket.inet_ntoa(ip[12:16])
        dst = socket.inet_ntoa(ip[16:20])
        udp = ip[ihl:]
        if len(udp) < 8:
            continue
        sport, dport = struct.unpack("!HH", udp[:4])
        # Domain 34 puts RTPS traffic in the 15900+ range: 7400 + 250*34 = 15900.
        if not (15900 <= dport <= 16050 or 15900 <= sport <= 16050):
            continue
        key = f"{src} -> {dst}"
        by_source[key] += len(frame)
        packets[key] += 1

    print(f"UDP RTPS traffic on domain 34 over {args.seconds:.0f}s:")
    if not by_source:
        print("  (nothing captured; wrong interface, or no CAP_NET_RAW)")
    for key, total in by_source.most_common(8):
        print(f"  {key:34s} {total / args.seconds / 1e6:7.2f} MB/s  {packets[key] / args.seconds:8.0f} pkt/s")


if __name__ == "__main__":
    main()
