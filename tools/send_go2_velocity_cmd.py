#!/usr/bin/env python3
"""Send Go2 velocity commands to go2_ctrl over UDP."""

from __future__ import annotations

import argparse
import math
import random
import socket
import time


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=31000)
    parser.add_argument("--mode", choices=("fixed", "sine", "random"), default="fixed")
    parser.add_argument("--vx", type=float, default=0.0)
    parser.add_argument("--vy", type=float, default=0.0)
    parser.add_argument("--wz", type=float, default=0.0)
    parser.add_argument("--amplitude-vx", type=float, default=0.3)
    parser.add_argument("--amplitude-vy", type=float, default=0.0)
    parser.add_argument("--amplitude-wz", type=float, default=0.3)
    parser.add_argument("--frequency", type=float, default=0.2)
    parser.add_argument("--min-vx", type=float, default=-0.3)
    parser.add_argument("--max-vx", type=float, default=0.3)
    parser.add_argument("--min-vy", type=float, default=-0.2)
    parser.add_argument("--max-vy", type=float, default=0.2)
    parser.add_argument("--min-wz", type=float, default=-0.3)
    parser.add_argument("--max-wz", type=float, default=0.3)
    parser.add_argument("--random-hold", type=float, default=1.0)
    parser.add_argument("--rate", type=float, default=50.0)
    parser.add_argument("--duration", type=float, default=0.0, help="Seconds to run; 0 means forever.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    period = 1.0 / args.rate
    start = time.time()
    next_random = start
    random_cmd = (0.0, 0.0, 0.0)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (args.host, args.port)

    while True:
        now = time.time()
        elapsed = now - start
        if args.duration > 0.0 and elapsed >= args.duration:
            break

        if args.mode == "fixed":
            vx, vy, wz = args.vx, args.vy, args.wz
        elif args.mode == "sine":
            phase = 2.0 * math.pi * args.frequency * elapsed
            vx = args.vx + args.amplitude_vx * math.sin(phase)
            vy = args.vy + args.amplitude_vy * math.sin(phase)
            wz = args.wz + args.amplitude_wz * math.sin(phase)
        else:
            if now >= next_random:
                random_cmd = (
                    random.uniform(args.min_vx, args.max_vx),
                    random.uniform(args.min_vy, args.max_vy),
                    random.uniform(args.min_wz, args.max_wz),
                )
                next_random = now + args.random_hold
            vx, vy, wz = random_cmd

        message = f"{vx:.6f} {vy:.6f} {wz:.6f} {now:.6f}\n".encode("ascii")
        sock.sendto(message, target)
        print(f"[send] vx={vx:.3f} vy={vy:.3f} wz={wz:.3f}", end="\r", flush=True)
        time.sleep(period)

    print()


if __name__ == "__main__":
    main()
