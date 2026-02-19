#!/usr/bin/env python3
"""Basic 2oo3 voter skeleton for three ArduPilot FC telemetry streams.

Usage example:
  python3 Tools/redundancy/triple_fc_voter.py \
    --a udp:127.0.0.1:14541 --b udp:127.0.0.1:14542 --c udp:127.0.0.1:14543

This script is intentionally conservative and **observe-first** by default.
Extend it to command your PWM mux / actuator switch only after full validation.
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import time
from typing import Dict, Optional, Tuple

try:
    from pymavlink import mavutil
except Exception as exc:  # pragma: no cover
    raise SystemExit("pymavlink is required: pip install pymavlink") from exc


@dataclasses.dataclass
class FCState:
    t: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    lat: float = 0.0
    lon: float = 0.0
    alt_m: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    healthy: bool = False


def deg(rad: float) -> float:
    return rad * 180.0 / math.pi


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * r * math.asin(math.sqrt(a))


def attitude_delta_deg(a: FCState, b: FCState) -> float:
    return max(abs(deg(a.roll - b.roll)), abs(deg(a.pitch - b.pitch)), abs(deg(a.yaw - b.yaw)))


def vel_delta_ms(a: FCState, b: FCState) -> float:
    return math.sqrt((a.vx - b.vx) ** 2 + (a.vy - b.vy) ** 2 + (a.vz - b.vz) ** 2)


class Voter:
    def __init__(self, att_thr: float, pos_thr: float, vel_thr: float, stale_s: float, persist_s: float):
        self.att_thr = att_thr
        self.pos_thr = pos_thr
        self.vel_thr = vel_thr
        self.stale_s = stale_s
        self.persist_s = persist_s
        self.states: Dict[str, FCState] = {k: FCState() for k in ("A", "B", "C")}
        self.active = "A"
        self.disagree_since: Dict[str, Optional[float]] = {k: None for k in ("A", "B", "C")}

    def update(self, k: str, msg) -> None:
        s = self.states[k]
        t = time.time()
        mtype = msg.get_type()
        if mtype == "ATTITUDE":
            s.roll, s.pitch, s.yaw = msg.roll, msg.pitch, msg.yaw
            s.t = t
        elif mtype == "GLOBAL_POSITION_INT":
            s.lat, s.lon = msg.lat / 1e7, msg.lon / 1e7
            s.alt_m = msg.relative_alt / 1000.0
            s.vx, s.vy, s.vz = msg.vx / 100.0, msg.vy / 100.0, msg.vz / 100.0
            s.t = t
        s.healthy = (t - s.t) <= self.stale_s

    def agree(self, x: str, y: str) -> bool:
        a, b = self.states[x], self.states[y]
        if not (a.healthy and b.healthy):
            return False
        return (
            attitude_delta_deg(a, b) <= self.att_thr
            and haversine_m(a.lat, a.lon, b.lat, b.lon) <= self.pos_thr
            and vel_delta_ms(a, b) <= self.vel_thr
        )

    def vote(self) -> Tuple[str, Optional[str]]:
        now = time.time()
        pairs = {("A", "B"): self.agree("A", "B"), ("A", "C"): self.agree("A", "C"), ("B", "C"): self.agree("B", "C")}

        outlier = None
        if pairs[("A", "B")] and pairs[("A", "C")] and pairs[("B", "C")]:
            pass
        elif pairs[("A", "B")] and not pairs[("A", "C")] and not pairs[("B", "C")]:
            outlier = "C"
        elif pairs[("A", "C")] and not pairs[("A", "B")] and not pairs[("B", "C")]:
            outlier = "B"
        elif pairs[("B", "C")] and not pairs[("A", "B")] and not pairs[("A", "C")]:
            outlier = "A"

        for k in ("A", "B", "C"):
            if k == outlier:
                if self.disagree_since[k] is None:
                    self.disagree_since[k] = now
            else:
                self.disagree_since[k] = None

        switched_to = None
        if outlier and self.disagree_since[outlier] and (now - self.disagree_since[outlier]) >= self.persist_s:
            if self.active == outlier:
                for candidate in ("A", "B", "C"):
                    if candidate != outlier and self.states[candidate].healthy:
                        self.active = candidate
                        switched_to = candidate
                        break
        return self.active, switched_to


def connect(endpoint: str):
    return mavutil.mavlink_connection(endpoint, autoreconnect=True)


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--a", required=True, help="MAVLink endpoint for FC-A")
    p.add_argument("--b", required=True, help="MAVLink endpoint for FC-B")
    p.add_argument("--c", required=True, help="MAVLink endpoint for FC-C")
    p.add_argument("--att-thr", type=float, default=10.0)
    p.add_argument("--pos-thr", type=float, default=5.0)
    p.add_argument("--vel-thr", type=float, default=3.0)
    p.add_argument("--stale-s", type=float, default=0.15)
    p.add_argument("--persist-s", type=float, default=1.0)
    return p.parse_args()


def main():
    args = parse_args()
    links = {"A": connect(args.a), "B": connect(args.b), "C": connect(args.c)}
    voter = Voter(args.att_thr, args.pos_thr, args.vel_thr, args.stale_s, args.persist_s)

    print("Starting 2oo3 voter (observe mode). Ctrl+C to stop.")
    while True:
        for key, link in links.items():
            msg = link.recv_match(type=["ATTITUDE", "GLOBAL_POSITION_INT"], blocking=False)
            if msg is not None:
                voter.update(key, msg)
        active, switched_to = voter.vote()
        if switched_to:
            print(f"[EVENT] active FC switched to {switched_to}")
        print(f"active={active} health={{A:{voter.states['A'].healthy},B:{voter.states['B'].healthy},C:{voter.states['C'].healthy}}}", end="\r")
        time.sleep(0.02)


if __name__ == "__main__":
    main()
