#!/usr/bin/env python3
"""Long random runs of fleet_sim.py. Not part of the test suite.

    python test/fleet_soak.py --hours 10 [--seed 0] [--layout one-way|two-way|racks]
    python test/fleet_soak.py --write-traces      # refresh gui/test/traffic_traces.json

--hours are simulated hours, in runs of 10 minutes with their own seed. "racks" adds rack slots
to the one-way loop: robots then also back out of slots, which today can end in contact
(docs/audit_2026-12-16/round2/fleet.md). Exits with 1 if robots touched or stood still unreported.
"""
import argparse
import json
import math
import random
import sys
import time

import fleet_sim as sim

RUN = 600.0


def rack_world(rng):
    sites = [{"id": f"s{i}", "name": f"S{i}", "x": x, "y": y, "yaw": yaw, "state": "free"} for i, (x, y, yaw) in
             enumerate([(x, y, yaw) for y, yaw in ((4.2, math.pi / 2), (0.3, -math.pi / 2), (8.6, math.pi / 2))
                        for x in (1.0, 3.0, 5.0)])]
    w = sim.World([sim.lane(*sim.LOOP, sim.LOOP[0], oneway=True)], zones=sites)
    taken = {}
    for i, key in enumerate("ABCD"):
        s = sites[3 + i]
        w.add(key, s["x"], s["y"], yaw=s["yaw"], priority=i % 2)
        taken[key] = s["id"]

    def more():
        for r in w.robots:
            if r.leg is None and not r.legs:
                s = rng.choice([s for s in sites if s["id"] not in taken.values()])
                taken[r.key] = s["id"]
                r.task = {"type": "navigate", "to": {"id": s["id"]}}
                r.wait(rng.uniform(1, 6), "lifting", lambda r=r: setattr(r, "carrying", rng.random() < 0.5))
                r.go_to(s)
    w.on_tick = more
    return w


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hours", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--layout", choices=("one-way", "two-way", "racks"), default="one-way")
    ap.add_argument("--write-traces", action="store_true")
    args = ap.parse_args()
    if args.write_traces:
        from test_fleet_scenarios import TRACES, traces
        with open(TRACES, "w", encoding="utf-8", newline="\n") as f:
            json.dump(traces(), f, separators=(",", ":"))
        return 0
    runs = max(1, round(args.hours * 3600 / RUN))
    bad, touched, stalled, reported, centre, gap, driven, t0 = [], 0, 0, 0, math.inf, math.inf, 0.0, time.time()
    for seed in range(args.seed, args.seed + runs):
        rng = random.Random(seed)
        w = rack_world(rng) if args.layout == "racks" else sim.random_world(rng, args.layout == "two-way")
        w.run(RUN)
        touch, stall = w.min_gap <= 0, w.stall >= 30
        touched, stalled, reported = touched + touch, stalled + stall, reported + bool(w.deadlocks)
        centre, gap = min(centre, w.min_centre), min(gap, w.min_gap)
        driven += sum(r.driven for r in w.robots)
        if touch or stall:
            bad.append(seed)
            print(f"seed {seed}: {'contact' if touch else 'unreported standstill'} {w.min_at} stall {w.stall:.0f} s",
                  flush=True)
    print(f"{args.layout}: {runs} runs, {runs * RUN / 3600:.1f} simulated hours, 4 robots, {driven / 1000:.1f} km driven; "
          f"closest centres {centre:.2f} m, closest footprints {gap:.2f} m; runs with contact {touched}, "
          f"with an unreported standstill {stalled}, with a reported deadlock {reported}; "
          f"{time.time() - t0:.0f} s, seeds {args.seed}-{args.seed + runs - 1}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
