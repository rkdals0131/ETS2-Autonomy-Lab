"""Traffic light plans from a drive recording for the city simulator (sim_city --signals).

The game keeps each light's whole plan (docs/34, section on light plans); the recorder's
/ets2/ground_truth/semaphores carries it per entry (green_s, amber_s, red_s, red_amber_s, cycle_s,
offset_s). This writes the last finite plan seen for every light (kind 1) of the recording:

    {"source": <bag>, "plans": [{"prefab": hex, "semaphore": n, "green_s": ..., "amber_s": ...,
      "red_s": ..., "red_amber_s": ..., "cycle_s": ..., "offset_s": ..., "seen": samples}]}

With --route-out also export the longest recorded navigation route for city_strips.py make.
A recording can include replans. This selects one whole route, without stitching revisions.

Reads the MCAP without ROS (mcap, mcap-ros2-support: apps/learn/.venv-cuda has them):

    apps/learn/.venv-cuda/Scripts/python apps/sim/python/city_signal_plans.py bridge/recordings/20261201-010731-6e11b4e7/bag apps/sim/out/maps/drive1.signals.json
"""
import argparse
import json
import math
import pathlib

from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

TOPIC = "/ets2/ground_truth/semaphores"
ROUTE = "/ets2/map/route"
FIELDS = ("green_s", "amber_s", "red_s", "red_amber_s", "cycle_s", "offset_s")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", help="the recording's bag folder (or one .mcap file)")
    parser.add_argument("out", help="the plans JSON to write")
    parser.add_argument("--route-out", type=pathlib.Path, help="also write the longest navigation route in the recording")
    args = parser.parse_args()
    bag = pathlib.Path(args.bag)
    files = sorted(bag.glob("*.mcap")) if bag.is_dir() else [bag]
    plans, seen = {}, {}
    route = None
    topics = [TOPIC, ROUTE] if args.route_out else [TOPIC]
    for f in files:
        with open(f, "rb") as handle:
            reader = make_reader(handle, decoder_factories=[DecoderFactory()])
            for _, channel, _, m in reader.iter_decoded_messages(topics=topics):
                if channel.topic == ROUTE:
                    candidate = json.loads(m.data).get("content")
                    if (candidate and candidate.get("items") and candidate.get("polyline") and
                            (route is None or candidate["length_m"] > route["length_m"])):
                        route = candidate
                    continue
                if not m.available:
                    continue
                n = len(m.prefab_uid)
                for i in range(n):
                    if i >= len(m.kind) or m.kind[i] != 1:
                        continue
                    values = {k: float(getattr(m, k)[i]) for k in FIELDS if i < len(getattr(m, k))}
                    if len(values) < len(FIELDS) or not all(math.isfinite(v) for v in values.values()) or values["cycle_s"] <= 1:
                        continue
                    key = (int(m.prefab_uid[i]), int(m.number[i]))
                    plans[key] = values
                    seen[key] = seen.get(key, 0) + 1
    if args.route_out:
        if not route:
            parser.error(f"no navigation route with items and polyline on {ROUTE} in {bag}")
        args.route_out.write_text(json.dumps(route, separators=(",", ":")), encoding="utf-8")
        print(f"{route['length_m']} m, {len(route['items'])} route items -> {args.route_out}")
    out = {"source": str(bag), "plans": [dict(prefab=f"{uid:x}", semaphore=number, seen=seen[(uid, number)],
                                              **{k: round(v, 3) for k, v in plans[(uid, number)].items()})
                                         for uid, number in sorted(plans)]}
    pathlib.Path(args.out).write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(f"{len(plans)} light plans from {len(files)} file(s) -> {args.out}")


if __name__ == "__main__":
    main()
