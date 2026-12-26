"""Identify the motion response used to roll out alternate actions on recorded traffic.

Use the policy request that actually drove each frame. AssistState.accel_target_mps2
is the parallel ACC output, even in policy drive. Steering uses the relative control
fed to the measured steering plant in apps/sim/src/city/truck_plant.hpp.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

sys.path.append(str(Path(__file__).resolve().parents[3]/"tools"))
import recorded_names  # noqa: E402


def series(folder):
    rows, steering = [], []
    with next((Path(folder) / "bag").glob("*.mcap")).open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        for _, ch, _, msg in reader.iter_decoded_messages(topics=["/ets2/drive/debug", "/ets2/drive/assist"]):
            if ch.topic.endswith("assist"):
                stamp = msg.header.stamp
                steering.append((stamp.sec + stamp.nanosec * 1e-9, msg.steering_input,
                                 msg.steering_applied, msg.lcc_state, msg.driver_throttle))
            else:
                row = json.loads(msg.data)
                if "stamp_ns" not in row:
                    continue
                mp = recorded_names.debug(row).get("neural", {})
                rows.append((row["stamp_ns"] * 1e-9, row.get("speed", {}).get("v", np.nan),
                             mp.get("accel") if mp.get("why") == "drives" else np.nan))
    return np.asarray(rows, float), np.asarray(steering, float)


def windows(rows, steering):
    # One-second responses. Reconstruct the actual input as a zero-order hold on
    # CitySim's control grid. Discard pauses, handovers and times without commands.
    if not rows.size or not steering.size:
        return None
    t = rows[:, 0]
    dt = .02
    times = t[::10, None] + dt * np.arange(-10, 51)
    idx = np.searchsorted(t, times, side="right") - 1
    a = np.searchsorted(steering[:, 0], times, side="right") - 1
    inputs, states = rows[idx], steering[a]
    usable = ((idx >= 0) & (a >= 0) & (times - inputs[..., 0] < .15) & (times - states[..., 0] < .1)
              & (states[..., 3] == 1) & (states[..., 4] == 0) & np.isfinite(inputs).all(-1)
              & np.isfinite(states).all(-1)).all(-1) & (times[:, -1] <= min(t[-1], steering[-1, 0]))
    times, states = times[usable], states[usable]
    if len(times) == 0:
        return None
    v = np.interp(times, t, rows[:, 1])
    wheel = np.interp(times, steering[:, 0], steering[:, 2])
    return np.stack([v, wheel, inputs[usable, :, 2], states[..., 1]], 2)


def longitudinal_step(vel, acc, request, tau=.4, gain=1.0):
    acc = acc + .02 / tau * (np.where(request > 0, gain * request, request) - acc)
    vel = np.maximum(0., vel + .02 * acc)
    return vel, np.where(vel == 0., np.maximum(acc, 0.), acc)


def prediction(data, tau=.4, gain=1.0):
    # The initial acceleration is estimated from the previous 0.2 s only.
    v, applied, request, relative = data.transpose(2, 0, 1)
    vel, ang = v[:, 10], applied[:, 10]
    acc = (vel - v[:, 0]) / .2
    speeds = [0, 5, 10, 15, 20, 40, 60, 80, 88.2, 96.8]
    for i in range(10, 60):
        a = np.interp(vel * 3.6, speeds, [.74, .63, .60, .61, .569, .488, .404, .315, .284, .261])
        c = np.interp(vel * 3.6, speeds, [0, .233, .467, .700, .933, 1.622, 2.009, 2.095, 2.084, 2.093])
        ang = np.clip(ang + .02 * np.clip(a * relative[:, i] - c * ang, -.83, .83), -1, 1)
        vel, acc = longitudinal_step(vel, acc, request[:, i], tau, gain)
    return vel, ang


def assess(data, tau=.4, gain=1.0):
    v, u = prediction(data, tau, gain)
    dv = v - data[:, -1, 0]
    wheel = np.degrees(.707 * np.abs(u - data[:, -1, 1]))
    return dict(n=len(dv), speed_mae=float(np.mean(abs(dv))), speed_bias=float(dv.mean()),
                speed_p95=float(np.percentile(abs(dv), 95)), wheel_mae_deg=float(wheel.mean()),
                wheel_p95_deg=float(np.percentile(wheel, 95)),
                coast_mae=float(abs(data[:, 10, 0] - data[:, -1, 0]).mean()),
                hold_wheel_mae_deg=float(np.degrees(.707 * abs(data[:, 10, 1] - data[:, -1, 1])).mean()))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("recordings", nargs="+", type=Path)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    for folder in args.recordings:
        data = windows(*series(folder))
        if data is None:
            print(folder.name, "no continuous policy drive", flush=True)
            continue
        np.savez_compressed(args.out / (folder.name + ".npz"), response=data)
        print(folder.name, json.dumps(assess(data)), flush=True)


if __name__ == "__main__":
    main()
