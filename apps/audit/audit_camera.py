"""Camera contact sheets of the whole drive (apps/audit): left mirror | front | right mirror per tile, a header
line per tile (time, speed, posted limit, who drove, lateral offset, blinker, lane change), COLS x ROWS tiles a
sheet (cameras/sNNN.jpg). A person reads them; nothing is judged.

Frames: walking the front camera's frames, the next one is taken once the truck moved STEP_M from the last
taken one, turned STEP_DEG, or STEP_S passed. Each side camera gives its frame nearest in time (within
SIDE_MATCH_S). Only those messages are read from the bag (audit_bag.read_frames).
"""
import io
import math

import numpy as np

import audit_bag as br
import audit_lib as al
import audit_where as aw

FRONT = "/ets2/camera/C_FW/preview/image/compressed"
LEFT = "/ets2/camera/C_RL/preview/image/compressed"
RIGHT = "/ets2/camera/C_RR/preview/image/compressed"
STEP_M, STEP_DEG, STEP_S = 60.0, 20.0, 15.0
SIDE_MATCH_S = 1.5
PANEL_W, PANEL_H, HEADER_H = 320, 180, 24
COLS, ROWS = 2, 8


def topic_times(sig, topic):
    """Every message's log time of a topic (the cache's "topic_times/i", i its place in meta "topics")."""
    for i, row in enumerate(sig.meta.get("topics", [])):
        if row["topic"] == topic:
            return np.asarray(sig.d.get(f"topic_times/{i}", np.zeros(0)), dtype=float)
    return np.zeros(0)


def select(times, x, y, yaw, step_m=STEP_M, step_deg=STEP_DEG, step_s=STEP_S):
    """Indices of times taken: the first, then each one STEP_M of travel, STEP_DEG of turn or STEP_S after the
    last taken (x, y, yaw at times; NaN poses take only the time rule)."""
    out = []
    for i, t in enumerate(times):
        if not out:
            out.append(i)
            continue
        j = out[-1]
        moved = math.hypot(x[i] - x[j], y[i] - y[j])
        turned = abs((yaw[i] - yaw[j] + math.pi) % (2 * math.pi) - math.pi)
        if (math.isfinite(moved) and moved >= step_m) or (math.isfinite(turned) and math.degrees(turned) >= step_deg) \
                or t - times[j] >= step_s:
            out.append(i)
    return out


def _nearest(times, t, within):
    if not len(times):
        return None
    k = int(np.searchsorted(times, t))
    best = min((i for i in (k - 1, k) if 0 <= i < len(times)), key=lambda i: abs(times[i] - t))
    return float(times[best]) if abs(times[best] - t) <= within else None


def _side(v):
    return "L" if v < 0 else "R" if v > 0 else "-"


def header(sig, who_name, t):
    v = sig.at("vehicle", "speed", t, 0.5)
    lim = sig.at("powertrain", "speed_limit", t, 0.5)
    off = sig.at("assist", "lateral_offset_m", t, 0.5)
    bl = sig.at("powertrain", "blinker_left", t, 0.5, 0.0) > 0.5
    brt = sig.at("powertrain", "blinker_right", t, 0.5, 0.0) > 0.5
    req = sig.at("assist", "lane_change_request", t, 0.5, 0.0)
    act = sig.at("assist", "lane_change_active", t, 0.5, 0.0)
    lim_text = f"{lim * 3.6:.0f}" if math.isfinite(lim) and lim > 0 else "-"
    off_text = f"{off:+.1f}" if math.isfinite(off) else "-"
    blink = ("L" if bl else "") + ("R" if brt else "") or "-"
    return (f"{al.clock_text(t)}  {abs(v) * 3.6:3.0f}/{lim_text} km/h  {who_name}  off {off_text} m  "
            f"blink {blink}  LC req {_side(req)} act {_side(act)}")


def _font(size):
    from PIL import ImageFont
    for name in ("arial.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default(size)


def _panel(blob):
    from PIL import Image
    if blob is None:
        return Image.new("RGB", (PANEL_W, PANEL_H), (40, 40, 40))
    im = Image.open(io.BytesIO(blob[1]))
    im.draft("RGB", (PANEL_W, PANEL_H))
    return im.convert("RGB").resize((PANEL_W, PANEL_H))


def sheets(sig, logs, bag, out_dir):
    """Write the sheets to out_dir; (rows for summary.md [(file relative to out_dir.parent, first time, last
    time, frames)], frames taken, note). note says why there are none."""
    from PIL import Image, ImageDraw
    front_t = topic_times(sig, FRONT)
    if not len(front_t):
        return [], 0, f"기록에 {FRONT}가 없음"
    out_dir.mkdir(exist_ok=True)
    for old in out_dir.glob("s*.jpg"):
        old.unlink()
    x, y, yaw = (sig.many("pose", f, front_t, 1.0) for f in ("x", "y", "yaw"))
    chosen = front_t[select(front_t, x, y, yaw)]
    side_t = {LEFT: topic_times(sig, LEFT), RIGHT: topic_times(sig, RIGHT)}
    pairs = {topic: [_nearest(side_t[topic], t, SIDE_MATCH_S) for t in chosen] for topic in side_t}
    wanted = {FRONT: chosen}
    for topic, ts in pairs.items():
        wanted[topic] = [t for t in ts if t is not None]
    frames = br.read_frames(bag, wanted)
    who = aw.who_at(sig, logs, chosen)
    font = _font(19)
    per = COLS * ROWS
    tile_w = 3 * PANEL_W
    rows = []
    for s in range(0, len(chosen), per):
        part = range(s, min(len(chosen), s + per))
        sheet = Image.new("RGB", (COLS * tile_w, ROWS * (PANEL_H + HEADER_H)), "white")
        draw = ImageDraw.Draw(sheet)
        for j, i in enumerate(part):
            t = float(chosen[i])
            x0, y0 = (j % COLS) * tile_w, (j // COLS) * (PANEL_H + HEADER_H)
            blobs = (frames[LEFT].get(pairs[LEFT][i]) if pairs[LEFT][i] is not None else None,
                     frames[FRONT].get(t),
                     frames[RIGHT].get(pairs[RIGHT][i]) if pairs[RIGHT][i] is not None else None)
            for k, blob in enumerate(blobs):
                sheet.paste(_panel(blob), (x0 + k * PANEL_W, y0 + HEADER_H))
            name = al.WHO[who[i]]
            draw.text((x0 + 4, y0 + 2), header(sig, name, t), fill="black" if name in ("rules", "neural") else "#c0392b", font=font)
        fname = f"s{s // per:03d}.jpg"
        sheet.save(out_dir / fname, quality=82)
        rows.append((f"{out_dir.name}/{fname}", float(chosen[part[0]]), float(chosen[part[-1]]), len(part)))
    return rows, len(chosen), ""
