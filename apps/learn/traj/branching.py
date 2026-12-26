"""여러 후보의 조향을 거리 기준으로 재생하고 같은 시점부터의 후속 주행을 평가한다."""
import gzip
import json
import sys
import time

import numpy as np

from sim_world import road
from .splits import REPO

sys.path.insert(0, str(REPO / "apps/sim/python"))
import closed_loop as loop
from city_vec import CityVec as CityVec


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def require_complete(folder):
    path = folder/"metrics.json"
    try:
        reason = json.loads(path.read_text(encoding="utf8")).get("end_reason")
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"Incomplete episode, preserving {folder}: {exc}") from exc
    if not reason or reason.startswith(("policy_error", "provider_error")):
        raise RuntimeError(f"Failed or incomplete episode, preserving {folder}: {reason}")


class DistancePlan:
    """Follow the spatial steering profile while keeping acceleration on the policy clock."""

    def __init__(self, pose, path, controls, distance):
        self.path = path[:, :4].astype(float)
        self.path[:, :2] = road.to_world(pose, self.path[:, :2])
        self.path[:, 2] += pose[2]
        points = np.vstack((pose[:2], self.path[:, :2]))
        self.stations = distance + np.linalg.norm(np.diff(points, axis=0), axis=1).cumsum()
        self.controls = controls

    def remaining(self, pose, distance, step):
        start = self.stations.searchsorted(distance)
        idx = np.minimum(start + np.arange(len(self.path)-step), len(self.path)-1)
        path = self.path[idx]
        path[:, :2] = road.to_ego(pose, path[:, :2])
        path[:, 2] -= pose[2]
        controls = self.controls[step:].copy()
        controls[:, 0] = self.controls[idx, 0]
        return path.astype("f"), controls


def follow(pool, driver, active, plans, step):
    rows = [plans[s].remaining(pool.scene(s, sample=True)["pose"], pool.state(s)["distance"], step)
            for s in active]
    submit_branch(pool, driver, np.stack([p for p, _ in rows]), np.stack([u for _, u in rows]))


def submit_branch(pool, driver, local, controls):
    """Reprojected plan and current corridor use the same confirmation state as deployment."""
    driver.pack(pool)
    lever, request = driver.fixed_signals(local)
    pool.submit_actions(local, controls, lever, np.zeros(len(local), np.uint8), request)


def play(pool, driver, batch, timing):
    """한 묶음의 분기는 시작 시각이 달라도 같은 상대 스텝을 실행한다."""
    plans = {slot: item[0] for slot, item in batch.items()}
    logs = {slot: [] for slot in batch}
    active = list(batch)
    step = 0
    while active:
        start = time.perf_counter()
        active = driver.request(pool, active)
        timing["step_s"] += time.perf_counter()-start
        if not active:
            break
        timing["frames"] += len(active)
        if step < 80:
            follow(pool, driver, active, plans, step)
        else:
            driver.enqueue_pool(pool)
            start = time.perf_counter()
            for slot in active:
                logs[slot].append(sample(pool.scene(slot, sample=True)))
            timing["sample_s"] += time.perf_counter()-start
            driver.collect().submit(pool)
        step += 1
    start = time.perf_counter()
    for slot, (_, folder) in batch.items():
        require_complete(folder)
        with (folder / "post.jsonl").open("x", encoding="utf8") as f:
            f.writelines(json.dumps(row)+"\n" for row in logs[slot])
    timing["write_s"] += time.perf_counter()-start
    batch.clear()


def waiting(scene):
    stop = scene.get("stop") or {}
    return stop.get("reason") in (1, 2, 3, 4, 5, 6) and 0 <= stop.get("distance_m", -1) <= 12


def closed_road(scene):
    """A stop next to a physical road end cannot supervise an unobstructed restart."""
    end = scene.get("road_end") or {}
    return end.get("reason") in ("player_blocked", "road_end", "lane_end") and end["distance_m"] <= 30


def sample(scene):
    ego = scene["ego"]
    cap = min((v for v in (ego.get("set_speed"), ego.get("speed_limit")) if v and v > 0), default=25.0)
    road = scene["route"]
    tangent = np.subtract(road[1][:2], road[0][:2]) if len(road) > 1 else (1.0, 0.0)
    heading = scene["pose"][2] + np.arctan2(tangent[1], tangent[0])
    return (scene["t"], *scene["pose"][:2], heading, cap, waiting(scene), ego["v"], closed_road(scene))


class Outcome:
    def __init__(self, row, folder, samples, *, branch_start=0., load_prefix=None):
        require_complete(folder)
        m = read(folder / "metrics.json")
        self.end, self.reason = m["sim_s"], m["end_reason"]
        if self.reason == "arrived":
            trace = loop.episode(folder)
            # 메모리에서 분기한 주행은 분기 이후만 기록한다. GPS 진행률의 시작점은
            # 원주행과 같아야 하므로 도착한 경우에만 앞 구간을 이어 붙인다.
            if branch_start > 0 and trace[0, 0] > branch_start:
                parent = load_prefix()
                trace = np.concatenate((parent[parent[:, 0] <= branch_start], trace))
            route = REPO / row["args"][row["args"].index("--route") + 1]
            line = read(route).get("polyline")
            if not line or not m.get("goal_xy"):
                # C1 지도만으로 생성한 경로에서는 GPS 도착 보상을 주지 않는다.
                self.reason = "unverified_arrival"
            else:
                progress = loop.route_alignment(trace[:, -2:], np.asarray(line)[:, :2], m["goal_xy"])
                if not loop.gps_finish(trace, m["goal_xy"], progress, m.get("rig")):
                    self.reason = "off_goal"
        self.violations = [
            x["t"]
            for x in map(json.loads, (folder / "decisions.jsonl").read_text().splitlines())
            if x.get("event") == "red light crossed"
        ]
        self.brakes = [e["t"][0] for e in m["ai_for_ego"]["list"] if e["max_decel_mps2"] > 3.0]
        path = folder / "episode.jsonl.gz"
        with gzip.open(path, "rt") if path.exists() else (folder / "episode.jsonl").open() as f:
            self.emergency = []
            active = False
            for x in map(json.loads, f):
                if x["acc"][0] == 6 and not active:
                    self.emergency.append(x["t"])
                active = x["acc"][0] == 6
        rows = np.asarray(samples)
        # Older post traces have seven columns, with no evidence of physical closure.
        self.closed = rows[:, 7].astype(bool) if rows.shape[1] == 8 else np.zeros(len(rows), bool)
        self.t, x, y, h, cap, wait, v = rows[:, :7].T
        dx, dy = np.diff(x), np.diff(y)
        self.dist = np.r_[0.0, np.cumsum(np.hypot(dx, dy))]
        self.progress = dx * np.cos(h[:-1]) + dy * np.sin(h[:-1])
        self.possible = np.minimum(cap[:-1], 13.9) * np.diff(self.t)
        self.wait = wait.astype(bool)
        self.stopped = self.wait & (v < 0.5)

    def post(self, t):
        start, end = t + 8.0, min(t + 38.0, self.end)
        terminal = end >= self.end - 1e-6
        if any(start - 1e-6 <= u <= end + 1e-6 for u in self.violations) or (
            terminal and self.reason in ("collision", "left_strip", "lane_departure")
        ):
            return 0.0, "violation"
        i, j = np.searchsorted(self.t, [start - 1e-6, end + 1e-6])
        if terminal and self.reason in ("standing", "lane_end") and self.closed[i:j].any():
            return None, "blocked_road"
        if terminal and self.reason == "lane_end":
            distance = self.dist[-1] - self.dist[min(i, len(self.t) - 1)]
            return 0.1 * min(distance / 100.0, 1.0), "lane_end"
        if terminal and self.reason == "standing":
            return 0.15, "standing"
        if j - i > 150:
            waits = np.r_[0, self.wait[i:j].cumsum()]
            if (
                (self.dist[i + 150 : j] - self.dist[i : j - 150] < 3.0) & (waits[151:] == waits[:-151])
            ).any():
                if self.closed[i:j].any():
                    return None, "blocked_road"
                return 0.15, "stalled"
        acc, brakes = (sum(start <= u <= end for u in group) for group in (self.emergency, self.brakes))
        if terminal and self.reason == "arrived":
            return float(np.clip(0.95 - 0.10 * acc - 0.03 * brakes, 0.50, 1.0)), "arrived"
        if j - i < 2:
            return None, "no_future"
        denom = max(float(self.possible[i : j - 1].sum()), 30.)
        ratio = np.clip(self.progress[i : j - 1].sum() / denom, 0., 1.)
        return float((0.15 + 0.8 * ratio) * np.exp(-0.2 * acc - 0.08 * brakes)), "waiting" if self.stopped[
            i:j
        ].any() else "driving"
