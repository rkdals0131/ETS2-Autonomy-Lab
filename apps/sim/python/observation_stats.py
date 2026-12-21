"""V3/V4 패커에서 패딩을 제외한 행만 채널별로 비교한다. 원본 관측은 저장하지 않는다."""
import base64
import gzip
import json
from pathlib import Path

import numpy as np

from traj.v3_obs import DRIVING_WIDTH, WIDTH, views


class ObservationStats:
    def __init__(self):
        self.frames = 0
        self.blocks = {}

    def add(self, rows):
        self.frames += len(rows)
        obs = views(rows)
        bodies = obs["rig_bodies"][..., 9] > 0
        agents = obs["agents"][..., 6] > 0
        lanes = obs["map"][..., 4] > 0
        lights = obs["signal_type"] > 0
        poses = np.column_stack((np.ones(len(rows), bool), bodies, agents[:, :, -1], lanes.any(-1), lights))
        masks = dict(ego_hist=obs["ego_hist"][..., 9] > 0, prev_plan=obs["prev_valid"] > 0,
                     rig_bodies=bodies, agents=agents, agent_attr=agents[:, :, -1], map=lanes,
                     map_attr=lanes.any(-1), signals=lights, poses=poses)
        for name, block in obs.items():
            if name in ("signal_type", "prev_valid"):
                block = block[..., None]
            x = block.reshape(-1, block.shape[-1])
            n, width = x.shape
            if name not in self.blocks:
                self.blocks[name] = dict(slots=0, valid=0, low=np.full(width, np.inf), high=np.full(width, -np.inf),
                                         nonfinite=np.zeros(width, np.int64), zero=np.zeros(width, np.int64),
                                         at_cap=np.zeros(width, np.int64))
            b = self.blocks[name]
            b["slots"] += n
            b["nonfinite"] += (~np.isfinite(x)).sum(0)
            if name in masks:
                x = x[masks[name].reshape(-1)]
            b["valid"] += len(x)
            if not len(x):
                continue
            finite = np.isfinite(x)
            b["zero"] += (x == 0).sum(0)
            b["low"] = np.minimum(b["low"], np.min(x, axis=0, where=finite, initial=np.inf))
            b["high"] = np.maximum(b["high"], np.max(x, axis=0, where=finite, initial=-np.inf))
            # Saturation values can also be legitimate endpoints or missing-line sentinels.
            if name == "map":
                b["at_cap"][6] += (x[:, 6] == 100).sum()
                b["at_cap"][10] += (x[:, 10] == 1).sum()
            elif name == "corridor_meta":
                for j in (1, 2, 4):
                    b["at_cap"][j] += (x[:, j] == 10000).sum()

    def summary(self):
        result = {}
        for name, block in self.blocks.items():
            result[name] = {k: [v if np.isfinite(v) else None for v in value.tolist()]
                            if isinstance(value, np.ndarray) else value for k, value in block.items()}
        return dict(frames=self.frames, blocks=result)


def recorded(path):
    """단건 추론의 호스트 버퍼에는 관측 뒤에 float64 상태 5개가 붙는다."""
    from catalog.development import development
    if not development(Path(path).resolve()):
        raise ValueError("Expected a development recording")
    stats = ObservationStats()
    rows = np.empty((64, WIDTH), np.float32)
    count = 0
    with gzip.open(path, "rt", encoding="utf8") as stream:
        for line in stream:
            record = json.loads(line)
            data = np.frombuffer(base64.b64decode(record["packed"], validate=True), np.float32)
            width = DRIVING_WIDTH if record.get("cruise") else WIDTH
            if data.size != width + 10 or not np.array_equal(views(data)["corridor_meta"], record["corridor_meta"]):
                raise ValueError("Incompatible packed observation")
            rows[count] = data[:WIDTH]
            count += 1
            if count == len(rows):
                stats.add(rows)
                count = 0
    if count:
        stats.add(rows[:count])
    if not stats.frames:
        raise ValueError("Empty recording")
    return stats.summary()
