"""개발 검증에서 같은 관측의 후보를 고정하고 종단 가치와 실제 선택을 비교한다."""
import torch

from . import v3, v3_stage4_eval, v3_stage5_train as train
from .v3_stage5_data import read, save, sources, records
from .v3_road_data import safety_legal
from . import v3_teacher as teacher

OUT = train.RUN/"eval"


def launch_choice(corridor, out, safe):
    progress, _ = v3.project(corridor, out["paths"][:, :, -1, :2])
    launch = (progress > 6) & (out["paths"][:, :, -1, 3] > 2)
    k = int(out["choice"])
    safe_launch = launch & safe
    return dict(available=bool(launch.any()), selected=bool(launch[0, k]),
                safe_available=bool(safe_launch.any()), safe_selected=bool(safe_launch[0, k]))


def start_scenes(cases):
    wanted = {(c["source"], c["index"]) for c in cases if c["kind"] == "start"}
    scenes = {}
    for row, folder in sources("dev"):
        indices = {i for name, i in wanted if name == row["name"]}
        if indices:
            for i, frame in enumerate(records(folder)):
                if i in indices:
                    scenes[row["name"], i] = frame["scene"]
                if i == max(indices):
                    break
    return scenes


@torch.inference_mode()
def terminal_probe():
    net = train.model(train.RUN/"best.pt")
    rows = []
    cases = read(train.DATA/"pairs/dev-observed.json")
    scenes = start_scenes(cases)
    decoder = teacher.CoupledDecoder()
    batches = train.batches(train.DATA/"pairs/cache/dev/pairs", "dev", ("paths", "controls"), True)
    for case, x in zip(cases, batches, strict=True):
        kind = case["kind"]
        if kind not in ("start", "lane"):
            continue
        o = {k: x[k] for k in train.SHAPES}
        corridor = o["corridor"]
        if kind == "lane":
            s = corridor[..., 4]
            ahead = (s > 0) & (s <= o["corridor_meta"][:, :1].clamp_max(150.))
            if not (ahead & ~corridor[..., 10].bool() & corridor[..., 11:13].bool().any(-1)).any():
                continue
        # 수집 시 출발 또는 계속 이어지는 차로로 가는 후보를 첫 번째로 기록했다.
        paths, controls = x["paths"], x["controls"]
        heads, _ = train.score_recorded(net, o, paths, controls)
        a, b = heads[0, :, 8].tolist()
        row = dict(source=case["source"], t=case["t"], kind=kind, a=a, b=b, gap=a-b)
        if kind == "start":
            out = net(o)
            scene = scenes[case["source"], case["index"]]
            labels = teacher.evaluate(decoder, scene, teacher.observe(decoder, scene),
                                      out["controls"][0].cpu().numpy())
            safe = torch.as_tensor(safety_legal(labels.safety), device=corridor.device)
            row.update(speed=float(o["ego_hist"][0, -1, 3]), choice=int(out["choice"]),
                       **launch_choice(corridor, out, safe))
        rows.append(row)
    summary = {}
    for name, subset in (("start", [r for r in rows if r["kind"] == "start"]),
                         ("stopped", [r for r in rows if r.get("speed", 2.) < .5]),
                         ("lane", [r for r in rows if r["kind"] == "lane"])):
        n = len(subset)
        if n:
            summary[name] = dict(n=n, wins=sum(r["gap"] > 0 for r in subset),
                                 mean_gap=sum(r["gap"] for r in subset)/n)
            if name != "lane":
                counts = {key: sum(r[key] for r in subset)
                          for key in ("selected", "available", "safe_selected", "safe_available")}
                total = counts["safe_available"]
                summary[name].update(**counts, safe_rate=counts["safe_selected"]/total if total else None)
    save(OUT/"5f.json", dict(summary=summary, rows=rows))
    print(summary)


if __name__ == "__main__":
    terminal_probe()
    v3_stage4_eval.ROOT = OUT
    v3_stage4_eval.probes(train.RUN/"best.pt", "raw-probes")
