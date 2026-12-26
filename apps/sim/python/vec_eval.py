"""Windows 도시 SIL의 개발용 신경망 계획을 같은 프로세스 안에서 실행한다."""
import argparse
from collections import defaultdict, deque
from contextlib import ExitStack
import gzip
import json
from pathlib import Path
import shlex
import sys
import time

import numpy as np
import torch

import city_batch as CB
from city_vec import CityVec
import closed_loop as cl
from catalog.development import development

sys.path.insert(0, str(CB.ROOT/"apps/learn"))
from traj.v3_driver import V3Driver, lane_lever  # noqa: E402
from traj import v3_obs, v4, scene as scenes  # noqa: E402


def _policy_options():
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument("--v3-hybrid", action="store_true")
    parser.add_argument("--v3-audit", action="store_true")
    parser.add_argument("--v3-value-weight", type=float)
    return parser


def groups(args, runs):
    """같은 GPU 그래프를 사용할 수 있는 주행만 묶는다. 저장하는 계획에도 실제 설정을 반영한다."""
    options = _policy_options()
    groups = defaultdict(deque)
    for row in runs:
        if row["policy"] in cl.TEACHERS and args.model:
            row.update(policy="v3", phase=1)
            row.pop("neural_args", None)
        if row["policy"] != "v3":
            raise ValueError("룰베이스 계획의 배치 추론에는 --model이 필요합니다.")
        row["args"] = cl.parity_args(row["args"])
        if args.model:
            row["model"] = args.model
        if not row.get("model") or not development(row["model"]):
            raise ValueError("개발용 신경망 체크포인트가 필요합니다.")
        model = (CB.ROOT/row["model"]).resolve()
        if not development(model) or not model.is_file():
            raise ValueError("개발용 신경망 체크포인트를 찾을 수 없습니다.")
        flags = shlex.split(row.get("neural_args") or "")
        if args.mode:
            flags = [f for f in flags if f != "--v3-hybrid"]
            if args.mode == "hybrid":
                flags.append("--v3-hybrid")
            row["neural_args"] = shlex.join(flags)
        cfg = options.parse_args(flags)
        if getattr(args, "physics_oracle", False):
            if cfg.v3_hybrid or cfg.v3_value_weight != 0. or "--no-traffic" not in row["args"]:
                raise ValueError("Physics Oracle requires an empty-road RAW plan with value weight zero")
            row["selection"] = "physics_oracle"
        groups[model, cfg.v3_hybrid, cfg.v3_value_weight, cfg.v3_audit].append(row)
    return groups


def _line(data):
    return json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False)+"\n"


def driving_sample(obs, paths, features, choice):
    """Measure the current rig and the proposed adjacent-lane entries before fallback."""
    c = obs["corridor"]
    _, line, _, speed, _, delta, remaining = obs["corridor_meta"]
    b = obs["rig_bodies"]
    b = b[b[:, 9] > 0]
    front = b[:, 2:4]*b[:, 4:5]
    side = b[:, 2:4][:, ::-1]*[-1, 1]*b[:, 5:6]
    points = np.concatenate([b[:, :2]+i*front+j*side for i in (-1, 1) for j in (-1, 1)])
    at = c[((points[:, None]-c[None, :61, :2])**2).sum(-1).argmin(1)]
    dx, dy = (points-at[:, :2]).T
    offset = c[30, 0]*c[30, 3]-c[30, 1]*c[30, 2]
    width = c[30, 5]
    sample = dict(offset=float(offset), width=float(width), speed=float(speed), cap=float(c[30, 15]),
                  outside=bool((np.abs(dy*at[:, 2]-dx*at[:, 3]) > at[:, 5]/2).any()),
                  clear=bool(line >= 1e4 and not obs["agents"][:, -1, 6].any()),
                  delta=int(delta), remaining=float(remaining))
    if delta and 0 <= remaining <= 250:
        corridor = torch.from_numpy(c).expand(len(paths), -1, -1)
        request = lane_lever(torch.from_numpy(paths), corridor, torch.zeros(len(paths)))
        directed = request == np.sign(delta)
        valid = directed & v4.predicted_safe(torch.from_numpy(features))
        sample.update(directed=bool(directed.any()), available=bool(valid.any()),
                      selected=bool(choice >= 0 and valid[choice]))
    return sample


class Episode:
    """장면 저장·교사 채점은 계획에서 명시한 경우에만 실행한다."""

    def __init__(self, run, folder, audit, hybrid, stack, architecture):
        self.run, self.folder = run, folder
        self.hybrid = hybrid
        self.architecture = architecture
        self.branch = "v3-hybrid" if hybrid else "v3-raw"
        self.start = time.time()
        folder.mkdir()
        self.log = stack.enter_context(gzip.open(folder/"neural.jsonl.gz", "xt", compresslevel=3, encoding="utf8"))
        self.dump = None
        if run.get("dump"):
            self.dump = stack.enter_context(gzip.open(folder/"policy_scenes.jsonl.gz", "xt", compresslevel=3, encoding="utf8"))
        self.previous = None
        self.decoder = None
        if audit:
            from traj.v3_teacher import CoupledDecoder
            self.decoder = CoupledDecoder()
        self.first_ms = self.total_ms = self.max_ms = 0.
        self.off = False
        self.edges = self.all_zero = 0
        self.speed_samples = self.above_cap = self.above_cruise = 0
        self.posted_samples = self.above_posted = 0
        self.cruise_excess = self.peak_cruise_excess = 0.
        self.dropped = np.zeros(4, np.int64)

    def record(self, pool, actions, i, observe_ms, infer_ms, diagnostics, packed):
        info, row = pool.details[i], pool.rows[i]
        elapsed = observe_ms+infer_ms
        if not self.first_ms:
            self.first_ms = elapsed
        self.total_ms += elapsed
        self.max_ms = max(self.max_ms, elapsed)
        stats = actions.metrics(info.ids, i, self.hybrid, observe_ms, infer_ms, self.architecture)
        mask = actions.zero_mask[i]
        edge = info.measured_edge
        # The configured cruise target may differ from the posted speed.
        # Compare observations before deceleration relief, also in summary-only runs.
        if packed.size == v3_obs.DRIVING_WIDTH:
            speed = row.v
            posted = float(packed[v3_obs.WIDTH+v3_obs.CRUISE["speeds"]])
            if posted > 0:
                self.posted_samples += 1
                self.above_posted += int(speed > posted)
            self.speed_samples += 1
            self.above_cap += int(speed > v3_obs.views(packed)["corridor"][30, 15])
            excess = max(0., speed-float(packed[v3_obs.WIDTH]))
            self.above_cruise += int(excess > 0.)
            self.cruise_excess += excess
            self.peak_cruise_excess = max(self.peak_cruise_excess, excess)
        if self.dump or self.decoder:
            s = scenes.finite_scene(pool.scene(row.slot))
            traj = actions.traj[i]
            if self.decoder:
                from mppi import road
                from traj import v3_teacher, v3_driver
                w = v3_teacher.observe(self.decoder, s)
                commands = actions.commands[i]
                if not 0 < row.t-row.previous_time <= 2.:
                    self.previous = None
                labels = v3_teacher.evaluate(self.decoder, s, w, commands, self.previous)
                stats.update(v3_driver.audit_metrics(w, labels, traj, stats["choice"]))
                self.previous = row.t, road.to_world(s["pose"], traj[:, :2])
                edge = v3_driver.measured_edge(s, w)
            if self.dump:
                obs, paths, features = diagnostics
                stats["driving"] = driving_sample(v3_obs.views(obs[i]), paths[i], features[i], actions.choice[i])
                answer = actions.answer(s, i)
                answer.update(branch=self.branch, solve_ms=elapsed)
                # Keep counterfactual diagnostics out of the scene consumed by the policy.
                candidates = dict(choice=int(actions.choice[i]), terms=actions.heads[i].tolist(),
                                  first_command=actions.commands[i, :, 0].tolist(), edge_m=features[i, :, 5].tolist())
                self.dump.write(_line(dict(scene=s, answer=answer, candidates=candidates)))
        self.edges += int(edge > .05 and not self.off)
        self.off = edge > .05
        self.all_zero += int(actions.all_zero[i])
        self.dropped += np.count_nonzero(mask[:, None] & (1, 2, 4, 8), axis=0)
        self.log.write(_line(dict(stats, t=row.t, measured_edge_m=edge)))

    def finish(self, width):
        self.log.close()
        if self.dump:
            self.dump.close()
        m = CB.episode_metrics(self.folder)
        m["execution"].update(engine="city_vec", batch_size=width, branch=self.branch, architecture=self.architecture)
        m["phase_ms"]["policy_first"] = self.first_ms
        m["policy"].update(command=self.branch, ms=self.total_ms, max_ms=self.max_ms, timing="batch",
                           all_zero=self.all_zero, zero_mask=self.dropped.tolist(), edge_events_5cm=self.edges)
        if self.speed_samples:
            m["policy"]["speed_samples"] = dict(total=self.speed_samples, above_cap=self.above_cap,
                                                posted_samples=self.posted_samples, above_posted=self.above_posted,
                                                above_cruise=self.above_cruise,
                                                mean_positive_mps=self.cruise_excess/self.speed_samples,
                                                peak_mps=self.peak_cruise_excess)
        (self.folder/"metrics.json").write_text(json.dumps(m, ensure_ascii=False, indent=2)+"\n", encoding="utf8")
        return m


class Group:
    """한 모델과 한 채점 방식의 독립 환경 풀. GPU 응답을 기다리며 다른 풀의 세계를 진행할 수 있다."""

    def __init__(self, args, key, todo, stack, history):
        self.args, self.todo, self.stack, self.history = args, todo, stack, history
        model, self.hybrid, weight, self.audit = key
        self.out = Path(args.out).resolve()
        n = min(args.batch_size, len(todo))
        self.pool = stack.enter_context(CityVec(n, args.threads))
        self.net = V3Driver(model, batch_size=args.batch_size, hybrid=self.hybrid, value_weight=weight,
                            commands=self.audit or any(r.get("dump") for r in todo))
        if args.physics_oracle:
            if not getattr(self.net.net, "milestone_one", False):
                raise ValueError("Physics Oracle requires a milestone 1 checkpoint")
            self.net.net.oracle = True
        self.slots = {}
        self.pending = []
        self.timing = defaultdict(float)
        for i in range(n):
            self.start(i)

    def start(self, i):
        run = self.todo.popleft()
        d = self.out/run["name"]
        self.slots[i] = Episode(run, d, self.audit, self.hybrid, self.stack, self.net.architecture)
        self.pool.configure(i, [*run["args"], "--out", str(d)], hybrid=self.hybrid, game=self.args.game)

    def finish(self, i):
        episode = self.slots[i]
        m = episode.finish(self.net.size)
        elapsed = time.time()-episode.start
        zipped = cl.gzip_episode(episode.folder)
        r = episode.run
        CB.record_run(self.history, self.args, r, episode.start, 0)
        with (self.out/"run_times.jsonl").open("a", encoding="utf8") as fp:
            fp.write(_line(dict(name=r["name"], phase=1, start=episode.start, end=episode.start+elapsed,
                                wall_s=elapsed, jobs_at_start=self.pool.size, gzip_s=zipped, exit=0)))
        print(f'{r["name"]}  {m["end_reason"]}  {m["sim_s"]:.2f}초  {m["distance_m"]:.1f}m', flush=True)
        self.timing["sim_s"] += m["sim_s"]
        self.timing["steps"] += m["counts"]["control_steps"]
        del self.slots[i]

    def advance(self):
        pool, net = self.pool, self.net
        if self.pending:
            actions = net.collect()
            tx, gpu, rx = net.timings_ms()
            self.timing["gpu_s"] += gpu/1000
            self.timing["h2d_s"] += tx/1000
            self.timing["d2h_s"] += rx/1000
            diagnostics = None
            if any(self.slots[k].dump for k in self.pending):
                diagnostics = (net.rows, *(net.result[k][:len(self.pending)].detach().cpu().numpy()
                                           for k in ("paths", "features")))
            for i, slot in enumerate(self.pending):
                self.slots[slot].record(pool, actions, i, self.observe_ms, tx+gpu+rx, diagnostics, net.rows[i])
            start = time.perf_counter()
            actions.submit(pool)
            self.timing["submit_s"] += time.perf_counter()-start
            self.pending = []
        while self.slots:
            start = time.perf_counter()
            first = net.graph is None
            requested = net.request(pool)
            # 캡처와 지도 준비가 겹치는 첫 주기는 일반 주행 시간과 분리한다.
            self.timing["startup_s" if first else "step_s"] += time.perf_counter()-start
            # 한 슬롯이 끝나면 빈자리에 다음 주행을 넣고 요청을 다시 모은다.
            # 이미 응답을 기다리는 슬롯의 가상 시각은 이때 진행하지 않는다.
            refill = False
            for i in sorted(self.slots.keys()-set(requested)):
                self.finish(i)
                if self.todo:
                    self.start(i)
                    refill = True
            if refill:
                continue
            if not requested:
                break
            self.observe_ms = net.enqueue_pool(pool)*1000
            if self.args.input_stats:
                self.args.input_stats.add(net.rows[:pool.count])
            self.timing["pack_s"] += self.observe_ms/1000
            self.pending = requested
            self.timing["calls"] += len(requested)
            self.timing["batches"] += 1
            break
        return bool(self.pending)


@CB.batch_output
def run(args):
    runs = CB.development_runs(args)
    CB.check_run_names(runs)
    if args.case:
        runs = [r for r in runs if r.get("case") in args.case]
        if not runs:
            raise ValueError("해당 장면이 없습니다.")
    tasks = list(groups(args, runs).items())
    out = Path(args.out).resolve()
    if len({r["name"] for r in runs}) != len(runs):
        raise ValueError("계획에서 주행 이름이 중복됐습니다.")
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise ValueError("이전 결과가 없는 새 출력 폴더를 지정해 주세요.")
    plan = out/"plan.json"
    plan.write_text(json.dumps(dict(runs=runs), ensure_ascii=False, indent=2)+"\n", encoding="utf8")
    history = CB.start_history(runs)
    args.input_stats = None
    if getattr(args, "compare_inputs", None):
        from observation_stats import ObservationStats
        args.input_stats = ObservationStats()
    torch.set_num_threads(1)
    start = time.perf_counter()
    results = []
    memory = []
    # 동시에 유지하는 모델 수를 제한하고 각 풀을 순서대로 순회한다.
    for j in range(0, len(tasks), 2):
        with ExitStack() as stack:
            pools = []
            try:
                for key, todo in tasks[j:j+2]:
                    pools.append(Group(args, key, todo, stack, history))
                active = pools
                iteration = 0
                while active:
                    active = [group for group in active if group.advance()]
                    iteration += 1
                    if iteration == 1 or iteration % 250 == 0 or not active:
                        memory.append(dict(t=time.perf_counter()-start, calls=sum(g.timing["calls"] for g in pools),
                                           allocated_mib=torch.cuda.memory_allocated()/2**20,
                                           reserved_mib=torch.cuda.memory_reserved()/2**20))
                for group in pools:
                    results.append(dict(hybrid=group.hybrid, batch_size=group.net.size, capture_s=group.net.capture_s,
                                        **group.timing))
                del group
            except BaseException:
                for group in pools:
                    for episode in group.slots.values():
                        CB.record_run(history, args, episode.run, episode.start, 1, failed=True)
                raise
    elapsed = time.perf_counter()-start
    report = dict(elapsed_s=elapsed, gpu=torch.cuda.get_device_name(), groups=results, memory=memory,
                  scenes_per_s=sum(g["calls"] for g in results)/elapsed,
                  realtime=sum(g["sim_s"] for g in results)/elapsed,
                  allocated_mib=torch.cuda.max_memory_allocated()/2**20,
                  reserved_mib=torch.cuda.max_memory_reserved()/2**20)
    (out/"profile.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf8")
    print(f'{len(runs)}편  {elapsed:.2f}초  초당 {report["scenes_per_s"]:.1f}장면  실시간의 {report["realtime"]:.2f}배')
    cl.summary(argparse.Namespace(out=out, plan=plan, route_root=CB.ROOT, baseline="teacher"))
    if args.input_stats:
        from observation_stats import recorded
        report = dict(sil=args.input_stats.summary(), game=recorded(args.compare_inputs))
        with (out/"inputs.json").open("x", encoding="utf8") as fp:
            json.dump(report, fp, allow_nan=False, indent=2)
    print(f"워크벤치 기록  {history.path}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--batch-size", type=int, choices=(1, 4, 8, 16, 32), default=16)
    parser.add_argument("--threads", type=int)
    parser.add_argument("--game", default=CB.DEFAULT_GAME)
    parser.add_argument("--ets2-parity", action="store_true")
    parser.add_argument("--model", help="계획의 모델을 지정한 개발용 체크포인트로 교체한다.")
    parser.add_argument("--mode", choices=("raw", "hybrid"), help="생략하면 계획의 채점 방식을 유지한다.")
    parser.add_argument("--case", action="append")
    parser.add_argument("--summary-only", action="store_true")
    parser.add_argument("--compare-inputs", type=Path, help="녹화한 신경망 기록(JSONL.gz)와 SIL의 패커 채널별 분포를 inputs.json에 저장")
    parser.add_argument("--physics-oracle", action="store_true", help="V4 빈 도로 예측 물리 진단")
    args = parser.parse_args(argv)
    run(args)


if __name__ == "__main__":
    main()
