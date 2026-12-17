"""One workbench session. The parent owns this process and its children in a Windows job."""
import json
from pathlib import Path
import subprocess
import sys
import time

from closed_loop import CB, MppiWorkers, Providers, PY, ROOT, gzip_episode, parity_args, policy_command, repo_commit
from catalog.development import read_plan

sys.path.insert(0, str(ROOT/'apps/sim'))
from viewer.frames import ADVANCE, READY, SKIPPED, Stream


def serve(channel):
    exe = ROOT/'apps/sim/build/sim_city.exe'
    provider = CB.DEFAULT_PROVIDER.resolve()
    flags = subprocess.BELOW_NORMAL_PRIORITY_CLASS | subprocess.CREATE_NO_WINDOW
    stream = Stream(channel)
    workers = providers = None
    # No child may start before the parent assigns the job and sends a plan.
    for request in sys.stdin:
        plan = Path(json.loads(request))
        runs = read_plan(plan)['runs']
        CB.check_run_names(runs)
        out = plan.parent
        if workers is None:
            providers = Providers(str(provider), CB.DEFAULT_GAME, ROOT, out, flags)
            workers = MppiWorkers(ROOT, out, flags)
        workers.out = providers.out = out
        common = ['--provider', str(provider), '--game', str(CB.DEFAULT_GAME), *(repo_commit(exe) or [])]

        def launch(index):
            run = runs[index]
            if run['policy'] != 'v3':
                raise ValueError('V3 정책만 관찰할 수 있습니다.')
            name = run['name']
            folder = out/name
            folder.mkdir()
            command = policy_command(run, out, PY) + ' --view gui --view-channel ' + channel
            policy = workers.command(0, run, command)
            if not policy.startswith('pipe:'):
                raise ValueError('개별 로그나 샘플 파이프를 지정한 정책은 상주 실행할 수 없습니다.')
            args = [exe, *parity_args(run['args']), *common, '--out', folder, '--provider-pipe', providers.pipe(index % 2),
                    '--no-samples', '--traj-policy', policy]
            started = time.time()
            log = out/(name+'.log')
            with log.open('w') as output:
                sim = subprocess.Popen(args, stdout=output, stderr=subprocess.STDOUT,
                                       env=CB._env(), creationflags=flags)
            return sim, started, log

        pending = None
        for index, run in enumerate(runs):
            name = run['name']
            folder = out/name
            stream.data[ADVANCE] = 0
            print(index, flush=True)
            sim, started, log = pending or launch(index)
            pending = None
            # A second provider can prepare the next map independently. Its simulator
            # waits at the first policy request until the previous episode closes.
            more = index+1 < len(runs) and workers.key(run) == workers.key(runs[index+1])
            while sim.poll() is None:
                if more and pending is None and stream.data[READY]:
                    pending = launch(index+1)
                if workers.died(0, sim):
                    raise RuntimeError(f'정책 워커 종료 · {out / "mppi-slot0.log"}')
                try:
                    sim.wait(timeout=.05)
                except subprocess.TimeoutExpired:
                    pass
            skipped = stream.data[ADVANCE] == SKIPPED
            if not skipped and (sim.returncode or CB.episode_metrics(folder) is None):
                raise RuntimeError(f'시뮬레이터 오류 · {log}')
            end = time.time()
            record = dict(name=name, phase=run.get('phase', 1), start=started, end=end, wall_s=end-started,
                          jobs_at_start=1, exit=sim.returncode, skipped=skipped, gzip_s=gzip_episode(folder))
            with (out/'run_times.jsonl').open('a', encoding='utf8') as times:
                print(json.dumps(record), file=times)
        # Keep one provider warm between selections, release the extra map.
        providers.stop(1)
        print('done', flush=True)


if __name__ == '__main__':
    serve(sys.argv[1])
