"""Build the local catalogue from study outputs and the implementation in this checkout."""
import csv
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SIM_OUT = ROOT/'apps/sim/out'
OUT = SIM_OUT/'verification'
PROCESS = {'creationflags': getattr(subprocess, 'CREATE_NO_WINDOW', 0), 'timeout': 15}
items = []
results = {}
inputs = set()


def watch(path):
    inputs.add(ROOT/path)
    return ROOT/path


def rows(path):
    with watch(path).open(encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f)
        records = list(reader)
        if not reader.fieldnames or (records and None in records[-1].values()):
            raise ValueError(f'{path.name} · CSV 기록 중 또는 불완전한 행')
        return records


def add(group, name, kind, text='', *features, files=None):
    item = dict(group=group, name=name, kind=kind, text=text, features=features,
                files={label: watch(path) for label, path in (files or {}).items()})
    items.append(item)
    return item


def parking():
    study = Path('research/yard_parking')
    test = Path('tests/yard_parking_test.cpp')
    yard = watch(SIM_OUT/'yard-study')
    for result in (ROOT/study/'out/current.csv', ROOT/study/'out/repeat.csv', *sorted(yard.rglob('parking.csv'))):
        if watch(result).is_file():
            yard_results(result, study, test)
    if not any(i['group'] == '후진 주차' for i in items):
        add('후진 주차','트레일러 주차','결과 없음', '', '자동주차',
            files={'시나리오 준비와 실행':study/'README.md', '시험 코드':test})


def yard_results(result, study, test):
    for r in reversed(rows(result)):
        if r['mode'] != 'park':
            continue
        yard, spot = r['yard'], int(r['spot'])
        scenario = study/'out/scen'/(yard+'.json')
        prefix = f"{yard}__park_{spot}__{r['variant']}__"
        folder = result.with_suffix('') if result.name == 'repeat.csv' else result.parent
        trace = folder/(prefix+'run.csv')
        plan = folder/(prefix+'plans.csv')
        sc = json.loads(watch(scenario).read_text(encoding='utf8')) if (ROOT/scenario).is_file() else None
        name = sc['city'].title()+' · '+sc['company'].title() if sc else yard
        b = next((x for x in sc['spots'] if x['index']==spot), None) if sc else None
        label = f"{name} · {spot}번 ({r['difficulty']})"
        if result.parent != SIM_OUT/'yard-study':
            label += ' / '+result.relative_to(ROOT).as_posix()+' / '+r['variant']
        entry = add('후진 주차', label, '폐루프 시험', '', '자동주차','트레일러 굴절기하','경로 추종',
                    files={'결과 CSV':result,'주행':trace,'계획':plan,'야드':scenario,'판정 코드':test,
                           '연구 문서':study/'README.md','계측':'apps/sysid/README.md'})
        entry['_parking'] = r, sc, b, result, trace, plan


def roads(plan, *, campaign=False):
    import gzip
    groups = {}
    recipe = json.loads(watch(plan).read_text(encoding='utf8'))
    for case in recipe['runs']:
        groups.setdefault((case['strip'],case.get('study')), []).append(case)
    if campaign:
        folders = [ROOT/plan.with_suffix('')]
    else:
        interactive = watch(SIM_OUT/'interactive')
        folders = [p for p in sorted(interactive.glob('*')) if p.is_dir()]
    for (strip, study_id), cases in groups.items():
        study = recipe.get('studies', {}).get(study_id, {})
        runs = []
        for r in cases:
            candidates = [folder/r['name'] for folder in folders]
            available = [d for d in candidates if watch(d/'metrics.json').is_file()]
            if not available:
                runs.append((r, None, [], None))
            for d in available:
                m = json.loads((d/'metrics.json').read_text())
                episode = d/'episode.jsonl.gz'
                samples = []
                runs.append((r, m, samples, d))
                if watch(episode).exists():
                    with gzip.open(episode) as f:
                        for line in f:
                            frame = json.loads(line)
                            samples.append((frame['t'], frame['ego'][3]*3.6))
        label = strip
        if campaign:
            label = f'{plan.parent.name} / {plan.stem} / {strip}'
        if find(label):
            label += ' / '+str(study_id)
        group = '정책 평가' if campaign else '교통 상호작용'
        item = add(group, label, '주행 기록' if any(m for _,m,_,_ in runs) else '실행 계획', '', '교통 실험',
                   files={'실행 계획':plan, '실행기':'apps/sim/python/closed_loop.py',
                          '정책':'apps/sim/python/traj_policy.py', '차량 제어':'apps/sim/src/city/city_sim.cpp',
                          '연구 문서':'docs/learning/56_interactive_policy.md'})
        item['_traffic'] = study, runs, ROOT/plan
        if study.get('question'):
            claim = find(study['question']) or add('연구 질문',study['question'],'연구 질문',
                        study.get('purpose',''),'학습 정책',files={'실행 계획':plan})
            connect(claim,item,'조건별 실행과 관찰')
        if study.get('related'):
            item['related_test'] = study['related']


def registered_sources(build, test, entry):
    """Follow direct CMake declarations only when the registered executable agrees."""
    import re
    cmake = build.parent/'CMakeLists.txt'
    if not cmake.exists() or not test.get('command'):
        return
    text = cmake.read_text(encoding='utf8')
    target = Path(test['command'][0]).stem
    if not re.search(r'(?im)^\s*add_test\(NAME\s+'+re.escape(test['name'])+r'\s+COMMAND\s+'+re.escape(target)+r'(?=\s|\))',text):
        return
    decl = re.search(r'(?im)^\s*add_executable\('+re.escape(target)+r'\s+([^)]+)\)',text)
    if not decl:
        return
    for part in decl[1].split():
        part = part.strip('"').replace('${ROOT}',ROOT.as_posix())
        src = (build.parent/part).resolve()
        if src.is_relative_to(ROOT):
            connect(entry,find(src.relative_to(ROOT).as_posix()),'빌드에 포함된 시험 소스',related=True)


def discover():
    import shutil
    names = subprocess.check_output(['git','ls-files','-co','--exclude-standard','-z'],cwd=ROOT, **PROCESS).decode().split('\0')
    for name in sorted(set(names)):
        path = Path(name)
        if path.suffix not in ('.py','.cpp','.cc','.cxx') or not (ROOT/path).is_file():
            continue
        if not (path.stem.startswith('test_') or path.stem.endswith('_test') or
                any(x in ('test','tests') for x in path.parts[:-1])):
            continue
        kind = 'ROS 2' if name.startswith('ros2/') else 'Python' if path.suffix=='.py' else 'C++'
        add('테스트 소스 후보', name, kind, files={'시험 소스': path})
    exe = ROOT/'.pixi/envs/default/Library/bin/ctest.exe'
    tool = str(exe) if exe.exists() else shutil.which('ctest')
    for folder in ('tests/build','apps/sim/build'):
        build = ROOT/folder
        watch(build/'CTestTestfile.cmake')
        if not tool or not (build/'CTestTestfile.cmake').exists():
            continue
        inventory = json.loads(subprocess.check_output([tool,'--show-only=json-v1'],cwd=build, **PROCESS))
        for t in inventory['tests']:
            cmd = subprocess.list2cmdline(t.get('command', []))
            entry = add('CTest 등록', folder+' / '+t['name'], 'CTest', cmd,
                        files={'빌드 설정': build.parent/'CMakeLists.txt'})
            entry['_history'] = results.get((t['name'], t['name']), [])
            for prop in t.get('properties', []):
                if prop['name'] == 'LABELS':
                    for label in prop['value']:
                        if label.startswith('REQ-'):
                            connect(find(label), entry, '직접 검사')
            registered_sources(build,t,entry)


def connect(left, right, role, *, related=False):
    """Store each link once at the point where its scope is known."""
    if left and right:
        left.setdefault('links', []).append([role, right['name'], related])


def read_results():
    from xml.etree import ElementTree
    from collections import defaultdict
    results = defaultdict(list)
    for path in sorted(OUT.glob('*.xml')):
        try:
            root = ElementTree.parse(watch(path)).getroot()
        except ElementTree.ParseError as error:
            raise ValueError(f'{path.name} · {error}') from error
        for suite in root.iter('testsuite'):
            for test in suite.findall('testcase'):
                key = (test.get('classname'), test.get('name'))
                stamp = test.get('timestamp') or suite.get('timestamp') or root.get('timestamp', '')
                issue = test.find('failure')
                if issue is None:
                    issue = test.find('error')
                if issue is not None:
                    status = '실패'
                elif test.find('skipped') is not None or test.get('status') in ('notrun','disabled'):
                    status = '건너뜀'
                else:
                    status = '통과'
                log = issue.get('message') if issue is not None else test.findtext('system-out')
                results[key].append((stamp, path, status, log))
    return results


def find(name):
    return next((r for r in items if r['name']==name), None)


def locked_evaluation():
    root = watch('apps/learn/runs/v3-stage12-locked')
    criterion = find('REQ-ETS-EDGE')
    for summary in sorted(root.glob('*/summary.json')):
        folder = summary.parent
        footprint = watch(folder/'footprint.json')
        if not footprint.is_file():
            continue
        records = json.loads(watch(summary).read_text(encoding='utf8'))['rows']
        edges = json.loads(footprint.read_text(encoding='utf8'))['runs']
        plan = watch(root/('teacher-combined.json' if folder.name == 'v3-teacher' else folder.name+'.json'))
        paths = {r['name']: ROOT/r['dir'] for r in json.loads(plan.read_text(encoding='utf8'))['runs']
                 if r.get('dir')} if plan.is_file() else {}
        raw = folder.name == 'v3-raw'
        if raw and criterion and records and all(r['base'] in edges for r in records):
            counts = [len(edges[r['base']]['segments']) for r in records]
            criterion['_note'] = f'RAW {len(counts)}주행 중 {sum(n > 0 for n in counts)}주행 이탈 · {sum(counts)}개 구간'
        for record in records:
            name = record['name']
            directory = paths.get(name, folder/name)
            item = add('Stage 1~2 공식 평가', name, 'Locked Held-Out Test', '', '학습 정책',
                       files={'평가 기록':'docs/learning/README.md', '평가 계획':plan,
                              '결과 집계':summary, '차체 경계':footprint, '주행 결과':directory/'metrics.json'})
            item['_locked'] = record, edges.get(record['base']), folder.name
            connect(criterion, item, '진급 평가' if raw else '비교 정책', related=not raw)


def traceability():
    yard = 'tests/yard_parking_test.cpp'
    fixture = find('tests/build / yard_parking')
    control = 'ros2/src/ets2_autonomy/src/control/'
    planner = 'ros2/src/ets2_autonomy/src/planning/yard_planner.cpp'
    study = 'research/yard_parking/README.md'

    shared = add('내부 판정', '트레일러 후단을 목표 자세에 정렬', '판정 기준', '', '자동주차',
                 files={'판정 코드':yard, '굴절기하':control+'rig_model.hpp', '연구 문서':study})
    shared['modules'] = [control+'rig_model.hpp',control+'yard_follow.hpp']
    for item in items:
        if item['group'] == '후진 주차':
            connect(shared, item, '연구 야드 · --study')
        if item.get('related_test'):
            connect(find(item['related_test']), item, '관련 관찰', related=True)

    strict = add('내부 판정', '합성 야드의 엄격한 정렬 오차 검사', '추가 검사', '', '자동주차',
                 files={'검사 구현':yard, '빌드 설정':'tests/CMakeLists.txt'})
    limit = add('회귀 조건', '과도한 굴절 상태에서 후진 진입 방지', '회귀 시험', '', '트레일러 굴절기하',
                files={'시험 원본':yard, '계획기':planner, '차량 모델':control+'rig_model.hpp'})
    collision = add('회귀 조건', '건물 내부의 출발점과 목표점 거부', '경계 조건', '', '자동주차',
                    files={'시험 원본':yard, '계획기':planner})
    limit['modules'] = collision['modules'] = [planner]
    for claim in (shared, strict, limit, collision):
        connect(claim, fixture, '합성 야드 · --fixture')
        connect(claim, find(yard), '시험 원본', related=True)

    rig = add('회귀 조건', '태그 액슬 위치에 맞는 트레일러 모델 선택', '기록 재현', '',
              '트레일러 굴절기하', '경로 추종',
              files={'시험 원본':'tests/yard_rig_lift_test.cpp', '입력':'tests/fixtures/yard_tag_lowered.json',
                     '입력 추출':'tests/fixtures/make_yard_tag_lowered.py'})
    session = add('회귀 조건', '진행 방향에 따른 굴절각 제한 전환', '상태 전이', '',
                  '트레일러 굴절기하', '자동주차', files={'시험 원본':'tests/yard_session_test.cpp'})
    couple = add('내부 판정', '연결 계획 끝점의 킹핀 정렬', '합성 야드', '', '트레일러 연결',
                 files={'시험 원본':'tests/yard_couple_test.cpp', '관측 근거':'research/job_target/README.md'})
    for claim, name, module in [(rig,'yard_rig_lift',control+'rig_model.hpp'),
                                (session,'yard_session',control+'maneuver.hpp'),
                                (couple,'yard_couple',planner)]:
        claim['modules'] = [module]
        connect(claim, find('tests/build / '+name), '직접 검사')
    connect(rig, limit, '관련 회귀', related=True)
    connect(limit, session, '계획과 추종', related=True)


def scope_notes(path, doc, fallback):
    """Read explicit source links in ordinary test documentation."""
    import re
    lines = doc.strip().splitlines()
    title = lines[0] if lines else fallback
    modules, features, files = [], [], {}
    for label, href in re.findall(r'\[([^\]]+)\]\(([^)]+)\)', doc):
        if href.startswith('https://'):
            continue
        target = (ROOT/path.parent/href).resolve()
        if not target.is_relative_to(ROOT) or not target.is_file():
            continue
        relative = target.relative_to(ROOT).as_posix()
        if 'tests' in target.relative_to(ROOT).parts:
            files[label] = target
        elif target.suffix in ('.py','.hpp','.cpp','.h'):
            modules.append(relative)
            features.append(label)
        else:
            files[label] = target
    text = ' '.join(line for line in lines[1:] if not line.startswith('['))
    return title, text, modules, list(dict.fromkeys(features)), files


def requirements():
    """Read REQ sections independently of test discovery."""
    import re
    docs = watch('docs')
    for path in sorted(docs.rglob('*.md')):
        text = watch(path).read_text(encoding='utf-8-sig')
        for section in re.split(r'^#{1,6} +', text, flags=re.M)[1:]:
            key, _, body = section.partition('\n')
            if not key.startswith('REQ-'):
                continue
            key = key.strip()
            if find(key):
                raise ValueError(f'{key} · 요구사항 ID 중복 · {path.name}')
            title, _, modules, features, refs = scope_notes(path, body, key)
            paragraphs = body.strip().split('\n\n')[1:]
            description = next((p for p in paragraphs if not p.startswith('[')), '')
            description = description.replace('`', '').replace('**', '')
            item = add('요구사항', key, '프로젝트 요구사항', description, *features,
                       files={'요구사항 원문':path, **refs})
            item['title'] = title
            item['modules'] = modules


def engineering():
    """Discover GoogleTest targets from the package, with optional Doxygen group notes."""
    import re
    package = Path('ros2/src/ets2_autonomy')
    cmake = package/'CMakeLists.txt'
    declarations = watch(cmake).read_text(encoding='utf8')
    for block in re.findall(r'ament_add_gtest\(([^)]+)\)',declarations):
        exe,*args = block.split()
        for arg in args:
            path = package/arg
            if not arg.endswith('.cpp') or not (ROOT/path).is_file():
                continue
            code = (ROOT/path).read_text(encoding='utf8')
            notes = {}
            for section in code.split('/// @defgroup ')[1:]:
                heading, _, rest = section.partition('\n')
                group, _, title = heading.partition(' ')
                documentation = [title]
                for line in rest.splitlines():
                    if not line.startswith('///'):
                        break
                    documentation.append(line[3:].strip())
                notes[group] = scope_notes(path,'\n'.join(documentation),group)
            groups = {}
            for match in re.finditer(r'^TEST(?:_F)?\(\s*(\w+)\s*,\s*(\w+)\s*\)\s*\{.*?^\}',code,re.M|re.S):
                suite, case = match.groups()
                name = suite+'.'+case
                if find(name):
                    continue
                title, text, modules, features, files = notes.get(suite,(suite,'',[],[],{}))
                if modules and suite not in groups:
                    scope = add('시험 범위',title,'제어 시험',text,*features,files={'시험 원본':path, '빌드 설정':cmake, **files})
                    scope['modules'] = modules
                    groups[suite] = scope
                comments = []
                for line in reversed(code[:match.start()].splitlines()):
                    if not line.startswith('/// '):
                        break
                    comments.append(line[4:])
                comments.reverse()
                if not modules and (suite,case) not in results and not comments:
                    continue
                command = 'ros2/build/ets2_autonomy/'+exe+'.exe --gtest_filter='+name
                if 'ETS2_REPLAY_LANE' in match[0]:
                    command = "$env:ETS2_REPLAY_LANE=(Resolve-Path bridge/recordings/gt-path/current-lane.json).Path\n"+command
                if 'SLOW_TEST_OR_SKIP()' in match[0]:
                    command = "$env:ETS2_SLOW_TESTS='1'\n"+command
                note = next((line[7:] for line in comments if line.startswith('@brief ')), '')
                check = add('검사 구현',name,'GoogleTest',command+'\n\n'+match[0],*features,
                            files={'시험 소스':path})
                check['_history'] = results.get((suite, case), [])
                check['_note'] = note
                connect(check,find(path.as_posix()),'시험 파일')
                if not modules:
                    title, description, impl, labels, docs = scope_notes(path, '\n'.join(comments), name)
                    if impl:
                        requirement = add('내부 판정',title,'통합 시험',description,*labels,files={'시험 원본':path, **docs})
                        requirement['modules'] = impl
                        connect(requirement,check,'직접 검사')
                connect(groups.get(suite),check,'시험 스위트')


def impact():
    files = sorted({m for r in items for m in r.get("modules", [])})
    if not files:
        return
    changes = subprocess.check_output(
        ["git","--no-optional-locks","status","--porcelain=v1","--no-renames","--untracked-files=all","-z","--",*files],
        cwd=ROOT, **PROCESS).decode().split("\0")
    changed = {row[3:] for row in changes if row}
    for path in files:
        module = add('구현 파일', path, '변경 영향', files={'구현 열기': path})
        module['changed'] = path in changed
        for entry in items:
            if path in entry.get('modules',[]):
                connect(entry,module,'관련 구현',related=True)


def collect():
    global items, results, inputs
    items, inputs = [], {OUT, ROOT/'tests', ROOT/'ros2/src', ROOT/'.git/HEAD'}
    results = read_results()
    requirements()
    parking()
    locked_evaluation()
    plan = Path('apps/sim/viewer/traffic.json')
    if watch(plan).is_file():
        roads(plan)
    runs = watch('apps/learn/runs')
    for recipe in sorted(runs.glob('*/traffic-*.json')):
        roads(recipe.relative_to(ROOT), campaign=True)
    discover()
    engineering()
    traceability()
    impact()
    return items, inputs
