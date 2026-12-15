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
            raise ValueError(f'{path.name} / CSV 기록 중 또는 불완전한 행')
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
        name = sc['city'].title()+' / '+sc['company'].title() if sc else yard
        b = next((x for x in sc['spots'] if x['index']==spot), None) if sc else None
        label = f"{name} / {spot}번 ({r['difficulty']})"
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
    summaries = {}
    for folder in folders:
        summary = watch(folder/'summary.json')
        if summary.is_file():
            data = json.loads(summary.read_text(encoding='utf8'))
            summaries[folder] = {r['name']:r for r in data['rows']}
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
        group = '교통 상황별 주행 비교' if campaign else '주변 차량에 따른 반응'
        item = add(group, label, '주행 기록' if any(m for _,m,_,_ in runs) else '실행 계획', '', '교통 실험',
                   files={'실행 계획':plan, '실행기':'apps/sim/python/closed_loop.py',
                          '정책':'apps/sim/python/traj_policy.py', '차량 제어':'apps/sim/src/city/city_sim.cpp',
                          '연구 문서':'docs/learning/56_interactive_policy.md'})
        item['_traffic'] = study, runs, ROOT/plan, summaries
        if study.get('question'):
            claim = find(study['question']) or add('연구 질문',study['question'],'연구 질문',
                        study.get('purpose',''),'학습 정책',files={'실행 계획':plan})
            connect(claim,item,'조건별 실행과 관찰')
        if study.get('related'):
            item['related'] = study['related']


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


def linked_requirements(path, note):
    import re
    for level, href, anchor in re.findall(r'\[([^]]+)\]\(([^()#]+)#(req-[\w-]+)\)', note):
        req = find(anchor.upper())
        if req and req['group'] == '요구사항' and req['files']['요구사항 원문'] == (ROOT/path.parent/href).resolve():
            yield req, level


def python_cases(sources):
    import ast
    for module, source in sources.items():
        path = source['files']['시험 소스']
        code = watch(path).read_text(encoding='utf-8-sig')
        if '#req-' not in code:
            continue
        for node in ast.parse(code).body:
            methods = node.body if isinstance(node, ast.ClassDef) else [node]
            classname = module+'.'+node.name if isinstance(node, ast.ClassDef) else module
            for method in methods:
                if not isinstance(method, (ast.FunctionDef, ast.AsyncFunctionDef)) or not method.name.startswith('test_'):
                    continue
                note = ast.get_docstring(method) or ''
                links = list(linked_requirements(path, note))
                if not links:
                    continue
                target = source['name']+'::'+(node.name+'::' if method != node else '')+method.name
                tool = 'learn' if target.startswith('apps/learn/') else 'python'
                name = classname+'.'+method.name
                check = add('검사 구현',name,'pytest',f'pixi run verify {tool} {target}\n\n{ast.get_source_segment(code,method)}',
                            files=source['files'])
                check['title'] = note.splitlines()[0]
                check['_history'] = results.get((classname, method.name), [])
                check['_run'] = (tool, target)
                connect(check, source, '시험 파일')
                for req, level in links:
                    connect(req, check, level)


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
    # Pytest's rootdir is the checkout, so the class name includes the source module.
    sources = {Path(i['name']).with_suffix('').as_posix().replace('/', '.'): i
               for i in items if i['group'] == '테스트 소스 후보' and i['kind'] == 'Python'}
    python_cases(sources)
    collections = {}
    for (classname, test), history in results.items():
        module = classname or test
        source = sources.get(module) or sources.get(module.rpartition('.')[0])
        if not source:
            continue
        if not classname:
            continue
        if ('', module.rpartition('.')[0]) in results or ('', module) in results:
            for stamp, path, *_ in history:
                collections.setdefault(source['name'], {})[path] = (stamp, path, '수집 완료', '')
        name = f'{classname}.{test}'
        if find(name):
            continue
        entry = add('검사 구현',name,'pytest',files=source['files'])
        entry['_history'] = history
        connect(entry,source,'시험 파일')
    for module, source in sources.items():
        if errors := results.get(('', module)):
            source['_history'] = errors + list(collections.get(source['name'], {}).values())
            source['_note'] = 'Python 시험 수집 이력'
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
            entry['_run'] = ('city' if folder == 'apps/sim/build' else 'portable', t['name'])
            for prop in t.get('properties', []):
                if prop['name'] == 'LABELS':
                    level = next((v for v in prop['value'] if v in LEVELS), '직접 검사')
                    if any(v.startswith('REQ-') for v in prop['value']):
                        titles = [v for v in prop['value'] if v not in LEVELS and not v.startswith('REQ-')]
                        if titles:
                            entry['title'] = ', '.join(titles)
                    for label in prop['value']:
                        if label.startswith('REQ-'):
                            connect(find(label), entry, level)
            registered_sources(build,t,entry)


def connect(left, right, role, *, related=False):
    """Store each link once at the point where its scope is known."""
    if left and right:
        left.setdefault('links', []).append([role, right['name'], related])


LEVELS = ('단위 시험', '구성요소 시험', '통합 시험', '시스템 시험')
UNITS = {'ms':'ms', 'mib':'MiB', 'm':'m', 'pct':'%', 'hz':'Hz', 's':'s', 'count':'건'}
CASE_ATTRIBUTES = {'name','classname','time','timestamp','file','line','status','result',
                   'type_param','value_param','assertions','class','id','duration'}


def measurements(test):
    # GoogleTest can put RecordProperty on the testcase itself.
    values = {k:v for k,v in test.attrib.items() if k not in CASE_ATTRIBUTES}
    for prop in test.findall('properties/property'):
        if name := prop.get('name'):
            values[name] = prop.get('value', prop.text)
    for name, raw in values.items():
        try:
            value = float(raw)
        except (ValueError, TypeError):
            continue
        yield name, value, UNITS.get(name.rpartition('_')[2].lower(), '')


def measurement_delta(old, value):
    try:
        return f"{float(str(value).strip('≈ '))-float(str(old).strip('≈ ')):+.6g}"
    except (ValueError, TypeError):
        return ''


def read_results():
    from xml.etree import ElementTree
    from collections import defaultdict
    results = defaultdict(list)
    ros = watch('ros2/build/ets2_autonomy/test_results/ets2_autonomy')
    for path in sorted([*OUT.glob('*.xml'), *ros.glob('*.gtest.xml')]):
        try:
            root = ElementTree.parse(watch(path)).getroot()
        except ElementTree.ParseError as error:
            raise ValueError(f'{path.name} / {error}') from error
        for suite in root.iter('testsuite'):
            for test in suite.findall('testcase'):
                classname = test.get('classname','').removeprefix('ets2_autonomy.')
                key = (classname, test.get('name'))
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
                log = (issue.text or issue.get('message')) if issue is not None else test.findtext('system-out')
                results[key].append((stamp, path, status, log, test.get('time'), key, list(measurements(test))))
    return results


def find(name):
    return next((r for r in items if r['name']==name), None)


def model_name(path):
    checkpoint = Path(path).parent
    return {('v3-road-v3', 'r0'): '빈 도로 학습 모델',
            ('v3-stage3', 'r0_s3'): '초기 교통 모델',
            ('v3-stage3-v2', 'r1_s3'): '두 번째 교통 모델',
            ('v3-stage3-v3', 'r1_s3'): '교통 상황 학습 모델'}.get(
                (checkpoint.parent.name, checkpoint.name), checkpoint.name)


def locked_evaluation(root):
    for summary in sorted(root.glob('*/summary.json')):
        folder = summary.parent
        plan = watch(folder.with_suffix('.json'))
        combined = watch(root/'teacher-combined.json')
        if folder.name == 'v3-teacher' and combined.is_file():
            plan = combined
        if not plan.is_file():
            continue
        runs = {r['name']:r for r in json.loads(plan.read_text(encoding='utf8'))['runs']}
        records = json.loads(watch(summary).read_text(encoding='utf8'))['rows']
        footprint = watch(folder/'footprint.json')
        edges = json.loads(footprint.read_text(encoding='utf8'))['runs'] if footprint.is_file() else {}
        batches = {}
        for record in records:
            name = record['name']
            run = runs[name]
            empty = '--no-traffic' in run['args']
            criterion = find('REQ-ETS-EDGE' if empty else 'REQ-ETS-TRAFFIC')
            policy = run['policy']
            if policy == 'v3':
                policy = 'v3-hybrid' if '--v3-hybrid' in run.get('mppi_args','').split() else 'v3-raw'
            raw = policy == 'v3-raw'
            directory = ROOT/run['dir'] if run.get('dir') else folder/name
            files = {'평가 기록':'docs/learning/README.md', '실행 계획':plan,
                     '결과 집계':summary, '주행 결과':directory/'metrics.json'}
            if footprint.is_file():
                files['차체 경계'] = footprint
            item = add('빈 도로 주행 비교' if empty else '교통 주행 평가',
                       root.name+'/'+name, '학습에서 제외한 경로', '', '학습 정책', files=files)
            item['_locked'] = record, edges.get(record['base']), policy, run
            connect(criterion, item, '주행 평가' if raw else '비교 실험', related=not raw)
            if raw and criterion:
                batches.setdefault((criterion['name'],run['model']), []).append(record)
        for (key, model), rows_in_batch in batches.items():
            req = find(key)
            count = len(rows_in_batch)
            if key == 'REQ-ETS-EDGE':
                if not all(r['base'] in edges for r in rows_in_batch):
                    continue
                counts = [len(edges[r['base']]['segments']) for r in rows_in_batch]
                description = f'{count}회 중 {sum(n > 0 for n in counts)}회 이탈, 총 {sum(counts)}건'
            else:
                finished = sum(r['end']=='arrived' for r in rows_in_batch)
                description = (f'{count}회 중 {finished}회 완주 ({finished/count:.1%}), '
                               f"충돌 {sum(r['collisions'] for r in rows_in_batch)}건, "
                               f"신호 위반 {sum(r['reds'] for r in rows_in_batch)}건")
            note = f'{model_name(model)}  {description}'
            req['_note'] = '\n'.join(filter(None,[req.get('_note'),note]))


def traceability():
    for item in items:
        if '_parking' in item:
            connect(find('REQ-ETS-PARK'), item, '주차 시뮬레이션')
        related = item.get('related', [])
        for name in ([related] if isinstance(related, str) else related):
            connect(find(name), item, '비교 실험', related=True)


def scope_notes(path, doc, fallback):
    """Read explicit source links in ordinary test documentation."""
    import re
    lines = doc.strip().splitlines()
    title = lines[0] if lines else fallback
    modules, features, files = [], [], {}
    for label, href in re.findall(r'\[([^\]]+)\]\(([^)]+)\)', doc):
        if href.startswith('https://'):
            continue
        href, _, anchor = href.partition('#')
        target = (ROOT/path.parent/href).resolve()
        if not target.is_relative_to(ROOT) or not target.is_file():
            continue
        relative = target.relative_to(ROOT).as_posix()
        if target.parent.name in ('test', 'tests'):
            files[label] = target
        elif target.suffix in ('.py','.hpp','.cpp','.h'):
            modules.append(relative)
            features.append(label)
        else:
            files[anchor.upper() if anchor.startswith('req-') else label] = target
    text = ' '.join(line for line in lines[1:] if not line.startswith('['))
    return title, text, modules, list(dict.fromkeys(features)), files


def requirements():
    """Read REQ sections independently of test discovery."""
    import re
    docs = watch('docs')
    paths = {}
    for path in sorted(docs.rglob('*.md')):
        text = watch(path).read_text(encoding='utf-8-sig')
        headings = {}
        parts = re.split(r'^(#{1,6}) +', text, flags=re.M)
        for marks, section in zip(parts[1::2], parts[2::2]):
            key, _, body = section.partition('\n')
            level = len(marks)
            headings = {n: title for n, title in headings.items() if n < level}
            is_requirement = key.startswith('REQ-')
            if not is_requirement:
                headings[level] = key.strip()
            if path == docs/'requirements.md':
                branch = tuple(title for n, title in headings.items() if n > 1)
                if branch:
                    if is_requirement:
                        paths.setdefault((key.strip(), path), []).append(branch)
                    for href, anchor in re.findall(r'\]\(([^()#]*)#(req-[\w-]+)\)', body):
                        target = (path.parent/href).resolve() if href else path
                        paths.setdefault((anchor.upper(), target), []).append(branch)
            if not is_requirement:
                continue
            key = key.strip()
            if find(key):
                raise ValueError(f'{key} / 요구사항 ID 중복 / {path.name}')
            title, _, modules, features, refs = scope_notes(path, body, key)
            paragraphs = body.strip().split('\n\n')[1:]
            description = next((p for p in paragraphs if not p.startswith('[')), '')
            description = description.replace('`', '').replace('**', '')
            item = add('요구사항', key, '프로젝트 요구사항', description, *features,
                       files={'요구사항 원문':path, **refs})
            item['title'] = title
            parent = headings[max(headings)] if headings else path.stem
            item['parent'] = re.sub(r'^\d+(?:\.\d+)*\.? +', '', parent)
            item['modules'] = modules
    for req in items:
        if req['group'] == '요구사항':
            key = req['name'], req['files']['요구사항 원문']
            req['paths'] = paths.get(key, [(req['parent'],)])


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
            code = watch(path).read_text(encoding='utf8')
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
                command = 'pixi run verify gtest '+exe+' --gtest_filter='+name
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
                note_text = '\n'.join(comments)
                title, description, impl, labels, docs = scope_notes(path, note_text, name)
                check['_run'] = ('gtest', exe, name)
                for req, level in linked_requirements(path, note_text):
                    check['title'] = title
                    connect(req, check, level)
                if not modules and impl and 'title' not in check:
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


def test_commands(key):
    import re
    global items, results, inputs
    items, results, inputs = [], {}, set()
    requirements()
    req = find(key)
    if not req:
        raise ValueError(f'Unknown requirement: {key}')
    discover()
    engineering()
    groups = {}
    for _, name, related in req.get('links', []):
        if not related and (cmd := find(name).get('_run')):
            groups.setdefault(cmd[:-1], []).append(cmd[-1])
    for prefix, cases in groups.items():
        if prefix[0] in ('city','portable'):
            yield (*prefix, '-R', '^('+'|'.join(map(re.escape,cases))+')$')
        elif prefix[0] == 'gtest':
            yield (*prefix, '--gtest_filter='+':'.join(cases))
        else:
            yield (*prefix, *cases)


def collect():
    global items, results, inputs
    items, inputs = [], {OUT, ROOT/'tests', ROOT/'ros2/src', ROOT/'.git/HEAD'}
    results = read_results()
    requirements()
    parking()
    plan = Path('apps/sim/viewer/traffic.json')
    if watch(plan).is_file():
        roads(plan)
    runs = watch('apps/learn/runs')
    for folder in sorted(runs.glob('*-locked')):
        locked_evaluation(watch(folder))
    for recipe in sorted(runs.glob('*/traffic-*.json')):
        if not recipe.parent.name.endswith('-locked'):
            roads(recipe.relative_to(ROOT), campaign=True)
    discover()
    engineering()
    traceability()
    impact()
    return items, inputs
