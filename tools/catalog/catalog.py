"""Build the local catalogue from study outputs and the implementation in this checkout."""
if __package__:
    from .development import read_plan, development, recorded_names
else:
    from development import read_plan, development, recorded_names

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
issues = []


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


def same_run(a, b):
    """Compare execution inputs, not the experiment title or output directory."""
    return all(a.get(k) == b.get(k) for k in (
        'name', 'strip', 'seed', 'args', 'policy', 'model', 'neural_args', 'net_args', 'prefix', 'branch'))


def roads(plan, *, campaign=False):
    import gzip
    groups = {}
    recipe = read_plan(watch(plan))
    for case in recipe['runs']:
        groups.setdefault((case['strip'],case.get('study')), []).append(case)
    # Scenario plans describe inputs only. Their results are joined from recorded runs in timeline.
    folders = [ROOT/plan.with_suffix('')] if campaign else []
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
        label = f'{plan.parent.name} / {plan.stem} / {strip}'
        if study_id:
            label += ' / '+study_id
        group = '교통 상황별 주행 비교' if campaign else '주변 차량에 따른 반응'
        item = add(group, label, '주행 기록' if any(m for _,m,_,_ in runs) else '실행 계획', '', '교통 실험',
                   files={'실행 계획':plan, '실행기':'apps/sim/python/closed_loop.py',
                          '정책':'apps/sim/python/traj_policy.py', '차량 제어':'apps/sim/src/city/city_sim.cpp',
                          '연구 문서':'docs/learning/56_interactive_policy.md'})
        if not any('policy' in r for r in cases):
            item['files']['실행기'] = watch('apps/sim/python/city_batch.py')
            item['files'].pop('정책')
        item['_traffic'] = study, runs, ROOT/plan, summaries
        if study.get('question'):
            claim = find(study['question']) or add('연구 질문',study['question'],'연구 질문',
                        study.get('purpose',''),'학습 정책',files={'실행 계획':plan})
            connect(claim,item,'조건별 실행과 관찰')
        if study.get('related'):
            item['related'] = study['related']


def test_scope(path, note):
    """File defaults. A test can narrow the scope with its own links."""
    import re
    level = next((v for v in LEVELS if '검증 수준: '+v in note), None)
    covers = re.findall(r'@covers\s+(\S+)', note)
    links = '\n'.join(f'[구현]({href})' for href in covers)
    return level, scope_notes(path, note+'\n'+links, '')[2]


def registered_sources(build, test, entry):
    """Follow direct CMake declarations only when the registered executable agrees."""
    import re
    cmake = build.parent/'CMakeLists.txt'
    if not cmake.exists() or not test.get('command'):
        return
    text = cmake.read_text(encoding='utf8')
    def inherit(source):
        if source.get('level'):
            entry.setdefault('level', source['level'])
        entry.setdefault('modules', []).extend(source.get('modules', []))

    command = test['command']
    if command[1:3] == ['-m','unittest']:
        cwd = next((Path(p['value']) for p in test['properties'] if p['name']=='WORKING_DIRECTORY'), build)
        for module in command[3:]:
            src = (cwd/(module+'.py')).resolve()
            if src.is_relative_to(ROOT) and (source := find(src.relative_to(ROOT).as_posix())):
                inherit(source)
                connect(entry,source,'실행하는 시험 파일',related=True)
                entry['scope'] = source.get('text','').split('\n\n')[0]
        return
    executable = next((arg[6:] for arg in command if arg.startswith('-DEXE=')),command[0])
    target = Path(executable).stem
    if not Path(executable).resolve().is_relative_to(build):
        return
    if executable == command[0] and not any(part == test['name'] for part in command[1:]) and not re.search(
            r'(?im)^\s*add_test\(NAME\s+'+re.escape(test['name'])+r'\s+COMMAND\s+'+re.escape(target)+r'(?=\s|\))',text):
        return
    decl = re.search(r'(?im)^\s*add_executable\('+re.escape(target)+r'\s+([^)]+)\)',text)
    if not decl:
        return
    sources = decl[1].split()
    # Only libraries linked directly to the registered executable.
    for deps in re.findall(r'(?im)^\s*target_link_libraries\('+re.escape(target)+r'\s+([^)]+)\)', text):
        for lib in deps.split():
            if lib in ('PRIVATE','PUBLIC','INTERFACE'):
                continue
            library = re.search(r'(?im)^\s*add_library\('+re.escape(lib)+r'\s+([^)]+)\)',text)
            if library:
                sources.extend(library[1].split())
    for part in sources:
        part = part.strip('"').replace('${ROOT}',ROOT.as_posix())
        part = part.replace('${OT}', (ROOT/'ot/native').as_posix())
        src = (build.parent/part).resolve()
        if src.is_relative_to(ROOT):
            source = find(src.relative_to(ROOT).as_posix())
            if source:
                inherit(source)
                connect(entry,source,'빌드에 포함된 시험 소스',related=True)
                entry['scope'] = source.get('text','')
            elif src.suffix in ('.cpp','.cc','.c') and src.is_file():
                entry.setdefault('modules', []).append(src.relative_to(ROOT).as_posix())


def linked_requirements(path, note):
    import re
    for level, href, anchor in re.findall(r'\[([^]]+)\]\(([^()#]+)#(req-[\w-]+)\)', note):
        req = find(anchor.upper())
        if req and req['group'] == '요구사항' and req['files']['요구사항 원문'] == (ROOT/path.parent/href).resolve():
            yield req, level
        else:
            issues.append(f'{path}: {href}#{anchor} 연결 오류')


def python_cases(sources):
    import ast
    for module, source in sources.items():
        path = source['files']['시험 소스']
        code = watch(path).read_text(encoding='utf-8-sig')
        lines = code.splitlines()
        tree = ast.parse(code)
        source['text'] = ast.get_docstring(tree) or ''
        source['level'], source['modules'] = test_scope(path, source['text'])
        classes = {}
        for node in tree.body:
            if isinstance(node, ast.ClassDef):
                inherited = {k:v for base in node.bases if isinstance(base, ast.Name)
                             for k,v in classes.get(base.id, {}).items()}
                inherited.update({m.name:m for m in node.body if isinstance(m,(ast.FunctionDef,ast.AsyncFunctionDef))})
                classes[node.name] = inherited
                if node.name.startswith('_'):
                    continue
                methods = inherited.values()
            else:
                methods = [node]
            classname = module+'.'+node.name if isinstance(node, ast.ClassDef) else module
            for method in methods:
                if not isinstance(method, (ast.FunctionDef, ast.AsyncFunctionDef)) or not method.name.startswith('test_'):
                    continue
                note = ast.get_docstring(method) or ''
                links = list(linked_requirements(path, note))
                target = source['name']+'::'+(node.name+'::' if method != node else '')+method.name
                tool = 'learn' if target.startswith('apps/learn/') else 'python'
                name = classname+'.'+method.name
                body = '\n'.join(lines[method.lineno-1:method.end_lineno])
                check = add('검사 구현',name,'pytest',f'pixi run verify {tool} {target}\n\n{body}',
                            files=source['files'])
                if note:
                    check['title'] = note.splitlines()[0].split('[')[0].strip() or name
                check['_history'] = results.get((classname, method.name), [])
                check['_run'] = (tool, target)
                check['_lines'] = (method.lineno, method.end_lineno)
                if method != node and method.lineno < node.lineno:
                    check['title'] = f'{node.name} / {check.get("title", method.name)}'
                check['scope'] = source['text'].split('\n\n',1)[0]
                check['purpose'] = check.get('title','')
                check['level'] = links[0][1] if links else source['level']
                check['modules'] = scope_notes(path, note, name)[2] or source['modules']
                connect(check, source, '시험 파일')
                for req, level in links:
                    connect(req, check, level)


def file_comment(code):
    from itertools import takewhile
    return ' '.join(line[2:].strip() for line in
                    takewhile(lambda line: line.startswith('//'), code.splitlines()))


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
        kind = 'ROS 2' if name.startswith('ros2/') and path.suffix!='.py' else 'Python' if path.suffix=='.py' else 'C++'
        source = add('테스트 소스 후보', name, kind, files={'시험 소스': path})
        if kind == 'C++':
            source['text'] = file_comment(watch(path).read_text(encoding='utf-8-sig'))
            source['level'], source['modules'] = test_scope(path, source['text'])
    # Pytest's rootdir is the checkout, so the class name includes the source module.
    sources = {Path(i['name']).with_suffix('').as_posix().replace('/', '.'): i
               for i in items if i['group'] == '테스트 소스 후보' and i['kind'] == 'Python'}
    python_cases(sources)
    collections = {}
    for (classname, test), history in results.items():
        module = classname or test
        source = sources.get(module) or sources.get(module.rpartition('.')[0])
        if not source or not classname:
            continue
        if ('', module.rpartition('.')[0]) in results or ('', module) in results:
            for stamp, path, *_ in history:
                collections.setdefault(source['name'], {})[path] = (stamp, path, '수집 완료', '')
        name = f'{classname}.{test}'
        if find(name):
            continue
        entry = add('과거 시험',name,'pytest',files=source['files'])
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
                    titles = [v for v in prop['value'] if v not in LEVELS and not v.startswith('REQ-')]
                    if titles:
                        entry['title'] = entry['purpose'] = ', '.join(titles)
                    for label in prop['value']:
                        if label.startswith('REQ-'):
                            if not find(label):
                                issues.append(f"{t['name']}: 알 수 없는 요구사항 {label}")
                            connect(find(label), entry, level)
                    if level in LEVELS:
                        entry['level'] = level
            registered_sources(build,t,entry)


def connect(left, right, role, *, related=False):
    """Store each link once at the point where its scope is known."""
    if left and right:
        left.setdefault('links', []).append([role, right['name'], related])


LEVELS = ('단위 시험', '구성요소 시험', '통합 시험', '시스템 시험')
UNITS = {'kmh':'km/h','ms':'ms', 'mib':'MiB', 'm':'m', 'pct':'%', 'hz':'Hz', 's':'s', 'count':'건'}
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
    ros = [watch(f'ros2/build/{p.name}/test_results/{p.name}') for p in (ROOT/'ros2/src').iterdir() if p.is_dir()]
    archived = watch(OUT/'ros')
    for path in sorted([*OUT.glob('*.xml'), *archived.glob('*/*/*.gtest.xml'),
                        *(p for d in ros for p in d.glob('*.gtest.xml'))]):
        try:
            root = ElementTree.parse(watch(path)).getroot()
        except ElementTree.ParseError as error:
            raise ValueError(f'{path.name} / {error}') from error
        if path.parent in ros and root.get('timestamp'):
            copy = archived/path.parent.name/root.get('timestamp').replace(':','-')/path.name
            if copy.is_file():
                continue
        for suite in root.iter('testsuite'):
            for test in suite.findall('testcase'):
                classname = test.get('classname','')
                if path.parent != OUT:
                    package = path.parent.parent if path.is_relative_to(archived) else path.parent
                    classname = classname.removeprefix(package.name+'.')
                key = (classname, test.get('name'))
                stamp = test.get('timestamp') or suite.get('timestamp') or root.get('timestamp', '')
                issue = test.find('failure')
                if issue is None:
                    issue = test.find('error')
                if issue is not None:
                    status = '실행 오류' if issue.tag == 'error' else '실패'
                elif test.find('skipped') is not None or test.get('status') in ('notrun','disabled'):
                    status = '건너뜀'
                    issue = test.find('skipped')
                else:
                    status = '통과'
                log = (issue.text or issue.get('message')) if issue is not None else test.findtext('system-out')
                results[key].append((stamp, path, status, log, test.get('time'), key, list(measurements(test))))
    return results


def find(name):
    return next((r for r in items if r['name']==name), None)


def model_name(path):
    checkpoint = Path(path).parent
    runs = ROOT/'apps/learn/runs'
    model = ROOT/path
    label = model.relative_to(runs) if model.is_relative_to(runs) else Path(path)
    return {('v3-road-v3', 'r0'): '빈 도로 학습 모델',
            ('v3-stage3', 'r0_s3'): '초기 교통 모델',
            ('v3-stage3-v2', 'r1_s3'): '두 번째 교통 모델',
            ('v3-stage3-v3', 'r1_s3'): '교통 상황 학습 모델'}.get(
                (checkpoint.parent.name, checkpoint.name), label.as_posix())


def locked_evaluation(root):
    stage = root.name.removeprefix('v3-stage').removesuffix('-locked')
    stage_label = 'Stage 1~2' if stage == '12' else 'Stage '+stage
    for folder in sorted(p for p in root.iterdir() if p.is_dir()):
        summary = watch(folder/'summary.json')
        if not summary.is_file():
            continue
        plan = watch(folder.with_suffix('.json'))
        combined = watch(root/'teacher-combined.json')
        if folder.name == 'v3-teacher' and combined.is_file():
            plan = combined
        if not plan.is_file():
            continue
        try:
            runs = {r['name']:r for r in recorded_names.plan(json.loads(plan.read_text(encoding='utf8')))['runs']}
            records = json.loads(watch(summary).read_text(encoding='utf8'))['rows']
            footprint = watch(folder/'footprint.json')
            edges = json.loads(footprint.read_text(encoding='utf8'))['runs'] if footprint.is_file() else {}
        except (OSError, json.JSONDecodeError):
            continue  # summary or footprint still being written
        batches = {}
        for record in records:
            name = record['name']
            run = runs[name]
            empty = '--no-traffic' in run['args']
            criterion = find('REQ-ETS-EDGE' if empty else 'REQ-ETS-TRAFFIC')
            policy = run['policy']
            if policy == 'v3':
                policy = 'v3-hybrid' if '--v3-hybrid' in run.get('neural_args','').split() else 'v3-raw'
            raw = policy == 'v3-raw'
            files = {'평가 기록':'docs/learning/README.md', '실행 계획':plan,
                     '결과 집계':summary}
            if footprint.is_file():
                files['차체 경계'] = footprint
            item = add('공식 평가', root.name+'/'+folder.name+'/'+name, '공식 평가 기록 (읽기 전용)', '', '학습 정책', files=files)
            item['stage'] = stage_label
            item['_locked'] = record, edges.get(record['base']), policy, run
            connect(criterion, item, '주행 평가' if raw else '비교 실험', related=True)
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
            note = f"{stage_label} / {model_name(model)}  {description}"
            req['_note'] = '\n'.join(filter(None,[req.get('_note'),note]))


def traceability():
    for item in items:
        if '_parking' in item:
            connect(find('REQ-ETS-PARK'), item, '주차 시뮬레이션')
        related = item.get('related', [])
        for name in ([related] if isinstance(related, str) else related):
            if name.startswith('REQ-') and not find(name):
                issues.append(f'{item["name"]}: 없는 요구사항 {name}')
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
            if target.suffix in ('.py','.hpp','.cpp','.h','.cc','.cxx'):
                issues.append(f'{path}: 구현 파일 없음 {href}')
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
            item['official'] = '공식 평가 전용' in refs
            item['basis'] = [label for label,url in re.findall(r'\[([^]]+)\]\((https://[^)]+)\)',body)]
    for req in items:
        if req['group'] == '요구사항':
            key = req['name'], req['files']['요구사항 원문']
            req['paths'] = paths.pop(key, [(req['parent'],)])
    for key,path in paths:
        issues.append(f'기능 분류에서 요구사항을 찾을 수 없음: {path.name}#{key}')


def engineering():
    """Discover GoogleTest targets from the package, with optional Doxygen group notes."""
    for cmake in sorted((ROOT/'ros2/src').glob('*/CMakeLists.txt')):
        google_tests(cmake.parent.relative_to(ROOT))


def google_tests(package):
    import re
    cmake = package/'CMakeLists.txt'
    declarations = watch(cmake).read_text(encoding='utf8')
    for block in re.findall(r'ament_add_gtest\(([^)]+)\)',declarations):
        exe,*args = block.split()
        for arg in args:
            path = package/arg
            if not arg.endswith('.cpp') or not (ROOT/path).is_file():
                continue
            code = watch(path).read_text(encoding='utf8')
            scope_text = file_comment(code)
            file_level, file_modules = test_scope(path, scope_text)
            if not file_modules:
                for include in re.findall(r'^#include "([^"]+)"',code,re.M):
                    header = (ROOT/package/'src'/include).resolve()
                    if header.is_relative_to(ROOT/package/'src') and header.is_file():
                        file_modules.append(header.relative_to(ROOT).as_posix())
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
            for match in re.finditer(r'^TEST(?:_F)?\(\s*(\w+)\s*,\s*(\w+)\s*\)\s*\{(?:[^\n]*\}[ \t]*$|.*?^\})',code,re.M|re.S):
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
                command = 'pixi run verify gtest '+exe+' --gtest_filter='+name
                if 'ETS2_REPLAY_LANE' in match[0]:
                    command = "$env:ETS2_REPLAY_LANE=(Resolve-Path bridge/recordings/gt-path/current-lane.json).Path\n"+command
                if 'SLOW_TEST_OR_SKIP()' in match[0]:
                    command = "$env:ETS2_SLOW_TESTS='1'\n"+command
                note = next((line[7:] for line in comments if line.startswith('@brief ')), '')
                check = add('검사 구현',name,'GoogleTest',command+'\n\n'+match[0],*features,
                            files={'시험 소스':path})
                check['_history'] = results.get((suite, case), [])
                if note and not note.startswith('관찰 실행'):
                    check['title'] = note
                else:
                    check['_note'] = note
                check['scope'] = scope_text
                connect(check,find(path.as_posix()),'시험 파일')
                note_text = '\n'.join(comments)
                title, description, impl, labels, docs = scope_notes(path, note_text, name)
                check['_run'] = ('gtest', exe, name)
                check['purpose'] = note or description or (text if modules else '')
                check['modules'] = impl or modules or file_modules
                check['level'] = file_level
                check['_lines'] = (code.count('\n',0,match.start())+1-len(comments), code.count('\n',0,match.end())+1)
                req_links = list(linked_requirements(path, note_text))
                for req, level in req_links:
                    check['title'] = note or title
                    check['level'] = level
                    check['purpose'] = note or title
                    connect(req, check, level)
                if not modules and impl and not req_links:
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
        watch(path)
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
    if req.get('official'):
        return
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


def scenario_gaps():
    path = watch('docs/scenarios.md')
    if not path.exists():
        return
    for line in path.read_text(encoding='utf8').splitlines():
        if not line.startswith('| ') or line.startswith('| 영역'):
            continue
        area, case, key, state, reason = (s.strip() for s in line.strip('|').split('|'))
        gap = add('주행 시나리오', case, area, reason, area, files={'검토 근거':path})
        gap['status'] = state
        if key.startswith('REQ-'):
            if not find(key):
                issues.append(f'{case}: 없는 요구사항 {key}')
            connect(find(key), gap, '검토할 조건', related=True)


def subsystem(item):
    path = (item['files'].get('시험 소스') or item['files']['빌드 설정']).relative_to(ROOT)
    modules = item.get('modules', [])
    if 'yard_' in path.name or item['_run'][0] == 'portable' and item['_run'][1].startswith('yard_'):
        return '주차와 트레일러 연결'
    if path.parts[:2] == ('apps','sim'):
        return '시뮬레이터'
    if path.parts[:2] == ('apps','learn'):
        return '학습과 주행 정책'
    if path.parts[:3] == ('ros2','src','ets2_autonomy'):
        for part, label in [('planning','계획과 판단'), ('control','제어'), ('perception','인지'), ('prediction','예측')]:
            if any('/src/'+part+'/' in m for m in modules):
                return label+' (ROS 2)'
        return '주행 데이터 (ROS 2)'
    if 'ets2_relay' in path.parts or 'launcher' in path.name or item['_run'][0]=='portable':
        return '릴레이와 실행 환경'
    return '워크벤치와 분석 도구'


def classifications():
    import re
    # A component check linked to an official driving target gives context only.
    for req in items:
        if req.get('official'):
            for link in req.get('links', []):
                if link[0] in LEVELS:
                    link[2] = True
    linked = {name for i in items if i["group"] == "요구사항"
              for _, name, related in i.get("links", []) if not related}
    for i in items:
        if i['group'] not in ('검사 구현','CTest 등록'):
            continue
        i['subsystem'] = subsystem(i)
        i['modules'] = list(dict.fromkeys(i.get('modules', [])))
        tool, *args = i['_run']
        if tool == 'gtest':
            args = [args[0], '--gtest_filter='+args[1]]
        elif tool in ('portable','city'):
            args = ['-R','^'+re.escape(args[0])+'$']
        i['command'] = subprocess.list2cmdline(['pixi','run','verify',tool,*args])
        if i['name'] in linked:
            i['classification'] = '요구사항 연결'
        elif i.get('purpose'):
            i['classification'] = '개별 목적 명시'
        elif i.get('scope'):
            i['classification'] = '파일 단위 설명'
        else:
            i['classification'] = '미분류'


def collect(*, official=True):
    global items, results, inputs
    items, inputs = [], {OUT, ROOT/'tests', ROOT/'ros2/src', ROOT/'.git/HEAD'}
    issues.clear()
    results = read_results()
    requirements()
    parking()
    for plan in sorted(watch('apps/sim/scenarios').glob('*.json')):
        if not development(plan):
            issues.append(f'{plan.name}: 공식 평가 계획은 개발용 폴더에 둘 수 없음')
            continue
        roads(plan.relative_to(ROOT))
    for plan in sorted(watch(SIM_OUT/'development').glob('*/traffic-*.json')):
        if development(plan.resolve()):
            roads(plan.relative_to(ROOT), campaign=True)
    discover()
    engineering()
    if official:
        for root in sorted(watch('apps/learn/runs').glob('v3-*-locked')):
            locked_evaluation(watch(root))
    traceability()
    scenario_gaps()
    classifications()
    impact()
    return items, inputs
