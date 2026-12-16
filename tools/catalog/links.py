"""Check the same explicit links used by the workbench against the Git change."""
import json
import os
import sys
from pathlib import Path
import re
import subprocess

from . import catalog as c


def git(*args):
    return subprocess.check_output(['git', '-c', 'core.safecrlf=false', *args], cwd=c.ROOT, **c.PROCESS).decode('utf8')


def inventory(tests, mode):
    """Compare executable test identities, never a saved count or a file inventory."""
    from collections import Counter
    errors = []
    def compare(kind, expected, actual):
        expected, actual = Counter(expected), Counter(actual)
        for diff, label in ((actual-expected,'워크벤치 누락'),(expected-actual,'실행기 누락')):
            for key in diff:
                errors.append(f'{kind}: {label} {key}')
        if not actual:
            errors.append(f'{kind}: 등록된 시험 없음')
        print(f'{kind}: 실행기 {sum(actual.values())}, 워크벤치 {sum(expected.values())}')

    for tool in ('python','learn'):
        if mode != 'all' and (mode=='learn') != (tool=='learn'):
            continue
        if tool=='learn':
            default = next((exe for exe in (c.ROOT/'apps/learn/.venv-cuda/Scripts/python.exe',
                                           c.ROOT/'apps/learn/.venv/Scripts/python.exe') if exe.is_file()), None)
            python = os.getenv('ETS2_LEARN_PYTHON') or default
            if not python:
                errors.append('학습 시험 수집 환경 없음. apps/learn/requirements.txt 또는 ETS2_LEARN_PYTHON 확인')
                continue
            paths = ['apps/learn','--ignore=apps/learn/runs','--ignore=apps/learn/.venv-cuda','--ignore=apps/learn/.venv']
        else:
            python = sys.executable
            paths = ['tests/python','apps/sim/python']
        result = subprocess.run([python,'-E','-m','pytest','--collect-only','-q','--disable-warnings',
                                 '-p','no:cacheprovider',f'--rootdir={c.ROOT}',*paths],
                                cwd=c.ROOT, stdout=subprocess.PIPE, timeout=120)
        output = result.stdout.decode('utf8',errors='replace')
        if result.returncode:
            print(output[-3000:])
            errors.append(f'{tool}: pytest 수집 실패')
            continue
        actual = [line.split('[',1)[0] for line in output.splitlines()
                  if '::' in line and line.startswith(('tests/','apps/'))]
        expected = [i['_run'][1] for i in tests if i['_run'][0]==tool]
        # One parameterized definition can yield multiple input cases.
        compare(tool, expected, set(actual))

    if mode != 'learn':
        found = []
        for package in sorted((c.ROOT/'ros2/src').glob('*/CMakeLists.txt')):
            build = c.ROOT/'ros2/build'/package.parent.name
            if not (build/'CTestTestfile.cmake').exists():
                continue
            listing = json.loads(subprocess.check_output(['ctest','--show-only=json-v1'],cwd=build))
            for test in listing['tests']:
                cmd = test.get('command',[])
                if not any(arg.startswith('--gtest_output=') for arg in cmd):
                    continue
                exe = Path(cmd[cmd.index('--command')+1])
                env = os.environ.copy()
                for arg in cmd:
                    if arg.startswith('ROS_DOMAIN_ID='):
                        env['ROS_DOMAIN_ID'] = arg.split('=',1)[1]
                out = subprocess.check_output([exe,'--gtest_list_tests'],cwd=build,env=env,timeout=30)
                suite = ''
                for line in out.decode('utf8').splitlines():
                    line = line.partition('#')[0].rstrip()
                    if line.endswith('.'):
                        suite = line
                    elif suite and line.startswith('  ') and line.strip():
                        found.append((exe.stem,suite+line.strip()))
        compare('GoogleTest', [i['_run'][1:] for i in tests if i['_run'][0]=='gtest'], found)
        for tool in ('portable','city'):
            # The catalogue reads these directly from ctest --show-only=json-v1.
            entries = [i for i in tests if i['_run'][0]==tool]
            print(f'CTest {tool}: {len(entries)}')
            if not entries or any(not i['text'] for i in entries):
                errors.append(f'{tool}: CTest 빌드 또는 실행 명령 누락')
    return errors


def check(changed_only=False, native=None):
    base = os.environ.get('VERIFY_BASE') or 'HEAD'
    if not base.strip('0'):
        base = 'HEAD^'
    changed = set(git('diff','--name-only','-z',base,'--').split('\0'))
    new = set(git('ls-files','--others','--exclude-standard','-z').split('\0'))
    changed.update(new)
    changed.discard('')
    items, _ = c.collect(official=False)
    errors = list(c.issues)
    requirements = {i['name']:i for i in items if i['group']=='요구사항'}
    definitions = [i for i in items if 'classification' in i]
    tests = {i['name']:i for i in definitions}
    seen = set()
    for test in definitions:
        if test['name'] in seen:
            errors.append(f"중복 시험 ID: {test['name']}")
        seen.add(test['name'])
        if test['classification'] in ('미분류','파일 단위 설명'):
            errors.append(f"{test['name']}: 검증 목적 누락")
    if native:
        errors.extend(inventory(definitions,native))
        if native=='learn':
            for error in errors:
                print(error)
            return int(bool(errors))
    connected = {key: [name for _,name,related in i.get('links',[]) if not related and name in tests]
                 for key,i in requirements.items()}
    touched = set()
    test_files = {i['name'] for i in items if i['group']=='테스트 소스 후보'}
    for test in tests.values():
        if test['group']=='CTest 등록' and any(name in changed for _,name,_ in test.get('links',[])):
            touched.add(test['name'])
    for path in sorted(changed):
        reqs = [key for key,req in requirements.items() if path in req.get('modules',[])]
        affected = {name for name,test in tests.items() if path in test.get('modules',[])}
        for key in reqs:
            affected.update(connected[key])
        touched.update(affected)
        if reqs or affected:
            print(path, '→', *reqs, f'시험 {len(affected)}건')
        elif path not in test_files and Path(path).suffix in ('.hpp','.cpp','.py','.h'):
            print(path, '연결된 요구사항이나 시험을 찾지 못함')
        if not path.endswith(('.md','.py','.cpp','.cc','.cxx','CMakeLists.txt')):
            continue
        if path in new:
            diff = '\n'.join('+'+line for line in (c.ROOT/path).read_text(encoding='utf-8-sig').splitlines())
        else:
            diff = git('diff','--no-renames','-U0',base,'--',path)
        spans = [(int(n),int(k or 1)) for n,k in re.findall(r'^@@ .*? \+(\d+)(?:,(\d+))? @@',diff,re.M)]
        for test in tests.values():
            if test['files'].get('시험 소스') != c.ROOT/path:
                continue
            start,end = test.get('_lines',(0,0))
            if path in new or any(n<=end and n+max(k,1)>start for n,k in spans):
                touched.add(test['name'])
        if path in test_files and path.endswith(('.cpp','.cc','.cxx')):
            for suite, case in re.findall(r'^\+\s*TEST(?:_F)?\(\s*(\w+)\s*,\s*(\w+)\s*\)',diff,re.M):
                if f'{suite}.{case}' not in tests:
                    errors.append(f'{suite}.{case}: GoogleTest 빌드 대상에 시험 소스 등록 필요')
        if path.startswith('docs/'):
            for key in re.findall(r'^\+#+ +(REQ-[\w-]+)',diff,re.M):
                if key in requirements and not requirements[key].get('official') and not connected[key]:
                    errors.append(f'{key}: 실행 가능한 시험 없음')
        if path.endswith('CMakeLists.txt'):
            for case in re.findall(r'^\+\s*add_test\(NAME\s+([\w.-]+)',diff,re.M):
                target = f'{Path(path).parent.as_posix()}/build / {case}'
                if target not in tests:
                    errors.append(f'{case}: CTest 등록 확인 필요')
                touched.add(target)
        if path in test_files or path.endswith(('CMakeLists.txt','_test.cpp')) or 'test' in Path(path).parts or Path(path).name.startswith('test_'):
            removed = '\n'.join(line for line in diff.splitlines() if line.startswith('-'))
            for req in set(re.findall(r'\bREQ-[\w-]+', removed.upper())):
                if req in requirements and not requirements[req].get('official') and not connected[req]:
                    errors.append(f'{req}: 마지막 연결 시험 제거')
    for name in sorted(touched):
        if changed_only and name in tests:
            keys = [key for key, rows in connected.items() if name in rows]
            print(name, '→', ', '.join(keys) or tests[name]['classification'], tests[name]['command'])
    missing = [k for k,v in connected.items() if not v]
    print(f'요구사항 {len(requirements)}, 시험 {len(tests)}, 변경 시험 {len(touched)}, '
          f"미분류 {sum(t['classification'] in ('미분류','파일 단위 설명') for t in tests.values())}")
    print('개발 시험이 없는 요구사항:', ', '.join(k for k in missing if not requirements[k].get('official')) or '없음')
    print('공식 평가 전용:', ', '.join(k for k in missing if requirements[k].get('official')))
    for error in sorted(set(errors)):
        print(error)
    return int(bool(errors))
