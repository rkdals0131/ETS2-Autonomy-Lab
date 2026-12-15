"""Read the same workbench as the desktop window, without starting Qt's event loop."""
import argparse
import json
import sys

import catalog
import workspace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("view", nargs="?", help="탐색 항목 ID. 생략하면 전체 탐색 트리")
    parser.add_argument("--search", default="")
    parser.add_argument("--filter", default="")
    parser.add_argument("--limit", type=int)
    parser.add_argument("--id", help="시험, 요구사항, 시나리오 또는 실행 ID")
    parser.add_argument("--same", help="이력에서 같은 시험만 표시할 기준 실행 ID")
    parser.add_argument("--compare", help="비교 기준으로 사용할 실행 ID")
    parser.add_argument("--detail", action="store_true", help="목록에 속성과 판정 코드 포함")
    args = parser.parse_args()
    if args.limit is not None and args.limit < 0:
        parser.error("--limit은 0 이상이어야 합니다")
    if args.id and args.view:
        parser.error('목록과 --id 중 하나를 선택하세요')
    if args.compare and not args.id:
        parser.error("--compare에는 --id가 필요합니다")
    if args.same and args.view != '이력':
        parser.error("--same은 이력에서만 사용할 수 있습니다")
    views, _ = workspace.load()
    index = views.index

    def lookup(key):
        row = index.rows.get(key) or index.timeline.get(key)
        if not row:
            parser.error(f"알 수 없는 항목 {key}")
        return row

    history = {}
    for run in index.timeline.values():
        history.setdefault(run.item['name'], []).append(run.key)

    def detail(r):
        return dict(id=r.key, name=r.caption, status=r.status, properties=views.properties(r),
                    conditions=r.conditions, measurements=r.measurements,
                    links=[dict(role=role, id=t.key, name=t.caption, status=t.status, related=rel)
                           for role,t,rel in index.links(r)],
                    files={label:path.relative_to(catalog.ROOT).as_posix() for label,path in r.files.items()},
                    source=workspace.source(r),
                    history=history.get(r.key,[]))

    if args.id:
        row = lookup(args.id)
        data = detail(row)
        if args.compare:
            ref = lookup(args.compare)
            if not workspace.compatible(row,ref):
                parser.error("동일한 시험이나 비교 가능한 실행을 선택하세요")
            data['comparison'] = dict(baseline=ref.key, measurements=workspace.differences(ref,row),
                                      conditions=workspace.conditions(ref,row))
    elif args.view:
        key = views.req_views.get(args.view, args.view)
        if key not in views.tree:
            parser.error(f"알 수 없는 목록 {key}")
        series = lookup(args.same).series if args.same else ()
        if args.same and not series:
            parser.error("같은 시험을 찾으려면 실행 ID가 필요합니다")
        rows = views.select(key,args.search,args.filter,series)
        selected = rows[:args.limit]
        headers, values = views.table(key,selected)
        data = dict(view=key, total=len(rows), headers=headers,
                    rows=[dict(id=r.key,values=v,**({'detail':detail(r)} if args.detail else {}))
                          for r,v in zip(selected,values)])
    else:
        data = dict(views=[dict(id=k,parent=parent,title=label,count=len(views.lists[k]))
                           for k,(parent,label,_) in views.tree.items()])
    data['issues'] = catalog.issues
    print(json.dumps(data, ensure_ascii=False, allow_nan=False))


if __name__ == '__main__':
    sys.stdout.reconfigure(encoding='utf8')
    main()
