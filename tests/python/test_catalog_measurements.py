"""JUnit properties emitted by pytest and GoogleTest, including old reports.

검증 수준: 단위 시험  [catalog](../../tools/catalog/catalog.py)
"""
from xml.etree import ElementTree

from tools.catalog.catalog import measurement_delta, measurements


def test_pytest_properties_have_units_and_numeric_values():
    """pytest 수치 속성의 숫자와 단위 복원"""
    case = ElementTree.fromstring("""
        <testcase classname="test_latency" name="test_infer" time="3.2">
          <properties>
            <property name="continuous_p99_ms" value="1.5e1"/>
            <property name="vram_delta_mib" value="259"/>
            <property name="load_pct" value="30"/>
            <property name="cycle_hz" value="10"/>
            <property name="offset_m" value="-0.25"/>
            <property name="model" value="V3"/>
          </properties>
        </testcase>""")
    metrics = {k:(v,u) for k,v,u in measurements(case)}
    assert metrics["continuous_p99_ms"] == (15, "ms")
    assert metrics["vram_delta_mib"] == (259, "MiB")
    assert metrics["load_pct"] == (30, "%")
    assert metrics["cycle_hz"] == (10, "Hz")
    assert metrics["offset_m"] == (-0.25, "m")
    assert "model" not in metrics


def test_google_test_attributes_and_nested_properties_compare():
    """GoogleTest 속성 형식이 달라도 기준 대비 증감 계산"""
    before = ElementTree.fromstring("""
        <testcase file="control.cpp" line="17" time="0.6" p99_ms="2.75"
                  type_param="4" value_param="2"/>""")
    after = ElementTree.fromstring("""
        <testcase time="0.7"><properties>
          <property name="p99_ms" value="1.5"/>
        </properties></testcase>""")
    [(label, old, unit)] = measurements(before)
    [(new_label, current, new_unit)] = measurements(after)
    assert (label, unit) == (new_label, new_unit) == ("p99_ms", "ms")
    assert float(measurement_delta(old, current)) == -1.25
    assert float(measurement_delta(current, old)) == 1.25
    assert measurement_delta("", current) == ""


def test_elapsed_time_is_not_controller_latency():
    """테스트 실행 시간을 제어기 지연으로 집계하지 않음"""
    old = ElementTree.fromstring('<testcase classname="Old" name="Works" time="0.03" line="9"/>')
    assert not list(measurements(old))


def test_file_scope_and_individual_purpose(tmp_path, monkeypatch):
    """파일의 구현 범위를 상속해도 시험 목적과 요구사항의 검증 수준은 따로 보존"""
    from tools.catalog import catalog

    monkeypatch.setattr(catalog, "ROOT", tmp_path)
    monkeypatch.setattr(catalog, "items", [])
    monkeypatch.setattr(catalog, "inputs", set())
    (tmp_path / "controller.py").touch()
    test = tmp_path / "test_drive.py"
    test.write_text('"""검증 수준: 구성요소 시험  [제어](controller.py)"""\n'
                    'def test_stop():\n    """신호에 따른 정지 [통합 시험](spec.md#req-stop)"""\n',
                    encoding="utf8")
    catalog.add("요구사항", "REQ-STOP", "제어", files={"요구사항 원문": "spec.md"})
    source = catalog.add("테스트 소스 후보", test.name, "Python", files={"시험 소스": test})
    catalog.python_cases({"test_drive": source})
    case = catalog.find("test_drive.test_stop")
    assert case["purpose"] == "신호에 따른 정지"
    assert case["level"] == "통합 시험"
    assert case["modules"] == ["controller.py"]


def test_official_records_are_read_only(tmp_path, monkeypatch):
    """공식 평가 기록은 조회하되 개발 시나리오로 열 수 없음"""
    import json
    import pytest
    from tools.catalog import catalog

    monkeypatch.setattr(catalog, "items", [])
    monkeypatch.setattr(catalog, "inputs", set())
    root = tmp_path / "v3-stage4-locked"
    folder = root / "traffic-raw"
    folder.mkdir(parents=True)
    plan = root / "traffic-raw.json"
    plan.write_text(json.dumps({"runs": [dict(name="trial", args=[], policy="v3", model="model.pt")]}))
    req = catalog.add("요구사항", "REQ-ETS-TRAFFIC", "교통")
    with pytest.raises(ValueError):
        catalog.read_plan(plan)
    catalog.locked_evaluation(root)
    assert not req.get("links")
    row = dict(name="trial", base="street", end="off_goal", sim_end="arrived", collisions=0, reds=0)
    (folder / "summary.json").write_text(json.dumps({"rows": [row]}))
    catalog.locked_evaluation(root)
    [(role, name, related)] = req["links"]
    record = catalog.find(name)
    assert related and "_run" not in record
    assert record["stage"] == "Stage 4"
    assert "0회 완주" in req["_note"]
