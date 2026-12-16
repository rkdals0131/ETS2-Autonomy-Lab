"""JUnit properties emitted by pytest and GoogleTest, including old reports."""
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
