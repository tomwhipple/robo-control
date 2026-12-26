"""The slow tests run first under pytest-xdist (robo/testing/slowfirst.py, tools/slow_tests.py): the order is a
hint, so no test may be lost or run twice by it, and a group's tests stay together."""
import importlib.util
from pathlib import Path

from robo.testing import slowfirst

ROOT = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location("slow_tests", ROOT / "tools" / "slow_tests.py")
slow_tests = importlib.util.module_from_spec(spec)
spec.loader.exec_module(slow_tests)


def test_the_slow_units_come_first_longest_first_and_the_rest_keep_their_order():
    units = [(["m::a"], ["a"]), (["m::b"], ["b"]), (["m::c"], ["c"]), (["m::d"], ["d"]), (["m::e"], ["e"])]
    assert slowfirst.slow_first(units, {"m::b": 3.0, "m::d": 20.0}) == ["d", "b", "a", "c", "e"]


def test_a_group_stays_together_in_its_order_and_weighs_the_sum_of_its_tests():
    units = [(["m::a"], ["a"]), (["g::x", "g::y", "g::z"], ["x", "y", "z"]), (["m::b"], ["b"])]
    assert slowfirst.slow_first(units, {"m::b": 9.0, "g::x": 4.0, "g::z": 6.0}) == ["x", "y", "z", "b", "a"]


def test_no_test_is_lost_or_doubled_whatever_the_file_says():
    units = [([f"m::t{n}"], [n]) for n in range(50)]
    seconds = {f"m::t{n}": float(n % 7) for n in range(0, 50, 3)} | {"m::gone": 99.0}
    assert sorted(slowfirst.slow_first(units, seconds)) == list(range(50))
    assert slowfirst.slow_first(units, {}) == list(range(50))


def test_a_missing_or_damaged_file_is_no_order_and_no_error(tmp_path):
    assert slowfirst.read(tmp_path / "none.tsv") == {}
    bad = tmp_path / "bad.tsv"
    bad.write_text("# a comment\nnot a number\tm::a\n")
    assert slowfirst.read(bad) == {}


def test_the_tool_writes_what_the_order_reads(tmp_path, monkeypatch):
    junit = tmp_path / "junit.xml"
    junit.write_text('<testsuites><testsuite>'
                     '<testcase classname="tests.test_m" name="test_a[x-1]" time="2.4"/>'
                     '<testcase classname="tests.test_m" name="test_a[y]" time="7.6"/>'
                     '<testcase classname="tests.test_m" name="test_quick" time="0.3"/>'
                     '<testcase classname="tests.test_n" name="test_b" time="12.2"/>'
                     '</testsuite></testsuites>')
    monkeypatch.setattr(slow_tests, "OUT", tmp_path / "slow_tests.tsv")
    assert slow_tests.main([str(junit)]) == 0
    assert slowfirst.read(tmp_path / "slow_tests.tsv") == {"test_n::test_b": 12.0, "test_m::test_a": 8.0}


def test_the_tracked_file_reads_and_names_tests_as_the_collection_does(request):
    seconds = slowfirst.read(ROOT / "tests" / "slow_tests.tsv")
    assert seconds and all(s > 0 for s in seconds.values())
    here = f"{request.node.module.__name__.rsplit('.', 1)[-1]}::{request.node.originalname}"
    assert here == "test_slow_first::test_the_tracked_file_reads_and_names_tests_as_the_collection_does"
    assert all(key.count("::") == 1 and key.startswith("test_") for key in seconds)
