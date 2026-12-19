import pytest
from helpers.blender_run import run_in_blender


def test_script_result_comes_back_as_json():
    out = run_in_blender("import bpy, numpy\nemit({'v': list(bpy.app.version), 'args': ARGS, '名字': '轮\\x7f组'})", "甲 乙#1")
    assert out["v"][:2] >= [4, 2] and out["args"] == ["甲 乙#1"] and out["名字"] == "轮\x7f组"


def test_script_exception_fails_the_test_with_traceback():
    with pytest.raises(pytest.fail.Exception, match="ZeroDivisionError"):
        run_in_blender("1 / 0")


def test_script_that_forgets_emit_fails():
    with pytest.raises(pytest.fail.Exception, match="没有结果"):
        run_in_blender("pass")
