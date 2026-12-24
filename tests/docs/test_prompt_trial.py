import pytest
from fakes.scenes import library
from helpers.tools import TOOL, load_tool

trial = load_tool("prompt_trial")
BODY = '[robot]\nname = "r"\n'

@pytest.mark.parametrize("reply, expected", [
    ("好的，下面是配置：\n```toml\n" + BODY + "```\n说明：……\n", BODY),
    ("片段：\n```toml\nx = 1\n```\n完整的：\n```TOML\n" + BODY + 'front = "+X"\n```\n```sh\n./rerun.command check  # ' + "x" * 80 + "\n```\n",
     BODY + 'front = "+X"\n'),
    (BODY, BODY),
    ("```\n" + BODY + "```\n", BODY),
    ("```toml\n" + BODY + '[[link]]\nname = "ba', BODY + '[[link]]\nname = "ba'),
    ("x\r\n```toml\r\na = 1\r\n```\r\n", "a = 1\n"),
])
def test_extract_toml(reply, expected):
    assert trial.extract_toml(reply) == expected

def test_candidate_limits_never_go_below_twice_the_fixed_part():
    assert trial.candidate_limits(5000) == [60000, 30000, 15000]
    assert trial.candidate_limits(12000) == [60000, 30000, 24000]
    assert trial.candidate_limits(20000) == [60000, 40000]
    assert trial.candidate_limits(31000) == [62000]

def test_final_limit_is_the_smallest_of_what_each_model_passed():
    assert trial.final_limit({"a": 60000, "b": 30000}) == (30000, [])
    assert trial.final_limit({"a": 60000, "b": None}) == (60000, ["b"])
    assert trial.final_limit({"a": None, "b": None}) == (None, ["a", "b"])

def test_evaluate_and_verdict():
    scene, config_text, _truth = library.arm3()
    good = trial.evaluate("说明文字\n```toml\n" + config_text + "\n```\n", scene, TOOL)
    assert good["toml_ok"] and not good["truncated"] and good["errors"] == 0 and good["format_errors"] == 0
    assert trial.verdict(True, good) == "pass" and trial.verdict(False, None) == "too_long"
    bad = trial.evaluate(config_text.replace("[robot]", "[robot]\nfoo = 1", 1), scene, TOOL)
    assert bad["codes"]["E103"] == 1 and bad["format_errors"] == 1 and trial.verdict(True, bad) == "format"
    cut = trial.evaluate("```toml\n" + config_text[: len(config_text) // 2], scene, TOOL)
    assert cut["truncated"] and trial.verdict(True, cut) == "too_long"
    assert trial.evaluate("# TODO 查手册\n" + config_text, scene, TOOL)["todo"] == good["todo"] + 1

def test_evaluate_knows_local_motors(tmp_path):
    scene, config_text, _truth = library.arm3()
    reply = config_text.replace('type = "revolute"', 'type = "revolute"\nmotor = "my_motor"', 1)
    assert reply != config_text
    (tmp_path / "my_motor.toml").write_text('name = "my_motor"\nstatus = "verified"\neffort = 1.5\nvelocity_deg_s = 360\nsource = "测试用"\n', encoding="utf-8")
    assert "E606" in trial.evaluate(reply, scene, TOOL)["codes"]          # 不给本地条目就找不到
    result = trial.evaluate(reply, scene, TOOL, local_motors=tmp_path)
    assert "E606" not in result["codes"] and result["errors"] == 0, result
