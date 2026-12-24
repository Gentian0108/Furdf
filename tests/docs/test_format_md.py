import furdf.core.kinds  # noqa: F401  登记全部写法
from fakes.scenes import library
from furdf.core import fill, motor_lib, schema, sensor_lib
from furdf.core.diag import Diagnostics
from helpers.tools import TOOL, load_tool

gen = load_tool("gen_docs")
BUILTIN_LIB = sensor_lib.load_library(TOOL / "sensors", None, Diagnostics())
BUILTIN_MOTORS = motor_lib.load_motors(TOOL / "motors", None, Diagnostics())


def test_committed_file_is_fresh():
    assert not gen.is_stale(), "docs/format.md 过期了：运行 python3 tools/gen_docs.py 后提交"


def test_render_is_header_plus_the_text_users_get(tmp_path):
    text = fill.format_text(TOOL, BUILTIN_LIB, BUILTIN_MOTORS)
    assert gen.render() == gen.HEADER + text and "## 传感器库" in text and "## 电机库" in text
    scene, _config, _truth = library.arm3()
    fill.write_materials(tmp_path, scene, TOOL)                  # tmp_path 里没有 sensors/ 和 motors/：用的就是内置库
    assert (tmp_path / "furdf_format.md").read_text(encoding="utf-8") == gen.render()[len(gen.HEADER):]


def test_text_has_guide_and_every_registered_kind():
    text = fill.format_text(TOOL, BUILTIN_LIB, BUILTIN_MOTORS)
    assert (TOOL / "spec" / "guide.md").read_text(encoding="utf-8").strip() in text
    assert schema.render_reference().strip() in text
    for cat in ("anchor", "origin", "direction", "joint_type", "ground"):
        assert schema.kinds(cat), cat
        for name, kind in schema.kinds(cat).items():
            assert name in text and kind.doc.strip() and kind.example.strip(), (cat, name)


def test_stale_when_the_source_changes(monkeypatch, capsys):
    original = fill.format_text
    monkeypatch.setattr(fill, "format_text", lambda *args, **kwargs: original(*args, **kwargs) + "\n新写法\n")
    assert gen.is_stale() and gen.main(["--check"]) == 1
    assert "python3 tools/gen_docs.py" in capsys.readouterr().out


def test_generator_writes_lf_and_crlf_checkout_is_not_stale(tmp_path, monkeypatch):
    monkeypatch.setattr(gen, "TARGET", tmp_path / "docs" / "format.md")
    assert gen.main(["--check"]) == 1                          # 还没有文件
    assert gen.main([]) == 0 and gen.main(["--check"]) == 0
    data = gen.TARGET.read_bytes()
    assert b"\r" not in data and data.decode("utf-8") == gen.render()
    gen.TARGET.write_bytes(data.replace(b"\n", b"\r\n"))       # Windows 检出把换行变成 CRLF
    assert not gen.is_stale()
