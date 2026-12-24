import io, sys
from pathlib import Path
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import cli, fill, schema, sensor_lib, structure
from furdf.core.diag import Diagnostics

TOOL = Path(__file__).resolve().parents[2] / "Furdf"; SPEC = TOOL / "spec"


def scene():
    b = SceneBuilder("小车")
    unit = b.component("驱动单元"); wheel = b.component("轮子", [cyl(50, 30, axis="y")])
    for i, (x, y) in enumerate([(200, 150), (200, -150), (-200, 150), (-200, -150)], start=1):
        b.place(wheel, parent=b.place(unit, xyz=(x, y, 0), index=i), index=1)
    b.place(b.component("深沟球轴承", [cyl(23.5, 14, axis="z")]), xyz=(0, 0, 100), index=1)
    b.place(b.component("SKF 6204", [cyl(23.5, 14, axis="z")]), xyz=(10, 0, 0), index=1)
    b.place(b.component("电机+减速器", [box((40, 40, 60), name="壳"), box((10, 10, 20), center=(0, 0, 40), name="轴")]), xyz=(0, 0, 50), index=1, visible=False)
    return b.build()


def big_scene():
    b = SceneBuilder("大装配")
    screw = b.component("内六角螺钉M3", [cyl(2.75, 10)]); plate = b.component("底板", [box((100, 100, 5))]); seat = b.component("轴承座", [box((30, 30, 20))])
    for i in range(1, 31):
        s = b.place(b.component(f"模块{i:02d}"), xyz=(i * 200, 0, 0), index=1)
        b.place(plate, parent=s, index=1)
        if i == 7:
            b.place(seat, parent=s, index=1)
        for k in range(1, 41):
            b.place(screw, parent=s, xyz=(k, 0, 0), index=k)
    return b.build()


def test_fold_levels_shrink_and_keep_candidate_branches():
    s = big_scene(); keep = frozenset(i.id for i in s.instances if i.name == "轴承座:1")
    sizes = [len(fill.tree_lines(s, None, None, level, keep)) for level in range(5)]
    assert sizes[0] == 1262 and sizes == sorted(sizes, reverse=True) and sizes[1] < 200       # 1 + 30 × 42 + 1
    assert sum("内六角螺钉M3 ×40" in l for l in fill.tree_lines(s, None, None, 1, keep)) == 30
    l4 = fill.tree_lines(s, None, None, 4, keep)
    assert any(l.startswith("  模块30:1") and "内含 41 个零件、2 种" in l for l in l4)
    assert any("轴承座:1" in l for l in l4) and not any("底板:1" in l for l in l4)


def test_prompt_pack_respects_the_limit_and_keeps_fixed_parts():
    s = big_scene(); rules = (SPEC / "prompt_rules.md").read_text(encoding="utf-8").strip()
    lib = sensor_lib.load_library(TOOL / "sensors", None, Diagnostics())
    fixed_parts = (rules, "## 12 这个工具不做什么", "## 传感器库", "livox_mid360")   # 规则、格式说明（guide.md 的固定标题）、传感器库列表
    full = fill.prompt_pack(s, TOOL, lib, max_chars=10 ** 7)
    assert "结构清单已折叠" not in full and full.count("内六角螺钉M3:") == 1200 and [p for p in fixed_parts if p not in full] == []
    limit = len(full) - 30000
    packed = fill.prompt_pack(s, TOOL, lib, max_chars=limit)
    assert len(packed) <= limit and "结构清单已折叠：级别 1" in packed and "内六角螺钉M3 ×40" in packed
    assert [p for p in fixed_parts if p not in packed] == []                  # 零件树折叠了，固定部分一块不少
    assert "模块30:1" in packed and "轴承座:1" in packed
    tiny = fill.prompt_pack(s, TOOL, lib, max_chars=1000)
    assert "结构清单放不下" in tiny and [p for p in fixed_parts if p not in tiny] == []
    fixed = len(fill.prompt_pack(SceneBuilder("空").build(), TOOL, lib, fill.PROMPT_MAX_CHARS))
    assert fill.PROMPT_MAX_CHARS >= 2 * fixed                 # 计划 0 §9.18：只断言不等式，计划 6 定稿时改常量不用改测试


def test_write_materials_and_user_edited_template(tmp_path):
    work = tmp_path / "工作 目录"; work.mkdir()
    assert sorted(p.name for p in fill.write_materials(work, scene(), TOOL)) == ["config_template.toml", "furdf_format.md", "prompt.md", "structure.txt"]
    assert (work / "config_template.toml").read_bytes() == (SPEC / "template.toml").read_bytes()
    fmt = (work / "furdf_format.md").read_text(encoding="utf-8")
    assert "## 12 这个工具不做什么" in fmt and schema.render_reference().strip() in fmt and "## 传感器库" in fmt
    mine = (SPEC / "template.toml").read_text(encoding="utf-8").replace('name = "my_robot"', 'name = "my_arm"')
    (work / "config_template.toml").write_text(mine, encoding="utf-8")
    (work / "structure.txt").write_text("旧的", encoding="utf-8")
    again = fill.write_materials(work, scene(), TOOL)
    assert (work / "config_template.toml").read_text(encoding="utf-8") == mine           # 用户填过的模板原样保留
    assert sorted(p.name for p in again) == ["furdf_format.md", "prompt.md", "structure.txt"]
    assert (work / "structure.txt").read_text(encoding="utf-8").startswith("# 结构清单：")


def test_structure_txt_uses_front_and_up_of_the_only_config(tmp_path):
    work = tmp_path / "w"; work.mkdir()
    (work / "robot.toml").write_text((SPEC / "template.toml").read_text(encoding="utf-8").replace('front = "+X"', 'front = "-Y"'), encoding="utf-8")
    fill.write_materials(work, scene(), TOOL)

    def side(name):
        return [l.split(")")[1].strip() for l in (work / name).read_text(encoding="utf-8").splitlines() if l.startswith("  驱动单元:")]
    assert side("structure.txt") == ["后左", "前左", "后右", "前右"]
    assert side("prompt.md") == ["+X +Y", "+X -Y", "-X +Y", "-X -Y"]


def test_cli_materials(tmp_path, capsys):
    work = tmp_path / "w"; (work / "cache").mkdir(parents=True)
    assert cli.main(["materials", "--work", str(work)]) == 1
    assert "E702" in capsys.readouterr().out
    structure.save(scene(), work / "cache" / "structure.json")
    assert cli.main(["materials", "--work", str(work)]) == 0
    assert (work / "structure.txt").is_file() and (work / "prompt.md").is_file()
    (work / "structure.txt").unlink(); (work / "prompt.md").unlink()     # 只给 --config：工作文件夹 = 配置所在的文件夹
    assert cli.main(["materials", "--config", str(work / "x.toml")]) == 0
    assert (work / "structure.txt").is_file() and (work / "prompt.md").is_file()


class _Tty(io.BytesIO):
    def isatty(self):
        return True


def test_cli_output_survives_a_stream_that_cannot_encode_chinese(tmp_path, monkeypatch):
    # Windows 上输出被管道或重定向接走时，Python 默认用系统代码页（英文系统是 cp1252），中文编不出来：不能因此崩掉
    work = tmp_path / "w"; (work / "cache").mkdir(parents=True); structure.save(scene(), work / "cache" / "structure.json")
    out, err = io.BytesIO(), io.BytesIO()
    monkeypatch.setattr(sys, "stdout", io.TextIOWrapper(out, encoding="cp1252"))
    monkeypatch.setattr(sys, "stderr", io.TextIOWrapper(err, encoding="cp1252"))
    assert cli.main(["materials", "--work", str(work)]) == 0 and cli.main(["没有这个命令"]) == 2
    sys.stdout.flush(); sys.stderr.flush()
    assert "已写入" in out.getvalue().decode("utf-8") and "未知的子命令 没有这个命令" in err.getvalue().decode("utf-8")   # 管道和文件：改用 UTF-8
    tty = _Tty()
    monkeypatch.setattr(sys, "stdout", io.TextIOWrapper(tty, encoding="cp1252"))
    assert cli.main(["materials", "--work", str(work)]) == 0
    sys.stdout.flush()
    assert sys.stdout.encoding == "cp1252" and rb"\u5df2\u5199\u5165 " in tty.getvalue()                     # 终端：编码不动，编不出的字换成转义


def test_materials_list_local_motors(tmp_path):
    (tmp_path / "motors").mkdir()
    (tmp_path / "motors" / "my_wheel_motor.toml").write_text(
        'name = "my_wheel_motor"\nstatus = "unverified"\neffort = 1.5\nvelocity_deg_s = 360\nsource = "测试用"\n', encoding="utf-8")
    fill.write_materials(tmp_path, scene(), TOOL)
    for name in ("prompt.md", "furdf_format.md"):
        assert "`my_wheel_motor`（没核实）" in (tmp_path / name).read_text(encoding="utf-8"), name
