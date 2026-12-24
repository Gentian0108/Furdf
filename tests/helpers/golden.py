"""0.5.0 的标准答案：不带 motor 的配置，URDF、MJCF、scene.xml 必须和 0.5.0 逐字相同（写版本号的那一行除外）。

标准答案在 tests/data/golden_0_5/<用例>/。它们是用 0.5.0 的代码生成的，改了产品代码以后不要重新生成：
对不上就说明旧配置的输出变了。用例都不需要 Blender 和 CoACD。

小于 1e-15 的数当 0 比：那是浮点计算的残渣，Python 3.12 起 sum() 换了求和办法，同一份代码在 3.11 上写 7.7e-34，在 3.14 上写 0。"""
import json
import re
import shutil
from collections.abc import Callable
from pathlib import Path

import furdf.core.kinds  # noqa: F401  先注册全部关节、锚点类型
from fakes.scenes import extra, library
from furdf.core import cli

REPO = Path(__file__).resolve().parents[2]
ARM_05 = REPO / "tests" / "data" / "arm_0_5.toml"
GOLDEN = REPO / "tests" / "data" / "golden_0_5"
FILES = ("robot.urdf", "robot.xml", "scene.xml")
NOISE = re.compile(r"-?\d(?:\.\d+)?e-(?:1[5-9]|[2-9]\d|\d{3})\b")
MIX_LIMIT = "effort = 10, velocity_deg_s = 90"   # mj_mix 里唯一一处力矩和转速都写了的 limit


def _arm05(work: Path) -> Path:
    (work / "cache").mkdir(parents=True)
    shutil.copy(REPO / "examples" / "arm" / "structure.json", work / "cache" / "structure.json")
    return Path(shutil.copy(ARM_05, work / "arm.toml"))


def _wheeled(work: Path) -> Path:   # 地面取网格最低点：没有 mesh_stats.json 会报 E707
    path = library.write_work("wheeled", work)
    build = work / "cache" / "build"
    build.mkdir(parents=True, exist_ok=True)
    (build / "mesh_stats.json").write_text(json.dumps({"format": "furdf.mesh_stats", "version": 1, "ground_lowest_mm": 2.0}), encoding="utf-8")
    return path


def _mix(work: Path, limit: str | None = None, tail: str = "") -> Path:
    path = extra.write_extra("mj_mix", work)
    text = path.read_text(encoding="utf-8")
    if limit is not None:
        assert text.count(MIX_LIMIT) == 1, "mj_mix 场景改了，标准答案的用例要跟着改"
        text = text.replace(MIX_LIMIT, limit)
    path.write_text(text + tail, encoding="utf-8")
    return path


CASES: dict[str, Callable[[Path], Path]] = {   # 用例名 → 在给定的空文件夹里摆好配置和 cache/，返回配置路径
    "arm05": _arm05,
    "arm3": lambda w: library.write_work("arm3", w),
    "gripper": lambda w: library.write_work("gripper", w),
    "gantry": lambda w: library.write_work("gantry", w),
    "wheeled": _wheeled,
    "mj_mix": _mix,
    "mj_mix_effort_only": lambda w: _mix(w, "effort = 10"),
    "mj_mix_velocity_only": lambda w: _mix(w, "velocity_deg_s = 90"),
    "mj_mix_no_actuators": lambda w: _mix(w, tail='\n[mujoco]\nactuators = "none"\n'),
}


def _read(path: Path) -> str:   # 「由 Furdf <版本> 生成」那一行每个版本都不同，不比
    lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
    return NOISE.sub("0", "".join(x for x in lines if not x.startswith("<!-- 由 Furdf ")))


def build_texts(name: str, work: Path) -> dict[str, str]:
    """在空文件夹 work 里构建到 mjcf 步，返回三份文本，键是 FILES。"""
    config = CASES[name](work)
    code = cli.main(["build", "--config", str(config), "--until", "mjcf"])
    assert code == 0, f"{name} 构建失败，返回 {code}"
    urdf, = work.glob("*.urdf")
    return {"robot.urdf": _read(urdf), "robot.xml": _read(urdf.with_suffix(".xml")), "scene.xml": _read(work / "scene.xml")}


def saved_texts(name: str) -> dict[str, str]:
    return {f: _read(GOLDEN / name / f) for f in FILES}
