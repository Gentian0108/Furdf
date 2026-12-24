"""问题收集与错误码。纯标准库。

错误码表 CODES 是写死的，逐条照抄计划 0 §11（唯一来源）；测试里逐行比对。
"""
import enum
from dataclasses import dataclass
from typing import Iterable


class Level(enum.Enum):
    ERROR = "error"
    WARNING = "warning"
    INFO = "info"


@dataclass(frozen=True)
class Diagnostic:
    level: Level
    code: str  # 如 "E201"
    where: str  # 配置里的位置，如 "joint[shoulder_pan].axis.part"；和配置无关时为 ""
    message: str
    hint: str = ""
    candidates: tuple[str, ...] = ()


CODES: dict[str, str] = {
    "E101": "配置文件不是 UTF-8",
    "E102": "TOML 语法错误",
    "E103": "未知的键（提示相近的键名）",
    "E104": "名字重复（不区分大小写）",
    "E105": "名字里有不允许的字符",
    "E106": "单位键缺失或冲突",
    "E107": "转动或滑动关节没写限位",
    "E108": "未知的写法或类型，或这种写法不能用在这里（列出可用的）",
    "E109": "front / up 不合法或互相平行",
    "E110": "必填的键缺失",
    "E111": "值的类型或范围不对，或互斥的键同时出现",
    "E112": "footprint 要求有地面，但 ground 是 none",
    "W101": "零位读数在这个关节的限位之外",
    "E201": "写的零件一个都没命中",
    "E202": "单值字段命中了多个零件",
    "E203": "同一深度被两条规则认领",
    "E204": "有零件没人认领",
    "E205": "就近归并时距离超过上限",
    "E206": "同一深度被两条质量规则命中",
    "W201": "一条规则一个零件都没命中",
    "I201": "认领被更深的规则或传感器覆盖",
    "I202": "按空间位置归属的零件",
    "I203": "被排除的零件",
    "E301": "锚点找不到",
    "E302": "锚点或方向有歧义（有并列的候选）",
    "E303": "这种写法不能用在镜像零件上",
    "E304": "方向退化（零向量、两轴平行、无法定正负、没有出发点、三轴不是右手系）",
    "E305": "关节需要轴线上的点或原点，但没有给",
    "E306": "给的轴不够定出坐标系",
    "W301": "正交化时调整超过 1°",
    "W302": "关节原点不在轴线上，已投影到轴线",
    "I301": "正交化的说明（保了哪根、调了哪根、调了多少度）",
    "I302": "镜像零件上用了点线类锚点",
    "I303": "关节轴正方向是按默认规则推断的",
    "I304": "[base].origin 没写，用了设计坐标原点",
    "E401": "关节树有多个根",
    "E402": "关节树有环",
    "E403": "有孤立的 link",
    "E404": "关节、传感器或 [base].link 引用了不存在的 link",
    "E405": "一个 link 有两个父关节",
    "E406": "mimic 指向不存在的关节、指向自己或成环",
    "E407": "mimic 的主动或从动关节是 fixed",
    "E408": "[base].link 不是关节树的根",
    "E501": "标定跨过活动关节但没给关节值",
    "E502": "标定引用的坐标系或关节不存在，或不能被标定（如根 link）",
    "E503": "标定文件格式错误",
    "E504": "几条标定记录互相牵连，按依赖顺序做一遍后对不上",
    "W501": "标定值和 CAD 推算值差得很大（平移 > 20 mm 或角度 > 5°）",
    "I501": "标定值和 CAD 推算值的差",
    "E601": "未知的传感器类型",
    "E602": "传感器外壳尺寸或朝向和条目对不上",
    "E603": "传感器库条目落在镜像零件上",
    "E604": "传感器条目文件格式错误",
    "E605": "电机条目文件格式不对",
    "E606": "没有这个电机型号",
    "W601": "传感器条目未核实",
    "W602": "电机条目还没核实过",
    "E701": "文件格式名、版本或编码不对，或内容读不懂",
    "E702": "找不到、读不了或写不了需要的文件，或候选不唯一（配置、结构清单、标定文件、本次的 URDF、输出文件夹等）",
    "E703": "缓存和当前设计不符",
    "E704": "已有一个构建在跑",
    "E705": "这一步需要在 Blender 里运行",
    "E706": "找不到 Blender",
    "E707": "网格缓存或网格测量结果缺失、不完整或精度不够",
    "E708": "Blender 版本太旧",
    "E709": "环境自检没通过",
    "E710": "URDF 和预览的自查没通过",
    "E711": "比对没有任何同名的项（含 anchor 不在两边）",
    "E712": "比对有行超出容差",
    "W701": "有零件的网格偏差超限",
    "W702": "关节限位里的最大力或最大速度用了占位值",
    "W703": "比对时有对不上名字的项",
    "W704": "有实体导不出网格，已跳过",
    "W705": "有些 link 的网格读不了，没比网格位置",
    "I701": "地面高度在构建时才确定",
    "I702": "活动关节需要有人发布关节状态",
    "I703": "这一步没有登记，已跳过",
    "I704": "还没有网格缓存，这次不出网格",
    "E801": "整机总重配不平（规则给的质量已超过总重，或没有能按比例缩放的零件）",
    "E802": "附加的 XML 片段读不懂",
    "E803": "嵌套的质量规则对不上（外层总重减去里面的质量后为负，或有剩余却没有实体可分）",
    "W801": "有零件的 link 总质量为 0，没写 inertial",
    "W802": "有实体质量为 0（面实体或材料密度为 0），没算进质量",
    "W803": "有零件用的是文档默认材料，质量可能不对",
    "W804": "质量自查没通过：逐个实体合成的结果和 Fusion 整机总量对不上",
    "W805": "link 的惯量不合理（不是正定，或不满足三角不等式）",
    "W806": "CAD 姿态下不相邻的 link 网格互相穿插",
    "I801": "质量规则落在没有体积或密度的实体上，形状按包围盒估算",
    "I802": "用整机总重配平：材料兜底部分的缩放系数",
    "I803": "CAD 姿态下相邻的 link 网格互相穿插",
    "E901": "MJCF 和同次构建的 URDF 结构对不上（Furdf 自己的问题）",
    "E902": "MuJoCo 编译 scene.xml 失败（Furdf 自己的问题）",
    "E903": "[[mujoco.actuator]] 引用了不存在的关节、写给了不能配执行器的关节，或 kp/kv 和关节类型不配",
    "E904": "没找到装了 coacd 的 Python（MuJoCo 输出需要它）",
    "E905": "CoACD 凸分解某个 link 失败",
    "W901": "凸分解以后胖度仍超过阈值",
    "W902": "会动的 link 没质量，补了最小质量",
    "W903": "MuJoCo 2 秒仿真不稳定",
    "W904": "执行器带动的惯量太小，用了下限",
    "I901": "没找到 mujoco，`pip install mujoco` 后重新构建就会补做这项检查",
}


_PREFIX = {Level.ERROR: "E", Level.WARNING: "W", Level.INFO: "I"}
_LABEL = {Level.ERROR: "错误", Level.WARNING: "警告", Level.INFO: "提示"}


class Diagnostics:
    def __init__(self) -> None:
        self._items: list[Diagnostic] = []

    def _add(self, level: Level, code: str, where: str, message: str, hint: str,
             candidates: Iterable[str]) -> None:
        CODES[code]  # 没登记抛 KeyError
        if code[0] != _PREFIX[level]:
            raise ValueError(f"{code} 不能用 {level.value} 级别记录")
        self._items.append(Diagnostic(level, code, where, message, hint, tuple(candidates)))

    def error(self, code: str, where: str, message: str, hint: str = "",
              candidates: Iterable[str] = ()) -> None:
        self._add(Level.ERROR, code, where, message, hint, candidates)

    def warn(self, code: str, where: str, message: str, hint: str = "",
             candidates: Iterable[str] = ()) -> None:
        self._add(Level.WARNING, code, where, message, hint, candidates)

    def info(self, code: str, where: str, message: str, hint: str = "",
             candidates: Iterable[str] = ()) -> None:
        self._add(Level.INFO, code, where, message, hint, candidates)

    @property
    def items(self) -> list[Diagnostic]:
        return list(self._items)

    @property
    def has_errors(self) -> bool:
        return any(i.level is Level.ERROR for i in self._items)

    def codes(self) -> list[str]:
        return [i.code for i in self._items]

    def extend(self, other: "Diagnostics") -> None:
        self._items.extend(other._items)

    def __eq__(self, other: object) -> bool:
        return isinstance(other, Diagnostics) and self._items == other._items

    def to_json(self) -> list[dict]:
        return [{"level": i.level.value, "code": i.code, "where": i.where, "message": i.message,
                 "hint": i.hint, "candidates": list(i.candidates)} for i in self._items]

    @staticmethod
    def from_json(data: list[dict]) -> "Diagnostics":
        d = Diagnostics()
        for e in data:
            d._add(Level(e["level"]), e["code"], e["where"], e["message"],
                   e.get("hint", ""), e.get("candidates", ()))
        return d

    def format_text(self, max_candidates: int = 10) -> str:
        if not self._items:
            return "没有问题"
        lines: list[str] = []
        for level in (Level.ERROR, Level.WARNING, Level.INFO):
            for i in self._items:
                if i.level is not level:
                    continue
                head = f"[{_LABEL[level]} {i.code}] "
                lines.append(head + (f"{i.where}：{i.message}" if i.where else i.message))
                if i.hint:
                    lines.append(f"    改法：{i.hint}")
                if i.candidates:
                    n = len(i.candidates)
                    lines.append("    候选：" if n <= max_candidates
                                 else f"    候选（共 {n} 个，只列前 {max_candidates} 个）：")
                    lines.extend(f"      - {c}" for c in i.candidates[:max_candidates])

        def count(lv: Level) -> int:
            return sum(i.level is lv for i in self._items)

        lines.append(f"共 {count(Level.ERROR)} 个错误、{count(Level.WARNING)} 个警告、{count(Level.INFO)} 个提示")
        return "\n".join(lines)


class FurdfError(Exception):
    def __init__(self, diagnostics: Diagnostics):
        super().__init__(diagnostics.format_text())
        self.diagnostics = diagnostics


def fail(code: str, where: str, message: str, hint: str = "") -> FurdfError:
    """用法：raise fail(...)"""
    d = Diagnostics()
    d.error(code, where, message, hint)
    return FurdfError(d)
