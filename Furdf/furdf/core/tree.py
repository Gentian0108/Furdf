"""关节树：结构检查、mimic 检查、两个 link 之间的路径、正运动学。"""
from collections.abc import Collection, Sequence

from .diag import Diagnostics
from .model import JointModel
from .schema import get_kind
from .vec import Frame


def _fmt_names(names: Sequence[str]) -> str:
    return "、".join(names)


def check_tree(link_names: Sequence[str], joints: Sequence[JointModel], diags: Diagnostics) -> str | None:
    links = list(link_names)
    known = set(links)
    bad = False
    for j in joints:
        for role, link in (("parent", j.parent), ("child", j.child)):
            if link not in known:
                diags.error("E404", f"joint[{j.name}].{role}", f"关节 {j.name} 的 {role} 引用了不存在的 link：{link}", "检查拼写", candidates=links[:10])
                bad = True
    parent_joint: dict[str, JointModel] = {}
    for j in joints:
        if j.child not in known:
            continue
        if j.child in parent_joint:
            first = parent_joint[j.child].name
            diags.error("E405", f"joint[{j.name}].child", f"link {j.child} 有两个父关节 {first}、{j.name}：URDF 只能表达树，闭环机构请删掉其中一个关节",
                        candidates=(first, j.name))
            bad = True
        else:
            parent_joint[j.child] = j
    if bad:
        return None
    used = {j.parent for j in joints} | {j.child for j in joints}
    if len(links) > 1:
        lonely = [n for n in links if n not in used]
        if lonely:
            diags.error("E403", "", f"有孤立的 link（不在任何关节里）：{_fmt_names(lonely)}", "给它加一个关节，或把它的零件并进别的 link", candidates=lonely)
            return None
    roots = [n for n in links if n not in parent_joint]
    if len(roots) > 1:
        diags.error("E401", "", f"关节树有多个根：{_fmt_names(roots)}", "URDF 只能有一个根 link；用关节把它们连起来", candidates=roots)
        return None
    children: dict[str, list[str]] = {}
    for j in joints:
        children.setdefault(j.parent, []).append(j.child)
    reached: set[str] = set()
    if roots:
        stack = [roots[0]]
        while stack:
            n = stack.pop()
            if n not in reached:
                reached.add(n)
                stack.extend(children.get(n, ()))
    stuck = [n for n in links if n not in reached]
    if not roots or stuck:
        loop = [j.name for j in joints if j.child in stuck] if roots else [j.name for j in joints]
        diags.error("E402", "", f"关节树有环，环上的关节：{_fmt_names(loop)}", "删掉其中一个关节", candidates=loop)
        return None
    return roots[0]


def check_mimic(joints: Sequence[JointModel], diags: Diagnostics) -> bool:
    by_name = {j.name: j for j in joints}
    ok = True
    in_cycle: set[str] = set()
    for j in joints:
        if j.mimic is None:
            continue
        where = f"joint[{j.name}].mimic"
        m = by_name.get(j.mimic.joint)
        if m is None or m is j:
            what = "自己" if m is j else f"不存在的关节 {j.mimic.joint}"
            diags.error("E406", where, f"关节 {j.name} 的 mimic 指向{what}", "mimic 的 joint 要写另一个已有关节的名字", candidates=list(by_name)[:10])
            ok = False
            continue
        if j.type == "fixed" or m.type == "fixed":
            fixed = j.name if j.type == "fixed" else m.name
            diags.error("E407", where, f"关节 {j.name} 的 mimic 涉及 fixed 关节 {fixed}：fixed 关节不能做主动或从动")
            ok = False
    for j in joints:  # 成环：沿 mimic 链走，走回自己就是环；一个环只报一次
        if j.mimic is None or j.name in in_cycle:
            continue
        chain, cur = [j.name], by_name.get(j.mimic.joint)
        while cur is not None and cur is not j and cur.mimic is not None and cur.name not in chain:
            chain.append(cur.name)
            cur = by_name.get(cur.mimic.joint)
        if cur is j and len(chain) > 1:
            in_cycle.update(chain)
            diags.error("E406", f"joint[{j.name}].mimic", f"mimic 成环：{' → '.join(chain + [j.name])}", "断开其中一个 mimic", candidates=chain)
            ok = False
    return ok


def mimic_gain(slave: JointModel, master: JointModel) -> float:
    return get_kind("joint_type", slave.type)().to_internal_multiplier(slave.mimic.multiplier, get_kind("joint_type", master.type)())


def path_between(joints: Sequence[JointModel], a: str, b: str) -> list[JointModel]:
    parent_joint = {j.child: j for j in joints}

    def up(link: str) -> list[JointModel]:
        out = []
        while link in parent_joint:
            out.append(parent_joint[link])
            link = parent_joint[link].parent
        return out

    ua, ub = up(a), up(b)
    names_a = [a] + [j.parent for j in ua]
    names_b = [b] + [j.parent for j in ub]
    common = next((n for n in names_a if n in names_b), None)
    if common is None:
        raise ValueError(f"link {a} 和 {b} 不在同一棵树里")
    return ua[:names_a.index(common)] + list(reversed(ub[:names_b.index(common)]))


def fk(joints: Sequence[JointModel], root: str, q: dict[str, float]) -> dict[str, Frame]:
    by_name = {j.name: j for j in joints}

    def value(j: JointModel, seen: tuple[str, ...] = ()) -> float:
        m = by_name.get(j.mimic.joint) if j.mimic else None
        if m is None or j.name in seen:
            return q.get(j.name, 0.0)
        return mimic_gain(j, m) * value(m, seen + (j.name,)) + j.mimic.offset

    children: dict[str, list[JointModel]] = {}
    for j in joints:
        children.setdefault(j.parent, []).append(j)
    frames = {root: Frame.identity()}
    stack = [root]
    while stack:
        link = stack.pop()
        for j in children.get(link, ()):
            if j.child in frames:  # 防环（树应当先过 check_tree）
                continue
            moved = get_kind("joint_type", j.type)().motion(j.origin, j.axis or (0.0, 0.0, 1.0), value(j))
            frames[j.child] = frames[link].compose(moved)
            stack.append(j.child)
    return frames


def adjacent_pairs(joints: Sequence[JointModel], meshed_links: Collection[str]) -> set[tuple[str, str]]:
    """穿插检查里算"相邻"的 link 对：两个都有网格，且一个是另一个的祖先、中间隔着的 link 都没有网格（只有坐标系的 link 不算隔开）。
    兄弟 link 不相邻。返回的每一对排成 (小, 大)。"""
    parent = {j.child: j.parent for j in joints}
    out: set[tuple[str, str]] = set()
    for child in meshed_links:
        up, seen = parent.get(child), {child}
        while up is not None and up not in seen:
            if up in meshed_links:
                out.add((min(up, child), max(up, child)))
                break
            seen.add(up)
            up = parent.get(up)
    return out


def find_cycle(edges: Sequence[tuple[str, str]]) -> list[str]:
    """在有向边 (parent, child) 里找环；有环按输入顺序确定性返回首条闭环如 ["a", "b", "a"]，无环返回 []。"""
    children: dict[str, list[str]] = {}
    nodes: list[str] = []
    seen_nodes: set[str] = set()
    for parent, child in edges:
        children.setdefault(parent, []).append(child)
        for node in (parent, child):
            if node not in seen_nodes:
                seen_nodes.add(node)
                nodes.append(node)
    color: dict[str, int] = {}  # 未访=absent，1=栈中，2=已完成
    for start in nodes:
        if color.get(start, 0) != 0:
            continue
        color[start] = 1
        path = [start]
        pos = {start: 0}
        frames = [(start, 0)]
        while frames:
            u, idx = frames[-1]
            kids = children.get(u, ())
            if idx >= len(kids):
                frames.pop()
                path.pop()
                pos.pop(u)
                color[u] = 2
                continue
            frames[-1] = (u, idx + 1)
            v = kids[idx]
            state = color.get(v, 0)
            if state == 1:
                return [*path[pos[v]:], v]
            if state == 0:
                color[v] = 1
                pos[v] = len(path)
                path.append(v)
                frames.append((v, 0))
    return []
