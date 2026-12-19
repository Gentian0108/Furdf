from furdf.core import names
from furdf.core.diag import Diagnostics
from furdf.core.structure import Target
class FakeContext:
    def __init__(self, structure, front=(1.0, 0.0, 0.0), up=(0.0, 0.0, 1.0)):
        self.structure = structure; self.diags = Diagnostics(); self.front = front; self.up = up
    def _matches(self, pattern):
        s = self.structure; out = []
        for inst in s.instances[1:]:
            if pattern.kind == "name":
                text = s.comp_name(inst.id)
            elif pattern.kind == "instance":
                text = names.normalize(inst.name)
            else:
                raise NotImplementedError("FakeContext 不支持 path 写法")
            if not names.wildcard_match(pattern.segments[0], text):
                continue
            if pattern.body is None:
                out.append(Target(inst.id, None))
            else:
                out.extend(Target(inst.id, b.index) for b in s.component_of(inst.id).bodies if names.normalize(b.name) == pattern.body)
        return out
    def find_all(self, patterns, where):
        out = []
        for p in patterns:
            out.extend(t for t in self._matches(p) if t not in out)
        if not out:  # 计划 0 §7：一个都没有时由上下文报 E201，调用方不另报
            self.diags.error("E201", where, "写的零件一个都没命中", candidates=[p.raw for p in patterns])
        return out
    def find_one(self, pattern, where):
        found = self._matches(pattern)
        if len(found) == 1:
            return found[0]
        cands = ["/".join(self.structure.instances[t.instance].path) for t in found]
        if not found:
            self.diags.error("E201", where, f"没有零件匹配「{pattern.raw}」")
        else:
            self.diags.error("E202", where, f"「{pattern.raw}」命中了 {len(found)} 个零件，需要恰好 1 个", candidates=cands)
        return None
