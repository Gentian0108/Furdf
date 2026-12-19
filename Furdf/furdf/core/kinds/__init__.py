from typing import Protocol, Sequence

from ..diag import Diagnostics
from ..names import PartPattern
from ..structure import Structure, Target
from ..vec import Vec


class ResolveContext(Protocol):
    structure: Structure
    diags: Diagnostics
    front: Vec
    up: Vec
    def find_one(self, pattern: PartPattern, where: str) -> "Target | None": ...
    def find_all(self, patterns: Sequence[PartPattern], where: str) -> "list[Target]": ...


from . import anchors, origins, directions, joint_types, grounds  # noqa: E402,F401
