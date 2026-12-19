"""假 adsk 共用的底座：异常、测试开关记录、受保护的对象基类。"""


class FakeCrash(BaseException):
    """模拟 Fusion 进程死掉：继承 BaseException，产品代码的 except Exception 接不住。"""


class FakeReadOnlyError(AttributeError):
    """改了用户的设计（属性、designType、显示单位、bRepBodies.add、deleteMe、关文档）时抛；临时文档的设计里都允许。"""


class FakeState:
    """design.fake：测试开关和调用记录（产品代码不许碰）。用户设计和它开出来的临时文档的设计共用同一个。"""

    def __init__(self):
        self.crash_on = None
        self.fail_bodies = set()
        self.stl_unit = None
        self.bodies_folder_off = set()
        self.face_reads = {}
        self.calls = []
        self.warmup_calls = []
        self.temp_docs = []
        self.max_bodies_alive = 0
        self.stl_ignore_deviation = False
        self.reference_radius_mm = None
        self._execs = 0       # 全部 execute 的次数（含参考圆柱），给 stl_ignore_deviation 的整数用
        self._real_execs = 0  # 对真实体的 execute 次数，给 crash_on 用
        self._alive = 0       # 临时文档里现在活着的实体个数


def _init(obj, **kw):
    for k, v in kw.items():
        object.__setattr__(obj, k, v)


class _Obj:
    """属性只能是类里定义过的名字（真接口没有的名字赋值抛 AttributeError）；
    所属设计（_design）是用户的设计时，写任何属性都抛 FakeReadOnlyError。以 _ 开头的内部状态不受限。"""
    _design = None

    def __setattr__(self, name, value):
        if not name.startswith("_"):
            if not hasattr(type(self), name):
                raise AttributeError(f"{type(self).__name__} 没有属性 {name}（假 Fusion 只有 API_SURFACE 里的名字）")
            d = self._design
            if d is not None and not d.is_temp:
                raise FakeReadOnlyError(f"不许改用户的设计：{type(self).__name__}.{name}")
        object.__setattr__(self, name, value)


class _Strict:
    """纯对象（对话框、几何值）的底座：和 _Obj 同一条规则，类里没定义过的公开名字赋值抛 AttributeError（读本来就抛）。
    所以每个公开属性都要在类里先声明（API_SURFACE 里的名字，或少数标明「测试记录」的名字）；以 _ 开头的内部状态不受限。"""

    def __setattr__(self, name, value):
        if not name.startswith("_") and not hasattr(type(self), name):
            raise AttributeError(f"{type(self).__name__} 没有属性 {name}（假 Fusion 只有 API_SURFACE 里的名字）")
        object.__setattr__(self, name, value)
