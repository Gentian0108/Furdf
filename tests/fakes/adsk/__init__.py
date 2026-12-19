"""假 Fusion（adsk）：sys.modules 里的 adsk 就指到这个包，adsk.core / adsk.fusion 指到同目录的 core.py / fusion.py。
只含真接口里查得到的名字（见 build.API_SURFACE）；用户的设计只读，临时文档里的设计可写。"""


def doEvents():
    """真接口的 adsk.doEvents()：让 Fusion 处理界面事件。假的什么也不做。"""


def __getattr__(name):
    if name in ("API_SURFACE", "FakeCrash", "FakeReadOnlyError", "design_from_dict", "real_api_dir", "missing_in_real_api"):
        from . import build
        return getattr(build, name)
    raise AttributeError(f"module 'adsk' has no attribute {name!r}")
