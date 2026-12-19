from pathlib import Path

import pytest

from helpers.blender_run import BLENDER

HERE = Path(__file__).parent


def pytest_collection_modifyitems(config, items):
    for item in items:
        if HERE in Path(str(item.fspath)).parents:
            item.add_marker(pytest.mark.blender)
            if BLENDER is None:
                item.add_marker(pytest.mark.skip(reason="本机找不到 Blender；可用环境变量 FURDF_BLENDER 指定"))
