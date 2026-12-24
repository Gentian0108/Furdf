# 扩展指南

Furdf 里每一种「写法」都是一个小模块，加一种新的就是加一个文件或往现有文件里加一个登记，不用动流程本身。下表一行一种扩展，改完记得看表后的收尾三件事。

| 想加什么 | 改哪里 | 要点 |
|---|---|---|
| 新锚点（从零件上取点、轴、面的新办法） | `Furdf/furdf/core/kinds/anchors.py` | 声明新写法并登记；新写法需要的新几何特征（比如新的面类型）要让 Fusion 端扫出来，再动 `Furdf/furdf/fusion/scan.py` |
| 新轴向写法（关节轴或坐标轴怎么指定） | `Furdf/furdf/core/kinds/directions.py` | 声明新写法并登记 |
| 新关节类型 | `Furdf/furdf/core/kinds/joint_types.py` | 声明类型并登记；预览里怎么转、怎么动，加到 `Furdf/furdf/blender/preview.py` |
| 新地面取法（`base.ground` 的新值） | `Furdf/furdf/core/kinds/grounds.py` | 声明新写法并登记 |
| 新传感器 | `Furdf/sensors/` | 加一个 TOML 条目，格式照已有的那个；不用写代码 |
| 新电机 | `Furdf/motors/` | 加一个 TOML 条目，写法见使用说明的「本地电机库」；不用写代码 |
| 新输出（流程里多一个产物） | `Furdf/furdf/core/pipeline.py` | 只在核心层（不用 Blender）里做的步骤：在这里登记一个 `Step`，并把步骤名加进同一个文件里的 `STEP_ORDER`（放在它该跑的位置）；`Furdf/furdf/core/report.py` 里也有一份自己的步骤顺序（`STEP_ORDER`，因为不能 import pipeline），要同步改。`run_pipeline` 和 `--until` 只认 `STEP_ORDER` 里的名字，只登记不加就永远不会运行。要用 Blender 的步骤看下一行 |
| 新的 Blender 步骤 | `Furdf/furdf/blender/steps.py` | 在这里登记；步骤本身放 `Furdf/furdf/blender/` 下新建一个文件。还要把步骤名加进 `Furdf/furdf/core/pipeline.py` 的 `STEP_ORDER`（放在该跑的位置）和 `BLENDER_STEPS`，并同步改 `Furdf/furdf/core/report.py` 里自己那份 `STEP_ORDER`，否则不会运行 |
| 新线索词（零件名里出现什么词就列为候选关节轴） | `Furdf/spec/joint_clues.toml` | 往里加一条 `[[clue]]`：`kind`、`suggest`、`words`、`patterns`。只有数字、最后两位是内径代号的轴承型号（6204）写进 `bore_patterns`：零件上有直径不小于内径的圆柱面才算，免得把 ISO 7045 螺丝当成轴承 |

## 新写法类要声明什么

锚点、轴向、关节类型、地面取法这四类，每个新写法都是一个类，要声明这些：

- `category`：属于哪一类（锚点、轴向……）。
- `name`：配置里写的名字。
- `keys`：它接受哪些键，以及每个键的含义。
- `doc`：一两句说明，会原样进 `docs/format.md`。
- `example`：一个能放进配置的写法例子，会进 `docs/format.md`，也会被测试检查。
- `valid_on_mirrored`：能不能用在镜像零件上。拿不准就写不能。

写好后加 `@register`。照同一个文件里已有的写法抄最稳。

## 收尾三件事

1. 加单元测试：放在 `tests/unit/`，照同类已有的测试写。
2. 运行 `tools/gen_docs.py`（用 `python3` 执行），重新生成配置格式说明。
3. 提交新的 `docs/format.md`；它过期时，测试会直接失败。

跑测试：`tools/t`（Python 3.11），再 `PY=3.14 tools/t`（3.14）。在装了 Blender 的机器上，`tests/blender` 要真的 CoACD：`COACD=1 tools/t`；`MJ=1` 再加上加载 MuJoCo 的测试。两者第一次都会通过 uv 下载对应的包。
