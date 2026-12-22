# 来源

这个目录里的文件原样取自 MuJoCo Menagerie（MuJoCo 官方模型库）的 `robotstudio_so101`：

- 仓库：https://github.com/google-deepmind/mujoco_menagerie
- 目录：`robotstudio_so101/`
- 提交：`c78175e250ba36b0c131b8886bdce64eb77bb22a`（2026-12-13）
- 许可证：Apache License 2.0，全文见同目录的 `LICENSE`
- 取了哪些：`so101.xml`、`scene.xml`、`README.md`、`LICENSE`，内容未改。没有取网格（`assets/`）和图片，所以这份模型不能直接在 MuJoCo 里打开。

用途：Furdf 0.4 验收时，拿 Furdf 从 SO-101 导出的 MJCF 和它对比关节个数、轴向、限位和总质量（`tests/acceptance/test_arm_acceptance.py`），差别人工核对后记进上一级的 `acceptance.json`。

| 文件 | sha256 |
|---|---|
| `so101.xml` | `982c02c027ec0c62d3459d0a6eb00dfb7dc13a451992e72ce99addc71f209805` |
| `scene.xml` | `d3037f0fd36b61a9b6805b2c79831e7a392276d0f490145d01f718542eee9150` |
| `README.md` | `e2344e7c14290bed85c7907247aecb8bf6cb4392e3de0d7c45680efe9bb9b5a9` |
| `LICENSE` | `c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4` |
