# 安装 Furdf 的两个 skill

本目录提供两个配套的通用智能体 skill，推荐把两个文件夹一起复制或软链接到 `~/.agents/skills/`（即 `~/.agents/skills/furdf` 与 `~/.agents/skills/furdf-auto`），或你的智能体规定的 skill 目录：

- `furdf/`：逐项问答精细配置模式（支持 Fusion 导出或 `import-step` 直接导入 `.step` / `.stp`）。按步骤向你确认朝向、关节电机、零位、质量与传感器手册出处，适合精细核对与局部调优。
- `furdf-auto/`：免打扰全自动出成品模式。直连本机 Fusion 官方本地 MCP 静默取图或免 Fusion 直接导入 `.step` / `.stp` 装配体，免手动点弹窗、免中途停顿问答，一口气生成 URDF、MuJoCo 模型与 3D 网页预览，最后一次性列出假设与待确认项；内部复用 `furdf` 的全部配置与核对规范，需两个文件夹同时安装。

各家智能体的 skill 目录见仓库 README「三种填配置的办法」里的「skill 装在哪」。
智能体不支持这种格式时，改用工作文件夹里的 `prompt.md`。
