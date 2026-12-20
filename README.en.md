# Furdf

[中文](README.md) | English

![Furdf demo: one config lights up each link, and the exported joints move](docs/media/furdf-promo.en.gif)

Furdf turns a robot assembly in Autodesk Fusion into a URDF (the robot description format used by most robot simulators and motion-planning tools). It is driven by a TOML config you write, and it never modifies your CAD design. One run inside Fusion gives you the URDF, decimated meshes, a Blender preview with movable joints, and a check report.

It covers appearance, joints, mass and collision: how parts are grouped into links, joint axes and origins, sensor frames, visual and collision meshes, and the mass and inertia of every link. It does not estimate friction or damping and does not write simulator plugins; add those by hand, or paste them in with `extra_xml`. This is the main difference from tools like fusion2urdf that generate Gazebo plugins.

> The detailed documentation and the Furdf user interface are in Chinese. This page covers what Furdf is, how to install it and how to get a first URDF out.

## 🤖 What it is

- **Config-driven:** you state which parts belong to which link and how links are joined; Furdf builds exactly that, and the same config can be rerun any time.
- **Read-only on your CAD:** Furdf only reads the design. Mesh export happens in a temporary document it creates and closes itself.
- **One run, all outputs:** `<robot>.urdf`, `meshes/`, `<robot>_preview.blend`, `report.md` (check report) and `renders/` (images from four fixed views).
- **Docs (Chinese):** config format in [docs/format.md](docs/format.md), daily use and commands in [docs/usage.md](docs/usage.md), adding new options or sensors in [docs/extending.md](docs/extending.md).

## ⚖️ How it compares to existing open-source tools

The existing open-source Fusion exporters (fusion2urdf and its forks, ACDC4Robot, ExportURDF, fusion360descriptor, FusionSDF) all work the same way: they read the Fusion joints already modelled in the design. Before exporting, you reshape the design to suit the tool: one component per link, every joint created in Fusion, the base renamed or grounded, and a rigid group wherever several parts form one link.

Furdf takes the other route: which parts form a link and where the joints are is written in the config, and the design stays as it is. What that buys you:

- **No joints to model in CAD, no component tree to rearrange.** An assembly imported from STEP with no joints at all works as is; the SO-101 in `examples/arm/` was done that way. A joint axis points at geometry the design already has, such as "the largest cylinder on this servo".
- **The design file is read-only.** The fusion2urdf README tells you to copy the design first because the script changes the model. Furdf exports inside a temporary document it creates and closes afterwards.
- **Results come with checks.** Every build writes a check report, renders from four fixed views and a Blender preview with draggable joints. With a reference URDF at hand, `compare` lists the differences in frames, joint axes, meshes and inertia.
- **The config is a text file.** It goes into version control and diffs cleanly; when the design changes, rerun the same config. An LLM can draft it for you (prompt pack and agent skill).
- **Meshes are decimated to a deviation limit.** At most 0.1 mm by default (`mesh_max_dev_mm`), so no separate decimation pass in another program.
- **Mass can follow rules.** Bought parts by datasheet mass, printed parts by material density, each recorded in the config with its source. Parts without a rule use their Fusion material and are listed in the report.
- **Plain URDF only.** Not tied to one simulator; no launch files or plugins are generated.

When another tool is the better fit:

- The joints in your design are already modelled cleanly: a tool that reads them needs no config and is quicker.
- You need SDF or MJCF: ACDC4Robot and FusionSDF write them directly; Furdf writes URDF only.
- You want ready-made simulator launch files: fusion2urdf and similar tools generate them; Furdf does not.
- You do not want to install Blender: Furdf needs it for decimation and the preview.

What each tool does is taken from its own README, checked on 2026-12-18:

| Tool | What its README says | Source |
|---|---|---|
| fusion2urdf | Warns "This script will change your model" and asks for a copy first; nested components unsupported; base must be renamed `base_link`; rigid, slider and revolute joints only | https://github.com/syuntoku14/fusion2urdf |
| ACDC4Robot | Writes URDF, SDF and MJCF; components are connected into one tree with Fusion joints | https://github.com/bionicdl-sustech/ACDC4Robot |
| ExportURDF | Each link is a top-level component, connected with Fusion joints; does not modify the design | https://github.com/david-dorf/ExportURDF |
| fusion360descriptor | Reads Fusion joints and rigid groups; previews joint relationships before export; export settings can be saved as YAML | https://github.com/cadop/fusion360descriptor |
| FusionSDF | Writes SDF; each link is a component, and a rigid group becomes one link | https://github.com/andreasBihlmaier/FusionSDF |

## 🧰 Requirements

- Fusion (Windows or Mac).
- Blender, used in the background for the preview and mesh decimation. Furdf finds it on its own; see the FAQ in `docs/usage.md` if it doesn't.
- No separate Python install: Fusion and Blender bring their own.

## 📦 Install into Fusion

1. Get Furdf, either way:
   - Without git: download `Furdf-<version>.zip` from [Releases](https://github.com/Gentian0108/Furdf/releases/latest) and unzip it.
   - With git: `git clone https://github.com/Gentian0108/Furdf.git`.
2. In Fusion press `Shift+S` to open **Scripts and Add-Ins**, click **+**, choose **Script or add-in from my computer**, and pick the unzipped or cloned `Furdf/` folder.
3. To update later, replace the old folder with the newly unzipped one in the same place, or run `git pull` in the repository folder. Either way there is no need to add it to Fusion again.

## 🚀 First URDF in three steps

1. Open your assembly in Fusion and run Furdf. In the dialog choose **否（只生成填写材料）** ("No — only generate the fill-in materials") and pick an empty work folder. After a few dozen seconds the folder holds `structure.txt` (part tree and candidate joint axes), `prompt.md` (a prompt pack for language models), `furdf_format.md` (the format reference) and `config_template.toml`.
2. Save the template as `<robot>.toml` and fill it in using `structure.txt`. Then run `./rerun.command check` in the work folder (`rerun.bat check` on Windows) and fix what it reports until there are no errors.
3. Run Furdf again, choose **是（导出并构建）** ("Yes — export and build"), pick the work folder and the config, and wait for the summary. Exporting a full robot takes about a minute; Fusion briefly shows an extra untitled document tab while exporting.

Outputs go next to the config file by default. A complete example is in `examples/arm/` (config, reference URDF, acceptance record, report and renders; download the STEP file as described in its SOURCE.md and open it in Fusion before building).

## 📝 Three ways to write the config

1. **By hand,** following `structure.txt` and `furdf_format.md` (the same content as [docs/format.md](docs/format.md)), then run `check`.
2. **With any language model:** paste the whole `prompt.md` from the work folder into a chat, save only the TOML code block from the reply as your config, then run `check`.
3. **With a coding agent** that can read and write files and run commands: install the Furdf skill (see [skill/README.md](skill/README.md); the skill itself is `skill/furdf/SKILL.md`) and let the agent draft and debug the config. The table of skill folders for each agent is in the Chinese README.

## 🔁 Rerun after editing the config

Double-click `rerun.command` (`rerun.bat` on Windows) in the work folder, or run it in a terminal with a subcommand, for example `./rerun.command check`. The six subcommands (`build`, `check`, `compare`, `calib-add`, `selftest`, `materials`) and their options are listed in [docs/usage.md](docs/usage.md). Config changes don't need Fusion; only a changed design needs another export from Fusion.

## 📋 Status and known limits

Version 0.3.0 (mass and inertia since 0.2.0; collision meshes, an overlap check at the CAD pose, an optional `[gazebo]` table and extra XML since 0.3.0).

- Not yet tested on Windows.
- Blender: tested on 5.2.3 only (4.2 should work according to its API docs, untested).
- The 60000-character prompt pack limit is a default that has not been tried on real models yet.
- Checked on a real wheeled robot (frames, mass) whose data is not public, and on the open-source SO-101 arm (joints, mass, collision) in `examples/arm/`.

## 🛠️ Development

- Tests: install [uv](https://docs.astral.sh/uv/), then run `tools/t` (Python 3.11 by default) or `PY=3.14 tools/t`. Tests that need Blender or local acceptance data skip with a reason when those are missing.
- Continuous integration: once pushed to GitHub, `.github/workflows/test.yml` runs the tests on Windows, Mac and Linux with Python 3.11 and 3.14.
- After changing the config reference text or the sensor library, run `python3 tools/gen_docs.py` to regenerate `docs/format.md` and commit it.

## 📄 License

[Apache-2.0](LICENSE). The SO-101 reference URDF and meshes in `examples/arm/` come from the upstream SO-ARM100 project, also Apache-2.0; see [examples/arm/SOURCE.md](examples/arm/SOURCE.md) and `examples/arm/UPSTREAM_LICENSE`.
