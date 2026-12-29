"""网页 3D 检查工作台的内嵌 HTML / CSS 模板与单文件拼装。纯标准库。

离线、file:// 双击可用：不引用任何外部文件或网址，也不用网络请求。
查看器 JS 脚本放在叶子模块 web_preview_js 中，此处再导出 VIEWER_JS / _JS 等全部符号以保持兼容。
"""
import html
import json

from . import web_preview_js

__all__ = [
    "VIEWER_CSS",
    "VIEWER_BODY",
    "VIEWER_JS_FK",
    "VIEWER_JS_INFLATE",
    "VIEWER_JS_MESHDEC",
    "VIEWER_JS_WORKBENCH",
    "VIEWER_JS_COLLIDE",
    "VIEWER_JS_LIMITS",
    "VIEWER_JS",
    "_CSS",
    "_BODY",
    "_JS",
    "build_viewer_js",
    "json_for_script",
    "render_viewer_html",
]

VIEWER_CSS = r"""
:root { --bg: #0f141b; --panel: #151c25; --panel2: #1b2430; --line: #263241; --text: #dfe6ee; --dim: #8b99a8; --acc: #4f9dff; --warn: #ffb454; }
* { box-sizing: border-box; }
html, body { margin: 0; height: 100%; background: var(--bg); color: var(--text);
  font: 13px/1.45 -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Hiragino Sans GB", "Microsoft YaHei", "Noto Sans CJK SC", sans-serif; }
#app { display: flex; height: 100vh; width: 100vw; overflow: hidden; }
#side { width: 324px; min-width: 284px; background: var(--panel); border-right: 1px solid var(--line); overflow-y: auto; padding: 14px 14px 24px; }
#view { position: relative; flex: 1; min-width: 0; }
#gl { position: absolute; inset: 0; width: 100%; height: 100%; display: block; cursor: grab; touch-action: none; }
#gl.drag { cursor: grabbing; }
h1 { font-size: 17px; margin: 0 0 2px; font-weight: 600; letter-spacing: .2px; word-break: break-all; }
.sub { color: var(--dim); font-size: 12px; }
.stats { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; margin: 10px 0 4px; }
.stat { background: var(--panel2); border: 1px solid var(--line); border-radius: 6px; padding: 5px 7px; }
.stat b { display: block; font-size: 14px; font-weight: 600; } .stat span { color: var(--dim); font-size: 11px; }
section { border-top: 1px solid var(--line); margin-top: 12px; padding-top: 10px; }
section h2 { font-size: 12px; font-weight: 600; color: var(--dim); margin: 0 0 8px; letter-spacing: .5px; }
.shead { display: flex; justify-content: space-between; align-items: center; gap: 8px; margin-bottom: 8px; }
.shead h2 { margin: 0; }
button { font: inherit; color: var(--text); background: var(--panel2); border: 1px solid var(--line); border-radius: 6px; padding: 5px 10px; cursor: pointer; }
button:hover { border-color: #3a4a5e; background: #212c3a; } button.on { background: #1d3557; border-color: var(--acc); color: #fff; }
.btn-sm { font-size: 11.5px; padding: 3px 8px; }
.row { display: flex; gap: 6px; flex-wrap: wrap; align-items: center; }
.seg { display: flex; border: 1px solid var(--line); border-radius: 6px; overflow: hidden; }
.seg button { border: 0; border-radius: 0; flex: 1; } .seg button + button { border-left: 1px solid var(--line); }
label.chk { display: flex; align-items: center; gap: 8px; padding: 4px 0; cursor: pointer; user-select: none; }
label.chk input { accent-color: var(--acc); width: 15px; height: 15px; margin: 0; } label.chk.off { color: var(--dim); cursor: default; }
.hint { color: var(--dim); font-size: 11.5px; margin: 2px 0 0 23px; } .help { color: var(--dim); font-size: 12px; margin-top: 6px; }
.help kbd { font: 11px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; background: var(--panel2); border: 1px solid var(--line); border-radius: 4px; padding: 0 4px; color: var(--text); }
.legend { display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 4px; vertical-align: -1px; }
.jrow { padding: 6px 6px 7px; margin: 0 -6px; border-radius: 6px; border-bottom: 1px dashed #202a36; transition: background .25s, box-shadow .25s; }
.jrow:last-child { border-bottom: 0; }
.jrow.flash, .follow.flash { background: rgba(255, 180, 84, .14); box-shadow: inset 0 0 0 1px rgba(255, 180, 84, .55); }
.jhead { display: flex; justify-content: space-between; gap: 8px; }
.jname { font-weight: 500; word-break: break-all; } .jtype { color: var(--dim); font-size: 11px; white-space: nowrap; }
.jctl { display: flex; align-items: center; gap: 6px; margin-top: 3px; }
.jctl input[type=range] { flex: 1; min-width: 0; accent-color: var(--acc); }
.jctl input[type=number] { width: 74px; font: 12px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; color: var(--text); background: var(--bg); border: 1px solid var(--line); border-radius: 5px; padding: 2px 5px; text-align: right; }
.jctl .unit { color: var(--dim); width: 22px; font-size: 12px; }
.jlim { display: flex; align-items: center; gap: 4px; margin-top: 4px; flex-wrap: wrap; }
.lim-badge { margin-right: auto; font: 11px/1.3 ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; color: var(--dim); padding: 1px 5px; border-radius: 4px; background: rgba(255, 255, 255, .03); border: 1px solid transparent; }
.lim-badge.mod { color: #ffd166; background: rgba(255, 180, 84, .14); border-color: rgba(255, 180, 84, .48); font-weight: 600; }
.btn-lim { font-size: 11px; padding: 1px 6px; line-height: 1.35; border-radius: 4px; color: #b9c7d6; }
.btn-lim-rst { padding: 1px 5px; color: var(--warn); border-color: rgba(255, 180, 84, .45); }
.lim-note { color: var(--warn); font-size: 11px; font-weight: 400; text-align: right; }
.follow { color: var(--dim); font-size: 12px; padding: 3px 6px; margin: 0 -6px; border-radius: 5px; display: flex; justify-content: space-between; gap: 8px; }
.follow code { color: var(--text); font: 12px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }
.toml-box { margin-top: 8px; background: var(--bg); border: 1px solid #304156; border-radius: 6px; padding: 6px 8px; }
.toml-bar { display: flex; justify-content: space-between; align-items: center; gap: 6px; margin-bottom: 4px; font-size: 11.5px; color: #7dc4ff; }
.toml-bar button { padding: 1px 6px; font-size: 12px; line-height: 1.2; }
#pose-toml-text, #limit-toml-preview { width: 100%; resize: vertical; font: 11.5px/1.4 ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; color: var(--text); background: var(--panel2); border: 1px solid var(--line); border-radius: 4px; padding: 5px 6px; }
#compass-labels { position: absolute; inset: 0; pointer-events: none; overflow: hidden; z-index: 3; }
.cmp { position: absolute; transform: translate(-50%, -50%); padding: 2px 7px; border-radius: 999px; font-size: 11px; font-weight: 600; letter-spacing: .2px; background: rgba(15, 20, 27, .88); border: 1px solid var(--line); white-space: nowrap; box-shadow: 0 2px 8px rgba(0,0,0,.38); }
.cmp-x { color: #ff5a52; border-color: rgba(255, 90, 82, .55); }
.cmp-y { color: #3ecf8e; border-color: rgba(62, 207, 142, .50); }
.cmp-z { color: #4da3ff; border-color: rgba(77, 163, 255, .50); }
#link-inspector { position: absolute; right: 14px; top: 14px; width: 288px; max-width: calc(100% - 28px); max-height: calc(100% - 54px); overflow-y: auto; background: rgba(21, 28, 37, .95); border: 1px solid #35475e; border-radius: 10px; padding: 10px 12px; display: none; z-index: 4; box-shadow: 0 8px 24px rgba(0,0,0,.45); backdrop-filter: blur(6px); }
.insp-head { display: flex; justify-content: space-between; align-items: center; gap: 8px; padding-bottom: 7px; border-bottom: 1px solid var(--line); margin-bottom: 7px; }
.insp-title { font-size: 11px; color: var(--warn); font-weight: 600; letter-spacing: .4px; }
#insp-name { font-size: 14px; font-weight: 600; word-break: break-all; display: block; margin-top: 1px; }
#inspector-close { padding: 2px 7px; font-size: 14px; line-height: 1.2; color: var(--dim); }
.insp-grid { display: grid; grid-template-columns: 70px 1fr; gap: 5px 8px; font-size: 12px; align-items: center; }
.insp-k { color: var(--dim); }
.insp-v { word-break: break-all; display: flex; align-items: center; gap: 6px; flex-wrap: wrap; }
.insp-jump { font-size: 11px; padding: 1px 7px; border-color: #3e5573; color: #8ac4ff; }
.insp-parts-wrap { margin-top: 8px; padding-top: 7px; border-top: 1px dashed var(--line); font-size: 12px; }
.insp-pcount { color: var(--dim); margin-bottom: 5px; font-size: 11.5px; }
.chips { display: flex; flex-wrap: wrap; gap: 4px; }
.chip { background: var(--panel2); border: 1px solid var(--line); border-radius: 4px; padding: 1px 6px; font-size: 11px; word-break: break-all; }
.chip.more { color: var(--dim); border-style: dashed; }
#tip { position: absolute; pointer-events: none; background: rgba(12, 16, 22, .94); border: 1px solid #33445a; border-radius: 6px; padding: 6px 9px; font-size: 12px; white-space: pre; display: none; z-index: 5; box-shadow: 0 4px 14px rgba(0,0,0,.35); }
#msg { position: absolute; left: 50%; top: 18px; transform: translateX(-50%); background: rgba(20, 26, 34, .95); border: 1px solid #3a4a5e; border-radius: 8px; padding: 8px 14px; display: none; z-index: 6; max-width: 80%; }
#corner { position: absolute; right: 12px; bottom: 10px; color: var(--dim); font-size: 11px; pointer-events: none; text-align: right; }
.warn { color: var(--warn); font-size: 12px; margin-top: 6px; white-space: pre-wrap; }
.coll-pill { margin-top: 6px; padding: 6px 9px; border-radius: 6px; font-size: 12px; font-weight: 500; line-height: 1.4; word-break: break-all; }
.coll-pill.ok { background: rgba(46, 204, 113, .13); border: 1px solid rgba(62, 207, 142, .45); color: #5ce0a0; }
.coll-pill.hit { background: rgba(255, 59, 59, .16); border: 1px solid rgba(255, 82, 82, .62); color: #ff8080; }
"""

VIEWER_BODY = """<div id="app">
<aside id="side">
  <h1 id="title"></h1>
  <div class="sub" id="subtitle"></div>
  <div class="stats" id="stats"></div>
  <section>
    <h2>视角</h2>
    <div class="row"><button id="reset" type="button">重置视角</button></div>
    <div class="help">鼠标操作：<kbd>左键单击</kbd> 选中 link · <kbd>左键拖动</kbd> 旋转 · <kbd>右键</kbd> 或 <kbd>Shift</kbd>+<kbd>左键</kbd> 平移 · <kbd>滚轮</kbd> 缩放</div>
  </section>
  <section>
    <h2>显示图层</h2>
    <div class="row" style="margin-bottom:6px"><span>配色：</span>
      <div class="seg" style="flex:1"><button id="col-real" type="button">真实外观</button><button id="col-link" type="button">分块检查</button></div></div>
    <label class="chk" id="lab-visual"><input type="checkbox" id="show-visual" checked>外观网格</label>
    <label class="chk" id="lab-coll"><input type="checkbox" id="show-coll">碰撞形状</label>
    <label class="chk"><input type="checkbox" id="chk-compass" checked>朝向罗盘</label>
    <label class="chk"><input type="checkbox" id="show-axes" checked>关节轴与正方向 (+)</label>
    <div class="hint"><span class="legend" style="background:#ff9a3c"></span>转动：弧形箭头指向 + 方向（右手定则）<br><span class="legend" style="background:#38d6e8"></span>滑动：直箭头指向 + 方向</div>
    <label class="chk"><input type="checkbox" id="show-marks">质心与感应点</label>
    <div class="hint"><span class="legend" style="background:#f5c542"></span>质心　<span class="legend" style="background:#4ade80"></span>接触　<span class="legend" style="background:#f472b6"></span>力　<span class="legend" style="background:#60a5fa"></span>点　<span class="legend" style="background:#a78bfa"></span>传感器</div>
    <label class="chk" id="lab-self-coll"><input type="checkbox" id="chk-self-coll">自碰撞检测</label>
    <div id="self-coll-status" class="coll-pill" style="display:none"></div>
  </section>
  <section>
    <div class="shead"><h2>预设姿势</h2><div class="row"><button id="btn-copy-pose" class="btn-sm" type="button">复制 [[pose]]</button><button id="btn-copy-limits" class="btn-sm" type="button">复制限位 TOML</button></div></div>
    <div class="row" id="poses"></div>
    <div id="pose-toml-box" class="toml-box" style="display:none">
      <div class="toml-bar"><span id="pose-copy-status"></span><button id="pose-toml-close" type="button" title="收起">×</button></div>
      <textarea id="pose-toml-text" readonly rows="3"></textarea>
    </div>
    <div id="limit-toml-box" class="toml-box" style="display:none">
      <div class="toml-bar"><span id="limit-copy-status"></span><button id="limit-toml-close" type="button" title="收起">×</button></div>
      <textarea id="limit-toml-preview" readonly rows="4"></textarea>
    </div>
  </section>
  <section>
    <div class="shead"><h2>关节滑块</h2><span id="limit-status" class="lim-note"></span></div>
    <div id="joints"></div>
    <div id="follow"></div>
  </section>
  <div class="warn" id="warns"></div>
</aside>
<main id="view">
  <canvas id="gl"></canvas>
  <div id="compass-labels">
    <span id="cmp-x" class="cmp cmp-x">前方 +X</span>
    <span id="cmp-y" class="cmp cmp-y">左 +Y</span>
    <span id="cmp-z" class="cmp cmp-z">上 +Z</span>
  </div>
  <div id="link-inspector">
    <div class="insp-head">
      <div><span class="insp-title">选中 LINK 检查</span><b id="insp-name"></b></div>
      <button id="inspector-close" type="button" title="关闭">×</button>
    </div>
    <div class="insp-grid">
      <span class="insp-k">父关节</span><div class="insp-v" id="insp-joint"></div>
      <span class="insp-k">质量</span><div class="insp-v" id="insp-mass"></div>
      <span class="insp-k">外观面数</span><div class="insp-v" id="insp-tris"></div>
    </div>
    <div class="insp-parts-wrap" id="insp-parts"></div>
  </div>
  <div id="tip"></div>
  <div id="msg"></div>
  <div id="corner"></div>
</main>
</div>
"""

VIEWER_JS_FK = web_preview_js.VIEWER_JS_FK
VIEWER_JS_INFLATE = web_preview_js.VIEWER_JS_INFLATE
VIEWER_JS_MESHDEC = web_preview_js.VIEWER_JS_MESHDEC
VIEWER_JS_WORKBENCH = web_preview_js.VIEWER_JS_WORKBENCH
VIEWER_JS_COLLIDE = web_preview_js.VIEWER_JS_COLLIDE
VIEWER_JS_LIMITS = web_preview_js.VIEWER_JS_LIMITS
build_viewer_js = web_preview_js.build_viewer_js
VIEWER_JS = web_preview_js.VIEWER_JS
_CSS = VIEWER_CSS
_BODY = VIEWER_BODY
_JS = web_preview_js._JS


def json_for_script(payload: dict) -> str:
    """放进 <script type="application/json"> 的 JSON：所有 < 写成 \\u003c，内容里不可能出现 </script>。"""
    text = json.dumps(payload, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    return text.replace("<", "\\u003c").replace("\u2028", "\\u2028").replace("\u2029", "\\u2029")


def render_viewer_html(payload: dict) -> str:
    """将可 JSON 化的预览数据包渲染成单文件离线 HTML。"""
    name = str(payload.get("robot", {}).get("name", "robot"))
    title = html.escape(f"{name} · 3D 预览", quote=True)
    generator = html.escape(str(payload.get("robot", {}).get("generator", "Furdf")), quote=True)
    return (
        "<!DOCTYPE html>\n<html lang=\"zh-CN\">\n<head>\n<meta charset=\"utf-8\">\n"
        "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n"
        f"<meta name=\"generator\" content=\"{generator}\">\n"
        f"<title>{title}</title>\n<style>\n{VIEWER_CSS}</style>\n</head>\n<body>\n{VIEWER_BODY}"
        f"<script type=\"application/json\" id=\"furdf-payload\">{json_for_script(payload)}</script>\n"
        f"<script>\n{VIEWER_JS}</script>\n</body>\n</html>\n"
    )
