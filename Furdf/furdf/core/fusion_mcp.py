"""Autodesk Fusion 内置官方本地 MCP 客户端。纯标准库。"""
import http.client
import json
import os
import urllib.parse
from pathlib import Path

import furdf
from .diag import Diagnostics

DEFAULT_URL = "http://127.0.0.1:27182/mcp"
ENV_URL = "FURDF_FUSION_MCP"
PROTOCOL_VERSION = "2025-03-26"
PULL_JSON_PREFIX = "FURDF_PULL_JSON:"

_CONN_HINT = "先打开 Fusion 并打开要导出的设计，在「偏好设置 → 常规 → API」里把「Fusion MCP Server」勾选上；也可直接在 Fusion 里运行 Furdf 脚本"
_DIALOG_MSG = "Fusion 当前有未关闭的命令弹窗，暂时无法导出网格"
_DIALOG_HINT = "切回 Fusion 按 Esc 关掉当前正在编辑的命令弹窗后再重跑 pull"
_NO_DESIGN_MSG = "Fusion 当前没有打开的三维设计文档"
_NO_DESIGN_HINT = "先在 Fusion 里打开要导出的机器人总装，再重跑 pull"


class _McpConnectionError(Exception):
    pass


class _McpExecutionError(Exception):
    pass


def resolve_url(url: str | None = None) -> str:
    raw = (url or os.environ.get(ENV_URL) or DEFAULT_URL).strip()
    return raw or DEFAULT_URL


def build_pull_script(work_dir: str | Path, tool_dir: str | Path, *, mode: str = "export",
                      config_path: str | Path | None = None, force_scan: bool = False) -> str:
    if mode not in ("export", "materials"):
        raise ValueError(f"mode 必须是 'export' 或 'materials'，收到 {mode!r}")
    work_str = str(Path(work_dir).expanduser().resolve())
    tool_str = str(Path(tool_dir).expanduser().resolve())
    cfg_str = str(Path(config_path).expanduser().resolve()) if config_path is not None else None
    return (
        "import json\n"
        "import sys\n\n\n"
        "def run(_context: str):\n"
        f"    tool = {tool_str!r}\n"
        "    old_path = list(sys.path)\n"
        "    sys.path.insert(0, tool)\n"
        "    try:\n"
        '        for name in [n for n in list(sys.modules) if n == "furdf" or n.startswith("furdf.")]:\n'
        "            sys.modules.pop(name, None)\n"
        "        from furdf.fusion import app\n"
        f"        res = app.pull_headless({work_str!r}, mode={mode!r}, config_path={cfg_str!r}, force_scan={bool(force_scan)!r})\n"
        f'        print("{PULL_JSON_PREFIX}" + json.dumps(res, ensure_ascii=False), flush=True)\n'
        "    finally:\n"
        "        sys.path[:] = old_path\n"
    )


def _parse_endpoint(target_url: str) -> tuple[type[http.client.HTTPConnection], str, int | None, str]:
    try:
        parsed = urllib.parse.urlsplit(target_url)
        scheme = parsed.scheme.lower()
        host = parsed.hostname
        port = parsed.port
    except ValueError as e:
        raise _McpConnectionError(str(e)) from None
    if scheme not in ("http", "https") or not host:
        raise _McpConnectionError("地址必须是 http:// 或 https://")
    conn_cls = http.client.HTTPSConnection if scheme == "https" else http.client.HTTPConnection
    path = (parsed.path or "/") + (f"?{parsed.query}" if parsed.query else "")
    return conn_cls, host, port, path


def _parse_sse(text: str, req_id: int | None) -> dict | None:
    events: list[dict] = []
    data_lines: list[str] = []
    for line in [*text.splitlines(), ""]:
        if not line.strip():
            if data_lines:
                chunk = "\n".join(data_lines).strip()
                data_lines.clear()
                if chunk:
                    try:
                        obj = json.loads(chunk)
                    except ValueError:
                        obj = None
                    if isinstance(obj, dict):
                        events.append(obj)
            continue
        if line.startswith("data:"):
            val = line[5:]
            data_lines.append(val[1:] if val.startswith(" ") else val)
    if req_id is not None:
        for e in reversed(events):
            if e.get("id") == req_id and ("result" in e or "error" in e):
                return e
    for e in reversed(events):
        if "result" in e or "error" in e:
            return e
    return events[-1] if events else None


def _parse_rpc_body(raw: bytes, content_type: str, req_id: int | None) -> dict | None:
    text = raw.decode("utf-8", errors="replace").strip()
    if not text:
        return None
    if "text/event-stream" not in content_type.lower():
        try:
            obj = json.loads(text)
        except ValueError:
            obj = None
        if isinstance(obj, dict):
            return obj
    return _parse_sse(text, req_id)


def _post_jsonrpc(endpoint: tuple[type[http.client.HTTPConnection], str, int | None, str], payload: dict, *,
                  session_id: str | None, timeout_s: float, stage: str) -> tuple[int, dict[str, str], dict | None, bytes]:
    conn_cls, host, port, path = endpoint
    headers = {
        "Content-Type": "application/json",
        "Accept": "application/json, text/event-stream",
    }
    if session_id:
        headers["Mcp-Session-Id"] = session_id
    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    req_id = payload.get("id") if isinstance(payload.get("id"), int) else None
    conn = conn_cls(host, port, timeout=timeout_s)
    try:
        conn.request("POST", path, body=body, headers=headers)
        resp = conn.getresponse()
        raw = resp.read()
        resp_headers = {k.lower(): v.strip() for k, v in resp.getheaders()}
        parsed = _parse_rpc_body(raw, resp_headers.get("content-type", ""), req_id)
        return resp.status, resp_headers, parsed, raw
    except (OSError, http.client.HTTPException) as e:
        raise _McpConnectionError(str(e) or type(e).__name__) from None
    finally:
        try:
            conn.close()
        except Exception:
            pass


def _rpc_error_text(err: object) -> str:
    if isinstance(err, dict):
        msg = str(err.get("message") or "")
        data = err.get("data")
        extra = json.dumps(data, ensure_ascii=False) if isinstance(data, dict) else (str(data) if data else "")
        return f"{msg}（{extra}）" if (msg and extra and extra not in msg) else (msg or extra or "未知 MCP 错误")
    return str(err)


def _extract_pull_payload(rpc: dict) -> dict:
    if "error" in rpc and rpc["error"] is not None:
        raise _McpExecutionError(_rpc_error_text(rpc["error"]))
    result = rpc.get("result")
    if not isinstance(result, dict):
        raise _McpExecutionError("Fusion MCP 返回格式异常：缺少 result")
    is_error = bool(result.get("isError"))
    pieces: list[str] = []
    content = result.get("content")
    if isinstance(content, list):
        for item in content:
            if not isinstance(item, dict) or not isinstance(item.get("text"), str):
                continue
            raw_text = item["text"]
            try:
                inner = json.loads(raw_text)
            except ValueError:
                inner = None
            if isinstance(inner, dict) and any(k in inner for k in ("message", "success", "error")):
                if inner.get("success") is False:
                    is_error = True
                for key in ("message", "error"):
                    val = inner.get(key)
                    if isinstance(val, str) and val and val not in pieces:
                        pieces.append(val)
            else:
                pieces.append(raw_text)
    stdout_text = "\n".join(pieces)
    for line in reversed(stdout_text.splitlines()):
        pos = line.find(PULL_JSON_PREFIX)
        if pos >= 0:
            try:
                data = json.loads(line[pos + len(PULL_JSON_PREFIX):])
            except ValueError:
                continue
            if isinstance(data, dict):
                return data
    detail = stdout_text.strip() or ("脚本执行报错" if is_error else "没有收到导出结果")
    raise _McpExecutionError(detail)


def _is_command_dialog_error(text: str) -> bool:
    low = text.lower()
    return ("command dialog" in low or "dialog is open" in low
            or "active command" in low or "modal dialog" in low)


def _call_fusion_pull(script: str, *, read_only: bool, target_url: str, timeout_s: float) -> dict:
    endpoint = _parse_endpoint(target_url)
    init_payload = {
        "jsonrpc": "2.0",
        "id": 1,
        "method": "initialize",
        "params": {
            "protocolVersion": PROTOCOL_VERSION,
            "capabilities": {},
            "clientInfo": {"name": "furdf", "version": furdf.__version__},
        },
    }
    st1, hdr1, rpc1, raw1 = _post_jsonrpc(endpoint, init_payload, session_id=None, timeout_s=timeout_s, stage="initialize")
    if not (200 <= st1 < 300):
        if isinstance(rpc1, dict) and "error" in rpc1:
            raise _McpExecutionError(_rpc_error_text(rpc1["error"]))
        raise _McpConnectionError(f"HTTP {st1}")
    if not isinstance(rpc1, dict) or ("error" in rpc1 and rpc1["error"] is not None):
        if isinstance(rpc1, dict) and "error" in rpc1:
            raise _McpExecutionError(_rpc_error_text(rpc1["error"]))
        snippet = raw1.decode("utf-8", errors="replace").strip()[:120]
        raise _McpConnectionError(f"响应不是合法的 MCP JSON-RPC：{snippet or '空响应'}")

    sid = hdr1.get("mcp-session-id") or None
    notif_payload = {"jsonrpc": "2.0", "method": "notifications/initialized"}
    st2, _hdr2, rpc2, _raw2 = _post_jsonrpc(endpoint, notif_payload, session_id=sid, timeout_s=timeout_s, stage="initialized")
    if not (200 <= st2 < 300):
        if isinstance(rpc2, dict) and "error" in rpc2:
            raise _McpExecutionError(_rpc_error_text(rpc2["error"]))
        raise _McpExecutionError(f"notifications/initialized 返回 HTTP {st2}")

    call_payload = {
        "jsonrpc": "2.0",
        "id": 2,
        "method": "/".join(("tools", "call")),
        "params": {
            "name": "fusion_mcp_execute",
            "arguments": {
                "featureType": "script",
                "object": {
                    "script": script,
                    "readOnly": bool(read_only),
                },
            },
        },
    }
    st3, _hdr3, rpc3, raw3 = _post_jsonrpc(endpoint, call_payload, session_id=sid, timeout_s=timeout_s, stage="call")
    if not (200 <= st3 < 300):
        if isinstance(rpc3, dict):
            return _extract_pull_payload(rpc3)
        snippet = raw3.decode("utf-8", errors="replace").strip()[:200]
        raise _McpExecutionError(f"HTTP {st3}：{snippet}" if snippet else f"HTTP {st3}")
    if not isinstance(rpc3, dict):
        raise _McpExecutionError("Fusion MCP 执行调用没有返回 JSON-RPC 响应")
    return _extract_pull_payload(rpc3)


def pull_from_fusion(work_dir: Path, tool_dir: Path, diags: Diagnostics, *, mode: str = "export",
                     config_path: Path | None = None, force_scan: bool = False, url: str | None = None,
                     timeout_s: float = 300.0) -> dict | None:
    if mode not in ("export", "materials"):
        raise ValueError(f"mode 必须是 'export' 或 'materials'，收到 {mode!r}")
    target_url = resolve_url(url)
    script = build_pull_script(work_dir, tool_dir, mode=mode, config_path=config_path, force_scan=force_scan)
    try:
        res = _call_fusion_pull(script, read_only=(mode == "materials"), target_url=target_url, timeout_s=timeout_s)
    except _McpConnectionError as e:
        diags.error("E702", "", f"连不上本机 Fusion 官方 MCP 服务（{target_url}：{e}）", _CONN_HINT)
        return None
    except _McpExecutionError as e:
        msg = str(e)
        if _is_command_dialog_error(msg):
            diags.error("E702", "", _DIALOG_MSG, _DIALOG_HINT)
        else:
            diags.error("E702", "", f"Fusion MCP 执行导出脚本失败：{msg}",
                        "确认 Fusion 已打开三维设计文档且没有命令弹窗阻塞，或直接在 Fusion 里运行 Furdf 脚本")
        return None

    if res.get("ok") is True:
        return res
    outcome = res.get("outcome")
    err_text = str(res.get("error") or "Fusion 导出失败")
    if outcome == "no_design":
        diags.error("E702", "", _NO_DESIGN_MSG, _NO_DESIGN_HINT)
        return None
    if _is_command_dialog_error(err_text):
        diags.error("E702", "", _DIALOG_MSG, _DIALOG_HINT)
        return None
    if outcome == "config_error":
        diags.error("E702", "", f"配置文件有误，已停止从 Fusion 导出：\n{err_text}",
                    "先修正配置文件，或去掉 --config 先拉取材料和默认精度网格")
        return None
    if outcome == "export_error":
        diags.error("E702", "", err_text, "按提示在 Fusion 里处理后再重跑 pull")
        return None
    diags.error("E702", "", f"Fusion 导出失败：{err_text}")
    return None
