import contextlib
import io
import json
import socket
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

import furdf
from fakes.adsk import build
from fakes.scenes.builder import SceneBuilder, box
from furdf.core import cli, fusion_mcp, launcher
from furdf.core.diag import Diagnostics
from helpers.tools import TOOL


def _start_mock_mcp_server(handler_fn):
    recorded: list[dict] = []

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            length = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(length)
            body = json.loads(raw.decode("utf-8")) if raw else None
            headers = {k.lower(): v for k, v in self.headers.items()}
            req = {"path": self.path, "headers": headers, "body": body}
            recorded.append(req)
            status, resp_headers, resp_body = handler_fn(req, len(recorded))
            payload = resp_body.encode("utf-8") if isinstance(resp_body, str) else resp_body
            self.send_response(status)
            for hk, hv in resp_headers.items():
                self.send_header(hk, hv)
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            if payload:
                self.wfile.write(payload)

        def log_message(self, fmt, *args):
            return

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    host, port = server.server_address
    return f"http://{host}:{port}/mcp", recorded, server


@contextlib.contextmanager
def _mcp_server(handler_fn):
    url, recorded, server = _start_mock_mcp_server(handler_fn)
    try:
        yield url, recorded
    finally:
        server.shutdown()
        server.server_close()


def test_fusion_mcp_json_protocol_handshake_and_readonly_flags(tmp_path):
    pull_payload = {
        "ok": True,
        "outcome": "exported",
        "document": "quad_bot.f3d",
        "work_dir": str(tmp_path),
        "instances": 4,
        "components": 3,
        "bodies": 4,
        "exported": 4,
        "skipped": 0,
        "hidden": 0,
        "failed": [],
        "has_draft": True,
        "blender": "/fake/blender",
        "doc_modified_changed": False,
    }

    def responder(req, idx):
        method = req["body"]["method"]
        if method == "initialize":
            return (
                200,
                {"Content-Type": "application/json", "mcp-session-id": "sess-abc-123"},
                json.dumps({"jsonrpc": "2.0", "id": req["body"]["id"], "result": {"protocolVersion": "2025-03-26"}}),
            )
        if method == "notifications/initialized":
            assert req["headers"].get("mcp-session-id") == "sess-abc-123"
            return (202, {}, b"")
        if method == "tools/call":
            assert req["headers"].get("mcp-session-id") == "sess-abc-123"
            inner = json.dumps(
                {"message": "debug line\nFURDF_PULL_JSON:" + json.dumps(pull_payload, ensure_ascii=False) + "\n", "success": True},
                ensure_ascii=False,
            )
            return (
                200,
                {"Content-Type": "application/json"},
                json.dumps({"jsonrpc": "2.0", "id": req["body"]["id"], "result": {"content": [{"type": "text", "text": inner}]}}),
            )
        raise AssertionError(f"unexpected method {method}")

    with _mcp_server(responder) as (url, recorded):
        diags = Diagnostics()
        res = fusion_mcp.pull_from_fusion(tmp_path, TOOL, diags, mode="export", url=url)
        assert res == pull_payload and not diags.has_errors

        assert [r["body"]["method"] for r in recorded] == ["initialize", "notifications/initialized", "tools/call"]
        init_req = recorded[0]
        assert "application/json" in init_req["headers"]["accept"]
        assert "text/event-stream" in init_req["headers"]["accept"]
        assert init_req["body"]["params"]["protocolVersion"] == "2025-03-26"
        assert init_req["body"]["params"]["clientInfo"] == {"name": "furdf", "version": furdf.__version__}
        call_args = recorded[2]["body"]["params"]
        assert call_args["name"] == "fusion_mcp_execute"
        assert call_args["arguments"]["featureType"] == "script"
        assert call_args["arguments"]["object"]["readOnly"] is False

        # materials mode MUST set readOnly=True
        recorded.clear()
        diags_mat = Diagnostics()
        res_mat = fusion_mcp.pull_from_fusion(tmp_path, TOOL, diags_mat, mode="materials", url=url)
        assert res_mat is not None and not diags_mat.has_errors
        assert recorded[2]["body"]["params"]["arguments"]["object"]["readOnly"] is True


def test_fusion_mcp_supports_sse_event_stream_and_env_url(tmp_path, monkeypatch):
    mat_payload = {
        "ok": True,
        "outcome": "materials",
        "document": "arm_sse.f3d",
        "work_dir": str(tmp_path),
        "instances": 2,
        "components": 2,
        "bodies": 2,
        "has_draft": False,
        "blender": None,
        "doc_modified_changed": False,
    }

    def responder(req, _idx):
        method = req["body"]["method"]
        if method == "initialize":
            sse = 'event: message\ndata: {"jsonrpc":"2.0","id":1,"result":{"protocolVersion":"2025-03-26"}}\n\n'
            return (200, {"Content-Type": "text/event-stream; charset=utf-8", "MCP-SESSION-ID": "SID-UPPER"}, sse)
        if method == "notifications/initialized":
            assert req["headers"].get("mcp-session-id") == "SID-UPPER"
            return (204, {}, b"")
        if method == "tools/call":
            assert req["headers"].get("mcp-session-id") == "SID-UPPER"
            notif = {"jsonrpc": "2.0", "method": "notifications/message", "params": {"data": "running"}}
            plain_line = "FURDF_PULL_JSON:" + json.dumps(mat_payload, ensure_ascii=False)
            final = {"jsonrpc": "2.0", "id": req["body"]["id"], "result": {"content": [{"type": "text", "text": plain_line}]}}
            sse = f"event: message\ndata: {json.dumps(notif)}\n\nevent: message\ndata: {json.dumps(final, ensure_ascii=False)}\n\n"
            return (200, {"Content-Type": "text/event-stream"}, sse)
        raise AssertionError(method)

    with _mcp_server(responder) as (url, _recorded):
        monkeypatch.setenv("FURDF_FUSION_MCP", url)
        diags = Diagnostics()
        res = fusion_mcp.pull_from_fusion(tmp_path, TOOL, diags, mode="materials")
        assert res == mat_payload and not diags.has_errors


def test_build_pull_script_reloads_furdf_restores_sys_path_and_executes_end_to_end(fake_adsk, tmp_path, monkeypatch):
    sb = SceneBuilder("live_bot.f3d")
    a = sb.place(sb.component("Base_Plate", [box((100, 100, 15))]))
    b = sb.place(sb.component("Arm_Link", [box((20, 20, 60))]), xyz=(0, 0, 15))
    sb.add_joint("hinge", "revolute", a, b, origin_mm=(0, 0, 15), axis=(0, 0, 1), limits=(-90, 90))
    design = build.design_from_dict(sb.to_dict())
    fake_adsk(design)
    monkeypatch.setattr(launcher, "find_blender", lambda configured: (Path("/fake/blender"), []))

    saved_mods = {k: v for k, v in sys.modules.items() if k == "furdf" or k.startswith("furdf.")}
    saved_dicts = {k: dict(v.__dict__) for k, v in saved_mods.items()}
    try:
        # Plant a stale sentinel module under furdf.stale_probe to prove build_pull_script evicts furdf.* from sys.modules
        stale = type(sys)("furdf.stale_probe")
        sys.modules["furdf.stale_probe"] = stale
        custom_tool = tmp_path / "extra_tool_dir"
        before_path = list(sys.path)
        script = fusion_mcp.build_pull_script(tmp_path / "pulled", TOOL, mode="export", force_scan=True)
        assert "def run(_context: str):" in script
        assert str(custom_tool) not in sys.path

        def responder(req, _idx):
            method = req["body"]["method"]
            if method == "initialize":
                return (200, {"Content-Type": "application/json", "Mcp-Session-Id": "live"}, json.dumps({"jsonrpc": "2.0", "id": 1, "result": {}}))
            if method == "notifications/initialized":
                return (202, {}, b"")
            code_str = req["body"]["params"]["arguments"]["object"]["script"]
            ns: dict = {}
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                exec(compile(code_str, "<fusion_mcp_script>", "exec"), ns)
                ns["run"]("")
            inner = json.dumps({"message": buf.getvalue(), "success": True}, ensure_ascii=False)
            return (
                200,
                {"Content-Type": "application/json"},
                json.dumps({"jsonrpc": "2.0", "id": req["body"]["id"], "result": {"content": [{"type": "text", "text": inner}]}}),
            )

        with _mcp_server(responder) as (url, _recorded):
            diags = Diagnostics()
            work = tmp_path / "pulled"
            res = fusion_mcp.pull_from_fusion(work, TOOL, diags, mode="export", force_scan=True, url=url)
            assert res is not None and not diags.has_errors
            assert res["ok"] is True and res["exported"] == 2 and res["has_draft"] is True
            assert (work / "fusion_draft.toml").is_file() and (work / "structure.txt").is_file()
            assert "furdf.stale_probe" not in sys.modules
            assert sys.path == before_path
    finally:
        for k in [n for n in list(sys.modules) if n == "furdf" or n.startswith("furdf.")]:
            sys.modules.pop(k, None)
        sys.modules.update(saved_mods)
        for k, mod in saved_mods.items():
            mod.__dict__.clear()
            mod.__dict__.update(saved_dicts[k])


def test_fusion_mcp_error_mappings_into_diagnostics(tmp_path):
    # 1. Connection refused (closed local port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.bind(("127.0.0.1", 0))
    dead_port = sock.getsockname()[1]
    sock.close()

    d_conn = Diagnostics()
    assert fusion_mcp.pull_from_fusion(tmp_path, TOOL, d_conn, url=f"http://127.0.0.1:{dead_port}/mcp", timeout_s=1.0) is None
    assert d_conn.codes() == ["E702"]
    txt_conn = d_conn.format_text()
    assert "连不上本机 Fusion 官方 MCP 服务" in txt_conn
    assert "偏好设置 → 常规 → API" in txt_conn and "Fusion MCP Server" in txt_conn

    # 2. Non-HTTP URL
    d_url = Diagnostics()
    assert fusion_mcp.pull_from_fusion(tmp_path, TOOL, d_url, url="ftp://127.0.0.1:27182/mcp") is None
    assert d_url.codes() == ["E702"] and "连不上本机 Fusion 官方 MCP 服务" in d_url.format_text()

    # 3. Active Fusion command dialog blocking script
    def dialog_responder(req, _idx):
        m = req["body"]["method"]
        if m == "initialize":
            return (200, {"Content-Type": "application/json"}, json.dumps({"jsonrpc": "2.0", "id": 1, "result": {}}))
        if m == "notifications/initialized":
            return (202, {}, b"")
        inner = json.dumps({"message": "RuntimeError: Cannot execute script while a command dialog is open.", "success": False})
        return (
            200,
            {"Content-Type": "application/json"},
            json.dumps({"jsonrpc": "2.0", "id": 2, "result": {"isError": True, "content": [{"type": "text", "text": inner}]}}),
        )

    with _mcp_server(dialog_responder) as (url, _):
        d_dlg = Diagnostics()
        assert fusion_mcp.pull_from_fusion(tmp_path, TOOL, d_dlg, url=url) is None
        assert d_dlg.codes() == ["E702"]
        txt_dlg = d_dlg.format_text()
        assert "Fusion 当前有未关闭的命令弹窗，暂时无法导出网格" in txt_dlg
        assert "切回 Fusion 按 Esc 关掉当前正在编辑的命令弹窗后再重跑 pull" in txt_dlg

    # 4. outcome == "no_design"
    def outcome_responder(payload):
        def _fn(req, _idx):
            m = req["body"]["method"]
            if m == "initialize":
                return (200, {"Content-Type": "application/json"}, json.dumps({"jsonrpc": "2.0", "id": 1, "result": {}}))
            if m == "notifications/initialized":
                return (202, {}, b"")
            inner = json.dumps({"message": "FURDF_PULL_JSON:" + json.dumps(payload, ensure_ascii=False), "success": True}, ensure_ascii=False)
            return (200, {"Content-Type": "application/json"}, json.dumps({"jsonrpc": "2.0", "id": 2, "result": {"content": [{"type": "text", "text": inner}]}}))

        return _fn

    with _mcp_server(outcome_responder({"ok": False, "outcome": "no_design", "error": "Fusion 当前没有打开的三维设计文档"})) as (url, _):
        d_nd = Diagnostics()
        assert fusion_mcp.pull_from_fusion(tmp_path, TOOL, d_nd, url=url) is None
        assert d_nd.codes() == ["E702"]
        txt_nd = d_nd.format_text()
        assert "Fusion 当前没有打开的三维设计文档" in txt_nd
        assert "先在 Fusion 里打开要导出的机器人总装，再重跑 pull" in txt_nd

    # 5. outcome in ("config_error", "export_error")
    for outcome, err_msg in (("config_error", "[错误 E102] TOML 语法有错"), ("export_error", "Fusion 没按要求的精度出网格")):
        with _mcp_server(outcome_responder({"ok": False, "outcome": outcome, "error": err_msg})) as (url, _):
            d_err = Diagnostics()
            assert fusion_mcp.pull_from_fusion(tmp_path, TOOL, d_err, url=url) is None
            assert d_err.codes() == ["E702"] and err_msg in d_err.format_text()

    # 6. Top-level JSON-RPC error object (both dialog and generic script error)
    def rpc_error_responder(message: str):
        def _fn(req, _idx):
            m = req["body"]["method"]
            if m == "initialize":
                return (200, {"Content-Type": "application/json"}, json.dumps({"jsonrpc": "2.0", "id": 1, "result": {}}))
            if m == "notifications/initialized":
                return (202, {}, b"")
            return (200, {"Content-Type": "application/json"}, json.dumps({"jsonrpc": "2.0", "id": 2, "error": {"code": -32000, "message": message}}))

        return _fn

    with _mcp_server(rpc_error_responder("Cannot run while command dialog is open")) as (url, _):
        d_rpc_dlg = Diagnostics()
        assert fusion_mcp.pull_from_fusion(tmp_path, TOOL, d_rpc_dlg, url=url) is None
        assert d_rpc_dlg.codes() == ["E702"] and "未关闭的命令弹窗" in d_rpc_dlg.format_text()

    with _mcp_server(rpc_error_responder("Unexpected internal error")) as (url, _):
        d_rpc_gen = Diagnostics()
        assert fusion_mcp.pull_from_fusion(tmp_path, TOOL, d_rpc_gen, url=url) is None
        assert d_rpc_gen.codes() == ["E702"] and "Unexpected internal error" in d_rpc_gen.format_text()


def test_cli_pull_subcommand_flags_summary_warning_and_errors(tmp_path, monkeypatch, capsys):
    assert "pull" in cli.SUBCOMMANDS and "pull" in cli.ALL_SUBCOMMANDS
    assert cli.main(["pull", "--help"]) == 0
    help_out = capsys.readouterr().out
    for flag in ("--work", "--config", "--materials-only", "--force", "--url"):
        assert flag in help_out

    calls: list[dict] = []

    def fake_pull(work_dir, tool_dir, diags, *, mode="export", config_path=None, force_scan=False, url=None, timeout_s=300.0):
        calls.append(
            {
                "work_dir": work_dir,
                "tool_dir": tool_dir,
                "mode": mode,
                "config_path": config_path,
                "force_scan": force_scan,
                "url": url,
            }
        )
        return {
            "ok": True,
            "outcome": "exported" if mode == "export" else "materials",
            "document": "hexapod.f3d",
            "work_dir": str(work_dir),
            "instances": 12,
            "components": 5,
            "bodies": 8,
            "exported": 6,
            "skipped": 1,
            "hidden": 0,
            "failed": [{"key": "k9", "body": 0, "name": "BadBody", "error": "没有生成文件"}] if mode == "export" else [],
            "has_draft": True,
            "blender": None,
            "doc_modified_changed": False,
        }

    monkeypatch.setattr(fusion_mcp, "pull_from_fusion", fake_pull)
    cfg_file = tmp_path / "sub" / "hexapod.toml"
    rc = cli.main(["pull", "--config", str(cfg_file), "--force", "--url", "http://127.0.0.1:29999/mcp"])
    out = capsys.readouterr().out
    assert rc == 0
    assert calls[-1]["work_dir"] == cfg_file.resolve().parent
    assert calls[-1]["config_path"] == cfg_file.resolve()
    assert calls[-1]["mode"] == "export" and calls[-1]["force_scan"] is True and calls[-1]["url"] == "http://127.0.0.1:29999/mcp"
    assert "hexapod.f3d" in out and "导出 6" in out and "fusion_draft.toml" in out
    assert "W704" in out and "BadBody" in out and "0 个错误，1 个警告" in out

    # --materials-only + --work
    rc_mat = cli.main(["pull", "--work", str(tmp_path / "mat"), "--materials-only"])
    out_mat = capsys.readouterr().out
    assert rc_mat == 0 and calls[-1]["mode"] == "materials" and calls[-1]["work_dir"] == (tmp_path / "mat").resolve()
    assert "hexapod.f3d" in out_mat and "0 个错误，0 个警告" in out_mat

    # Default work dir (neither --work nor --config given -> current directory)
    cwd_dir = tmp_path / "cwd_work"
    cwd_dir.mkdir()
    monkeypatch.chdir(cwd_dir)
    assert cli.main(["pull"]) == 0
    capsys.readouterr()
    assert calls[-1]["work_dir"] == cwd_dir.resolve() and calls[-1]["config_path"] is None

    # Error propagation -> exit code 1
    def failing_pull(work_dir, tool_dir, diags, **kw):
        diags.error("E702", "", "Fusion 当前没有打开的三维设计文档", "先在 Fusion 里打开要导出的机器人总装，再重跑 pull")
        return None

    monkeypatch.setattr(fusion_mcp, "pull_from_fusion", failing_pull)
    assert cli.main(["pull", "--work", str(tmp_path)]) == 1
    err_out = capsys.readouterr().out
    assert "E702" in err_out and "1 个错误，0 个警告" in err_out
