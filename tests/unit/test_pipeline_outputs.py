from fakes.scenes import library
import json

from furdf.core import cli, launcher, report


def test_step_reruns_when_its_output_was_deleted(tmp_path, monkeypatch, capsys):
    cfg = library.write_work("arm3", tmp_path)
    assert cli.main(["build", "--config", str(cfg)]) == 0
    urdf_file, md = next(tmp_path.glob("*.urdf")), tmp_path / "report.md"
    stamp = urdf_file.stat().st_mtime_ns
    assert cli.main(["build", "--config", str(cfg)]) == 0
    assert urdf_file.stat().st_mtime_ns == stamp               # 什么都没变：跳过，文件没被重写
    status = launcher.read_status(tmp_path / "cache" / "build")
    want = report.summary_text(json.loads((tmp_path / "report.json").read_text(encoding="utf-8")))
    assert want and status["summary"] == want                  # 报告步骤跳过时，摘要也要写进状态文件（弹窗显示它）
    urdf_file.unlink()
    md.unlink()
    assert cli.main(["build", "--config", str(cfg)]) == 0
    assert urdf_file.is_file() and md.is_file()                # 成品被删了：重新生成
    monkeypatch.setattr(report, "build_report", lambda *a, **k: 1 / 0)    # 报告自己出了意外：构建失败，但原因写在 E701 里，不是崩溃
    assert cli.main(["build", "--config", str(cfg), "--force"]) == 1
    assert "E701" in capsys.readouterr().out
