import importlib.util
import sys
import types
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("furdf_probe_entry", REPO / "tools" / "probes" / "FurdfProbe" / "FurdfProbe.py")
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)


def test_letter_suffix_probe_names_are_registered(monkeypatch):
    fake = types.ModuleType("fprobe_lib.p_fake")
    for name in ("p01", "p01b", "p01bb", "p1", "p001"):
        setattr(fake, name, lambda p: {})
    monkeypatch.setitem(sys.modules, "fprobe_lib.p_fake", fake)
    monkeypatch.setattr(entry, "_PROBE_MODULES", ("p_fake",))
    assert sorted(entry._collect_registry()) == ["p01", "p01b"]
