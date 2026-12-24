"""MuJoCo 碰撞体的凸分解。构建本身不依赖 coacd：这里只用标准库，分解脚本以字符串放在 PROBE_SRC 里，
写到 cache/build/coacd_probe.py，再用「装了 coacd 的 Python」对每个 link 起一次子进程；结果按内容哈希缓存在 cache/coacd/。

子进程的约定（只此一处，测试里的假探针也照这个）：
    <python> coacd_probe.py <参数 json> <结果 json>      cwd = build 文件夹
参数 json：{"obj": 输入 OBJ 的绝对路径, "threshold": float, "seed": int}（OBJ 单位米；探针自己读 OBJ，Windows 上非 ASCII 路径才稳）。
结果 json：{"coacd_version", "mesh_m3": float|null（网格不封闭时为 null）, "seconds", "pieces": [{"verts", "faces", "m3"}]}。
退出码非 0、超时、或没写出结果 → 这个 link 失败（E905）。
"""
from __future__ import annotations

import hashlib
import json
import os
import subprocess
import time
from pathlib import Path

import furdf

from . import mjcheck
from .diag import Diagnostics
from .meshfmt import dae_triangles, write_obj
from .model import RobotModel
from .vec import Vec

SEED = 1
FAT_THRESHOLD = 2.0
SLIVER_M3 = 1e-9                 # 1 mm³：比这小的块是薄片，丢掉
TIMEOUT_S = 600.0                # 每个 link 的子进程
OMP_THREADS: str | None = None   # 不是 None 时给子进程设 OMP_NUM_THREADS
FILE_NAME = "decompose.json"
PROBE_NAME = "coacd_probe.py"
CACHE_SUBDIR = "coacd"
CACHE_FORMAT = "furdf.coacd_cache"
TAIL_LINES = 5

PROBE_SRC = '''"""由 Furdf 写出，用 CoACD 把一个网格分成若干凸块。用法：python coacd_probe.py <参数 json> <结果 json>"""
import importlib.metadata
import json
import sys
import time

import coacd
import numpy as np


def read_obj(path):
    verts, faces = [], []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            t = line.split()
            if t and t[0] == "v":
                verts.append([float(x) for x in t[1:4]])
            elif t and t[0] == "f":
                faces.append([int(x.split("/")[0]) - 1 for x in t[1:4]])
    return np.asarray(verts, dtype=np.float64).reshape(-1, 3), np.asarray(faces, dtype=np.int32).reshape(-1, 3)


def volume(v, f):
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    return float(abs(np.einsum("ij,ij->i", a, np.cross(b, c)).sum()) / 6.0)


def is_closed(f):
    if len(f) == 0:
        return False
    e = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    e.sort(axis=1)
    _, counts = np.unique(e, axis=0, return_counts=True)
    return bool((counts == 2).all())


def main(args_path, out_path):
    with open(args_path, encoding="utf-8") as fh:
        args = json.load(fh)
    coacd.set_log_level("error")
    v, f = read_obj(args["obj"])
    t0 = time.monotonic()
    parts = coacd.run_coacd(coacd.Mesh(v, f), threshold=args["threshold"], seed=args["seed"])
    try:
        version = importlib.metadata.version("coacd")
    except importlib.metadata.PackageNotFoundError:      # 没有包元数据的 coacd（find_coacd 也当 "unknown" 收）
        version = "unknown"
    res = {"coacd_version": version, "mesh_m3": volume(v, f) if is_closed(f) else None,
           "seconds": time.monotonic() - t0, "pieces": []}
    for pv, pf in parts:
        pv, pf = np.asarray(pv, dtype=np.float64), np.asarray(pf, dtype=np.int64)
        res["pieces"].append({"verts": pv.tolist(), "faces": pf.tolist(), "m3": volume(pv, pf)})
    with open(out_path, "w", encoding="utf-8") as fh:
        json.dump(res, fh)


main(sys.argv[1], sys.argv[2])
'''

run_probe = mjcheck._run_polled        # pipeline 按名字取、测试 monkeypatch 它


def find_coacd(tried: list[str] | None = None, tick=None) -> tuple[list[str], str] | None:
    """(能 import coacd 的 Python 命令, coacd 版本)；找不到返回 None，取不到版本记 "unknown"。"""
    py = mjcheck.find_python(tick=tick, tried=tried, module="coacd")
    if py is None:
        return None
    version = "unknown"
    try:
        r = mjcheck._run_polled([*py, "-c", "import importlib.metadata as m; print(m.version('coacd'))"], timeout=mjcheck.FIND_TIMEOUT_S, tick=tick)
        if r.returncode == 0 and r.stdout.strip():
            version = r.stdout.strip().splitlines()[-1].strip()
    except (OSError, subprocess.SubprocessError):
        pass
    return py, version


def cache_key(obj_bytes: bytes, threshold: float, coacd_version: str) -> str:
    h = hashlib.sha256(obj_bytes)
    h.update(f"\0{threshold!r}\0{SEED}\0{coacd_version}\0{furdf.__version__}".encode("utf-8"))
    return h.hexdigest()


def _num(x) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def _valid(entry) -> bool:
    """缓存条目 / 探针结果的形状是否可用。"""
    if not isinstance(entry, dict) or not isinstance(entry.get("coacd_version"), str) or not _num(entry.get("seconds")):
        return False
    if entry.get("mesh_m3") is not None and not _num(entry["mesh_m3"]):
        return False
    pieces = entry.get("pieces")
    return isinstance(pieces, list) and all(
        isinstance(p, dict) and isinstance(p.get("verts"), list) and isinstance(p.get("faces"), list) and _num(p.get("m3")) for p in pieces)


def kept_pieces(entry: dict) -> list[dict]:
    """体积不小于 SLIVER_M3 的块，保持原顺序。"""
    return [p for p in entry["pieces"] if p["m3"] >= SLIVER_M3]


def _cache_file(cache_dir: Path, key: str) -> Path:
    return Path(cache_dir) / CACHE_SUBDIR / f"{key}.json"


def _read_cache(cache_dir: Path, key: str) -> dict | None:
    try:
        entry = json.loads(_cache_file(cache_dir, key).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return entry if _valid(entry) and entry.get("format") == CACHE_FORMAT else None


def _write_cache(cache_dir: Path, key: str, entry: dict) -> None:
    path = _cache_file(cache_dir, key)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f"{key}.{os.getpid()}.tmp")
    tmp.write_text(json.dumps({"format": CACHE_FORMAT, "version": 1, **entry}), encoding="utf-8")
    os.replace(tmp, path)


def load_pieces(cache_dir: Path, key: str) -> list[tuple[list[Vec], list[tuple[int, int, int]]]]:
    """kept_pieces 的几何（顶点米、三角形序号），给 mjcf 步骤写 STL。缓存条目读不了就抛 ValueError。"""
    entry = _read_cache(cache_dir, key)
    if entry is None:
        raise ValueError(f"凸分解缓存 {key[:12]} 读不了，重新构建一次会重算")
    try:
        return [([(float(v[0]), float(v[1]), float(v[2])) for v in p["verts"]], [(int(f[0]), int(f[1]), int(f[2])) for f in p["faces"]])
                for p in kept_pieces(entry)]
    except (IndexError, TypeError):
        raise ValueError(f"凸分解缓存 {key[:12]} 读不了，重新构建一次会重算") from None


HINT_MESH = "这个 link 的网格有问题：先在 Fusion 里检查它的零件，再在 Fusion 里重新运行 Furdf，选「是（导出并构建）」"
HINT_SLIVER = "这个 link 太小或太薄，分出的块都不到 1 mm³；不需要它碰撞的话，可以在配置里把它的零件并进别的 link"


def _fail(diags: Diagnostics, link: str, reason: str, threshold: float, hint: str | None = None) -> None:
    diags.error("E905", f"link[{link}]", f"CoACD 分解 {link} 失败：{mjcheck.hide_home(reason)}",      # 报错原文里带路径：家目录写成 ~
                hint or f"可以把 [mujoco] coacd_threshold 调大一些再试（现在是 {threshold:g}），或者把这条消息反馈")


def _probe_link(py, run, probe: Path, args_path: Path, out_path: Path, obj: Path, build_dir: Path, threshold: float, tick, platform):
    """跑一次探针。返回 (结果 dict, None) 或 (None, 失败原因)。"""
    args_path.write_text(json.dumps({"obj": str(obj.resolve()), "threshold": threshold, "seed": SEED}), encoding="utf-8")
    out_path.unlink(missing_ok=True)
    env = {**os.environ, "OMP_NUM_THREADS": OMP_THREADS} if OMP_THREADS is not None else None
    try:
        r = run([*py, str(probe), str(args_path), str(out_path)], cwd=build_dir, timeout=TIMEOUT_S, tick=tick, platform=platform, env=env)
    except subprocess.TimeoutExpired:
        return None, f"超时（{TIMEOUT_S:g} 秒）"
    except (OSError, subprocess.SubprocessError) as e:
        return None, f"起不了子进程：{e}"
    if r.returncode != 0:
        tail = mjcheck._tail(r.stderr)[-TAIL_LINES:]
        return None, f"子进程退出码 {r.returncode}" + ("：" + " | ".join(tail) if tail else "")
    try:
        res = json.loads(out_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        res = None
    return (res, None) if _valid(res) else (None, "子进程正常退出，却没有写出可用的结果")


def decompose(model: RobotModel, output_dir: Path, cache_dir: Path, build_dir: Path, diags: Diagnostics, *,
              find=find_coacd, run=run_probe, tick=None, progress=None, starting=None, platform: str | None = None) -> dict | None:
    """给每个带碰撞体的 link 做凸分解。成功：写 build_dir/decompose.json、胖度超标的 link 报 W901，返回 json 的内容；失败：诊断加进 diags，删掉旧的 decompose.json，返回 None。
    某个 link 失败后继续处理下一个，一次报出所有失败的 link。"""
    output_dir, cache_dir, build_dir = Path(output_dir), Path(cache_dir), Path(build_dir)
    build_dir.mkdir(parents=True, exist_ok=True)
    target = build_dir / FILE_NAME
    target.unlink(missing_ok=True)
    threshold = float(model.plan.mujoco.get("coacd_threshold", 0.05))
    names = [k.name for k in model.links if model.plan.meshes.get(k.name)]
    py, version = None, None
    if names:
        tried: list[str] = []
        found = find(tried=tried, tick=tick)
        if found is None:
            diags.error("E904", "", "没找到装了 coacd 的 Python，没有输出 MuJoCo 文件",
                        mjcheck.install_hint(tried, module="coacd") + "；不需要 MuJoCo 文件的话，在配置里写 [mujoco] enabled = false")
            return None
        py, version = found
    probe, args_path, out_path = build_dir / PROBE_NAME, build_dir / "coacd_args.json", build_dir / "coacd_result.json"
    if names:
        probe.write_text(PROBE_SRC, encoding="utf-8")
    rows, failed, total = [], False, 0.0
    for k, link in enumerate(names, 1):
        if progress is not None:
            progress(k, len(names), f"凸分解 {link}（{k}/{len(names)}）")
        dae = output_dir / "meshes" / f"{link}.dae"
        try:
            verts, tris = dae_triangles(dae)
        except (OSError, ValueError) as e:
            verts, tris = [], []
            reason = f"读不了 meshes/{link}.dae（{e}）"
        else:
            reason = "meshes/{}.dae 里没有三角形".format(link) if not tris else None
        if reason is not None:
            _fail(diags, link, reason, threshold, HINT_MESH)
            failed = True
            continue
        obj = build_dir / f"coacd_{link}.obj"
        write_obj(obj, verts, tris)
        key = cache_key(obj.read_bytes(), threshold, version)
        entry, seconds = _read_cache(cache_dir, key), 0.0
        cached = entry is not None
        if entry is None:
            if starting is not None:
                starting(k, len(names), link)      # 缓存里没有：真的要起子进程了
            t0, hint = time.monotonic(), None
            res, reason = _probe_link(py, run, probe, args_path, out_path, obj, build_dir, threshold, tick, platform)
            seconds = time.monotonic() - t0
            total += seconds
            if res is not None:
                if not res["pieces"]:
                    reason = "没有分出任何块"
                elif not kept_pieces(res):
                    reason, hint = "分出的块都是体积小于 1 mm³ 的薄片", HINT_SLIVER
            obj.unlink(missing_ok=True)
            if reason is not None:
                _fail(diags, link, reason, threshold, hint)
                failed = True
                continue
            entry = {"threshold": threshold, "seed": SEED, **res}
            _write_cache(cache_dir, key, entry)
        else:
            obj.unlink(missing_ok=True)
        kept = kept_pieces(entry)
        pieces_m3 = sum(p["m3"] for p in kept)
        mesh_m3 = entry.get("mesh_m3")
        rows.append({"link": link, "key": key, "pieces": len(kept), "dropped": len(entry["pieces"]) - len(kept), "mesh_m3": mesh_m3,
                     "pieces_m3": pieces_m3, "ratio": pieces_m3 / mesh_m3 if mesh_m3 else None, "cached": cached, "seconds": seconds})
    if failed:
        return None
    data = {"format": "furdf.decompose", "version": 1, "python": py, "coacd_version": version, "threshold": threshold, "seed": SEED,
            "fat_threshold": FAT_THRESHOLD, "sliver_m3": SLIVER_M3, "seconds": total, "links": rows}
    target.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    used = {r["key"] + ".json" for r in rows}
    for f in (cache_dir / CACHE_SUBDIR).glob("*.json") if (cache_dir / CACHE_SUBDIR).is_dir() else ():
        if f.name not in used:
            f.unlink(missing_ok=True)
    diags.extend(decompose_diagnostics(data))
    return data


def decompose_diagnostics(data: dict) -> Diagnostics:
    """decompose.json -> W901（胖度超过 json 里写的阈值）。步骤和报告共用这一处措辞，报告在步骤被跳过时也靠它重新算。"""
    d = Diagnostics()
    if not isinstance(data, dict):
        return d
    thr = data.get("fat_threshold")
    rows = data.get("links")
    for r in (rows if isinstance(rows, list) else ()):
        if not isinstance(r, dict):
            continue
        name, ratio = r.get("link"), r.get("ratio")
        if isinstance(name, str) and _num(ratio) and _num(thr) and ratio > thr:
            d.warn("W901", f"link[{name}]", f"{name} 凸分解以后还是太胖：碰撞块体积是网格的 {ratio:.1f} 倍",
                   "块之间的重叠会被重复计入，胖度略偏大；还嫌粗可以把 [mujoco] coacd_threshold 调小")
    return d
