"""实测 9：Fusion 启动的后台 Blender 在 Fusion 退出后能不能继续跑完。"""
import json
import subprocess
import sys
import time

BEATS = 60

_BEAT_TEMPLATE = '''import json
import time

BEAT = {beat!r}
DONE = {done!r}
for i in range({beats}):
    with open(BEAT, "a", encoding="utf-8") as f:
        f.write(str(time.time()) + "\\n")
    time.sleep(1)
with open(DONE, "w", encoding="utf-8") as f:
    json.dump({{"beats": {beats}, "finished_at": time.time()}}, f)
'''


def p09(p):
    blender = p.params.get("blender")
    if not blender:
        raise ValueError("p09 需要参数 p09.blender=<Blender 可执行文件路径>")
    tmp = p.tmp_dir.resolve()
    beat_py = tmp / "beat.py"
    beat_py.write_text(_BEAT_TEMPLATE.format(beat=str(tmp / "beat.txt"), done=str(tmp / "done.json"),
                                             beats=BEATS), encoding="utf-8")
    for name in ("beat.txt", "done.json"):
        try:
            (tmp / name).unlink()
        except FileNotFoundError:
            pass
    started_at = time.time()
    log = open(tmp / "blender.log", "wb")
    try:
        kwargs = dict(stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, cwd=str(p.tmp_dir))
        if sys.platform == "win32":
            kwargs["creationflags"] = subprocess.DETACHED_PROCESS | subprocess.CREATE_NEW_PROCESS_GROUP
        else:
            kwargs["start_new_session"] = True
        proc = subprocess.Popen([blender, "-b", "--factory-startup", "-P", str(beat_py)], **kwargs)
    finally:
        log.close()
    return {"pid": proc.pid, "started_at": started_at, "tmp_dir": str(tmp)}
