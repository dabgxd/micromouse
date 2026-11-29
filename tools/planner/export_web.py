"""Xuất dữ liệu sân cho web buổi thi: tools/race_web/course.json.

Gồm: biên vùng được đi, ô gạch, box tĩnh (id, tâm), ô có thể đặt box ngẫu nhiên, vạch xuất phát / đích, vạch chia
phần + pose chỉnh xe, quỹ đạo chính (lấy từ lib/nav/gen/nav_data.c để khớp đúng firmware), thông số xe và ToF.
Chạy lại khi sửa map.json / config.json hoặc sau plan.py:

    tools/.venv/bin/python tools/planner/export_web.py
"""
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
from partitions import build_lines  # noqa: E402
from pipeline import Context  # noqa: E402

OUT = os.path.join(ROOT, "tools", "race_web", "course.json")
NAV_DATA = os.path.join(ROOT, "lib", "nav", "gen", "nav_data.c")


def _c_table(txt, name):
    blk = txt[txt.index(name):]
    blk = blk[blk.index("{") + 1:blk.index("};")]
    rows = []
    for ln in blk.splitlines():
        ln = ln.split("/*")[0].strip()
        if ln.startswith("{"):
            rows.append([float(v) for v in re.findall(r"-?\d+\.?\d*(?:e-?\d+)?", ln)])
    return rows


def main():
    ctx = Context()
    m, cfg = ctx.m, ctx.cfg
    txt = open(NAV_DATA, encoding="utf-8").read()
    nominal = _c_table(txt, "NAV_NOMINAL[NAV_NOM_N]")      # s, x, y, th, k, v
    backup = _c_table(txt, "NAV_BACKUP[NAV_BAK_N]")        # quỹ đạo phụ
    lines_c = _c_table(txt, "NAV_LINES[NAV_LINE_N]")       # ax, ay, bx, by, nx, ny, tile, idx, rx, ry, rth
    lines = build_lines(m)
    r = cfg["robot"]
    course = {
        "_comment": "Sinh bởi tools/planner/export_web.py - không sửa tay. Đơn vị mm, rad.",
        "tile_mm": m.tile,
        "box_mm": m.box,
        "tiles": m.tiles,
        "polygon": [[float(x), float(y)] for x, y in m.polygon],
        "static_boxes": [{"id": int(b), "x": x, "y": y} for b, x, y in m.boxes],
        "random_tiles": [t for t in m.tiles if t["id"] in m.random_tiles],
        "start_line": {"y": 0.0, "x_min": 0.0, "x_max": float(m.tile)},
        "finish_line": m.finish_line,
        "lines": [{"k": ln.k, "a": [float(ln.a[0]), float(ln.a[1])], "b": [float(ln.b[0]), float(ln.b[1])],
                   "resume": [row[8], row[9], row[10]] if row[7] >= 0 else None}
                  for ln, row in zip(lines, lines_c)],
        "nominal": [[round(p[1], 1), round(p[2], 1), round(p[3], 4), round(p[5], 3)] for p in nominal],
        "backup": [[round(p[1], 1), round(p[2], 1), round(p[3], 4), round(p[5], 3)] for p in backup],
        "car": {"front": r["front_mm"], "rear": r["rear_mm"], "half_width": r["half_width_mm"],
                "track": r["track_mm"]},
        "tof": {"names": ["L90", "L45", "M0", "R45", "R90"],
                "mount": [{"x": t["x"], "y": t["y"], "a": math.radians(t["deg"])} for t in r["tof"]],
                "fov": math.radians(r["tof_fov_deg"]), "max_mm": r["tof_max_mm"], "latency_ms": 25},
    }
    with open(OUT, "w", encoding="utf-8") as f:
        json.dump(course, f, ensure_ascii=False, separators=(",", ":"))
    print(f"Đã ghi {os.path.relpath(OUT, ROOT)}: {len(course['static_boxes'])} box, {len(course['lines'])} vạch, "
          f"{len(course['nominal'])} điểm quỹ đạo")


if __name__ == "__main__":
    main()
