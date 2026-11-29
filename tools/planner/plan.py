"""Lập quỹ đạo cho xe dò mê cung.

Chạy:  tools/.venv/bin/python tools/planner/plan.py
Kết quả nằm trong tools/planner/out/.
"""
import os
import sys

import numpy as np

from export import plot, write_recovery
from export_c import export_all
from partitions import box_partition, build_lines, crossing_index, recovery_table
from pipeline import OUT, Context, plan_backup, plan_nominal, speed_for


def main():
    os.makedirs(OUT, exist_ok=True)
    ctx = Context()
    m, car, cl = ctx.m, ctx.car, ctx.cl

    traj, raw, ok = plan_nominal(ctx)
    db, dw = car.clearance(m, traj[:, 1:4])
    bak, branch, ok_b = plan_backup(ctx, traj)
    ok = ok and ok_b

    v, t = speed_for(ctx, traj)
    print(f"[3] Vận tốc: dài {traj[-1, 0] / 1000:.2f} m, ước tính {t[-1]:.1f} s "
          f"(điểm tốc độ ≈ {(240 - t[-1]) / 6:.1f})")

    lines = build_lines(m)
    cross = crossing_index(car, traj, lines)
    missing = [ln.k for ln, c in zip(lines, cross) if c is None]
    box_line = {bid: box_partition(m, lines, x, y) for bid, x, y in m.boxes}
    rec = recovery_table(m, car, traj, lines, cross, cl)
    bad = [(r["k"], r["clear_box"], r["clear_wall"]) for r in rec
           if r and (r["clear_box"] < cl["box_soft_mm"] or r["clear_wall"] < cl["wall_soft_mm"])]
    print(f"[4] Vạch chia phần: {len(lines) - len(missing)}/{len(lines)} vạch được vượt"
          + (f", THIẾU: {missing}" if missing else ""))
    for k, rb, rw in bad:
        print(f"    !! Pose chỉnh xe tại vạch {k} sát vật cản (box {rb:.0f} mm, biên {rw:.0f} mm)")

    v_b, t_b = speed_for(ctx, bak)
    print(f"[3b] Quỹ đạo phụ: từ điểm tách tới đích {t_b[-1]:.1f} s (chính: {t[-1] - t[branch]:.1f} s)")
    gen = export_all(ctx, traj, v, lines, cross, rec, t[-1], backup=(bak, v_b, branch))
    write_recovery(os.path.join(OUT, "recovery_table.md"), m, lines, rec, box_line)
    np.savetxt(os.path.join(OUT, "trajectory.csv"), np.column_stack([traj, v, t]), delimiter=",",
               header="s_mm,x_mm,y_mm,theta_rad,kappa_1pmm,v_mps,t_s", fmt="%.5f")
    plot(os.path.join(OUT, "trajectory.png"), m, car, traj, v, t, db, dw, lines, rec, raw=raw)
    print(f"[5] Đã xuất: {os.path.relpath(gen)}/nav_params.h, nav_data.h/.c (cho firmware), "
          f"{os.path.relpath(OUT)}/recovery_table.md, trajectory.csv, trajectory.png")
    return 0 if ok and not missing else 1


if __name__ == "__main__":
    sys.exit(main())
