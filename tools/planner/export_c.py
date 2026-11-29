"""Sinh dữ liệu C cho firmware (lib/nav/gen/) từ map.json + config.json + quỹ đạo đã lập.

  nav_params.h : tham số thuật toán (config.json) và kích thước xe
  nav_data.h/c : quỹ đạo chính, vạch chia phần + pose chỉnh xe, box tĩnh, biên sân, trường khoảng cách

Firmware chỉ đọc các file này, nên Python (mô phỏng) và C (trên xe) luôn dùng cùng một bộ số.
"""
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
GEN = os.path.normpath(os.path.join(HERE, "..", "..", "lib", "nav", "gen"))

FIELD_RES_MM = 10.0   # bước lưới trường khoảng cách trong firmware
FIELD_UNIT_MM = 2.0   # int8: 1 đơn vị = 2 mm, bão hoà ±254 mm

HEAD = "/* Tự động sinh bởi tools/planner/plan.py (export_c.py) - KHÔNG SỬA TAY. */"


def _f(v):
    s = f"{float(v):.6g}"
    if "e" not in s and "." not in s:
        s += ".0"
    return s + "f"


def write_params(cfg, m, path):
    r, c, e, d, rc, cl = cfg["robot"], cfg["control"], cfg["ekf"], cfg["detect"], cfg["recovery"], cfg["clearance"]
    a, ra, sm, sp, sim = cfg["astar"], rc["astar"], cfg["smooth"], cfg["speed"], cfg["sim"]
    L = [HEAD, "#ifndef NAV_PARAMS_H", "#define NAV_PARAMS_H", "",
         "/* Đơn vị: mm, rad, m/s, s (trừ khi ghi khác). Nguồn: tools/planner/config.json. */", ""]
    w = L.append

    def d_(name, val, cmt=""):
        w(f"#define {name:<26} {val}" + (f" /* {cmt} */" if cmt else ""))

    w("/* ---- xe (gốc tại tâm trục bánh, x hướng mũi xe) ---- */")
    d_("NAV_CAR_FRONT", _f(r["front_mm"]))
    d_("NAV_CAR_REAR", _f(r["rear_mm"]))
    d_("NAV_CAR_HW", _f(r["half_width_mm"]), "nửa bề rộng")
    d_("NAV_TRACK", _f(r["track_mm"]))
    d_("NAV_WHEEL_W", _f(r.get("wheel_width_mm", 18)))
    d_("NAV_WHEEL_D", _f(r["wheel_diameter_mm"]))
    w("")
    w("/* ---- ToF: vị trí so với tâm trục bánh, góc so với mũi xe (dương = trái) ---- */")
    d_("NAV_TOF_N", len(r["tof"]))
    w("#define NAV_TOF_MOUNT { " + ", ".join(
        f"{{{_f(t['x'])}, {_f(t['y'])}, {_f(math.radians(t['deg']))}}}" for t in r["tof"]) + " }")
    d_("NAV_TOF_FOV", _f(math.radians(r["tof_fov_deg"])))
    d_("NAV_TOF_MAX_MM", _f(r["tof_max_mm"]))
    d_("NAV_TOF_SIGMA_REL", _f(sim["tof_sigma_rel"]), "nhiễu tỉ lệ (dùng làm R của EKF)")
    d_("NAV_TOF_SIGMA_MM", _f(sim["tof_sigma_mm"]))
    w("")
    w("/* ---- bám quỹ đạo (Kanayama): w = v*k + v*(k_y*e_y + k_th*sin(e_th)), e_y tính bằng m ---- */")
    d_("NAV_K_Y", _f(c["k_y"]))
    d_("NAV_K_TH", _f(c["k_theta"]))
    d_("NAV_K_X", _f(c["k_x"]))
    d_("NAV_V_MIN", _f(c["v_min_mps"]))
    d_("NAV_LOOKAHEAD_MM", _f(c["lookahead_mm"]))
    d_("NAV_STOP_FRONT_MM", _f(c["stop_front_mm"]), "phanh khẩn cấp khi M0 nhỏ hơn")
    w("")
    w("/* ---- EKF ---- */")
    d_("NAV_EKF_ENABLE", 1 if e["enable"] else 0)
    d_("NAV_Q_DIST_REL", _f(e["q_dist_rel"]))
    d_("NAV_Q_GYRO", _f(math.radians(e["q_gyro_dps"])), "rad/s")
    d_("NAV_Q_GYRO_SCALE", _f(e["q_gyro_scale"]))
    d_("NAV_GATE_CHI2", _f(e["gate_chi2"]))
    d_("NAV_EKF_MAX_RANGE", _f(e["max_range_mm"]))
    d_("NAV_EKF_MAX_INC", _f(math.radians(e["max_incidence_deg"])))
    d_("NAV_P0_XY", _f(sim["start_err_mm"]), "độ lệch chuẩn vị trí lúc đặt xe")
    d_("NAV_P0_TH", _f(math.radians(sim["start_err_deg"])))
    w("")
    w("/* ---- phát hiện box lạ ---- */")
    d_("NAV_DET_HIT", d["hit_thresh"])
    d_("NAV_DET_DECAY_S", _f(d["decay_s"]))
    d_("NAV_DET_MAX_RANGE", _f(d["max_range_mm"]))
    d_("NAV_DET_REPLAN_SHIFT", _f(d["replan_shift_mm"]))
    d_("NAV_DET_MAX_SPREAD", _f(d["max_spread_mm"]))
    d_("NAV_DET_LOCK_READS", d["lock_reads"])
    d_("NAV_DET_INFLATE_K", _f(d["inflate_k_mm"]))
    d_("NAV_DET_INFLATE_MAX", _f(d["inflate_max_mm"]))
    d_("NAV_DET_SPLIT_BACK", _f(d["split_back_mm"]))
    d_("NAV_DET_JOIN_AHEAD", _f(d["join_ahead_mm"]))
    d_("NAV_DET_H_WEIGHT", _f(d["h_weight"]))
    w("")
    w("/* ---- khoảng cách an toàn ---- */")
    d_("NAV_BOX_HARD", _f(cl["box_hard_mm"]))
    d_("NAV_BOX_SOFT", _f(cl["box_soft_mm"]))
    d_("NAV_WALL_HARD", _f(cl["wall_hard_mm"]))
    d_("NAV_WALL_SOFT", _f(cl["wall_soft_mm"]))
    w("")
    w("/* ---- Hybrid A* (trên xe dùng lưới thô của quỹ đạo cứu cho cả nhánh né) ---- */")
    d_("NAV_R_MIN", _f(a["r_min_mm"]))
    d_("NAV_A_XY_RES", _f(ra["xy_res_mm"]))
    d_("NAV_A_TH_BINS", ra["theta_bins"])
    d_("NAV_A_STEP", _f(ra["step_mm"]))
    d_("NAV_A_SUBSTEPS", a["substeps"])
    d_("NAV_A_W_CURV", _f(a["w_curv"]))
    d_("NAV_A_W_DCURV", _f(a["w_dcurv"]))
    d_("NAV_A_W_SOFT", _f(a["w_soft"]))
    w("")
    w("/* ---- quỹ đạo cứu: lùi + xoay tại chỗ ---- */")
    d_("NAV_RCV_ENABLE", 1 if rc["enable"] else 0)
    d_("NAV_RCV_W_REV", _f(rc["w_rev"]))
    d_("NAV_RCV_W_SWITCH", _f(rc["w_switch_mm"]))
    d_("NAV_RCV_W_SPIN", _f(rc["w_spin_mm_per_rad"]), "mm/rad")
    d_("NAV_RCV_SPIN_STEP", _f(math.radians(rc["spin_step_deg"])))
    d_("NAV_RCV_MIN_CLEAR", _f(rc["min_clear_mm"]))
    d_("NAV_RCV_H_WEIGHT", _f(rc["h_weight"]))
    d_("NAV_RCV_V", _f(rc["v_mps"]))
    d_("NAV_RCV_SPIN_RATE", _f(math.radians(rc["spin_rate_dps"])), "rad/s")
    d_("NAV_RCV_STOP_FRONT", _f(rc["stop_front_mm"]))
    d_("NAV_RCV_TRIGGER_S", _f(rc["trigger_stop_s"]))
    d_("NAV_RCV_MAX_ATTEMPTS", rc["max_attempts"])
    d_("NAV_RCV_MAX", rc["max_recoveries"])
    w("")
    w("/* ---- làm mượt ---- */")
    d_("NAV_SM_SPACING", _f(sm["spacing_mm"]))
    d_("NAV_SM_W_SMOOTH", _f(sm["w_smooth"]))
    d_("NAV_SM_W_SOFT", _f(sm["w_soft"]))
    d_("NAV_SM_W_HARD", _f(sm["w_hard"]))
    d_("NAV_SM_W_CURV", _f(sm["w_curv"]))
    d_("NAV_SM_W_DEV", _f(sm["w_dev"]))
    w("")
    w("/* ---- profile vận tốc: đoạn thẳng chạy v_max, trước cua giảm tốc theo a_dec, trong cua v <= sqrt(a_lat/k) ---- */")
    d_("NAV_V_MAX", _f(sp["v_max_mps"]))
    d_("NAV_A_LAT", _f(sp["a_lat_mps2"]))
    d_("NAV_A_ACC", _f(sp["a_acc_mps2"]))
    d_("NAV_A_DEC", _f(sp["a_dec_mps2"]))
    d_("NAV_SAMPLE_MM", _f(cfg["output"]["sample_mm"]))
    w("")
    w("/* ---- đích ---- */")
    d_("NAV_GOAL_Y_MAX", _f(cfg["goal"]["axle_y_max_mm"]), "tâm trục bánh phải xuống dưới mức này")
    d_("NAV_GOAL_TH_TOL", _f(math.radians(cfg["goal"]["heading_tol_deg"])))
    w("")
    w("#endif /* NAV_PARAMS_H */")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")


def _field_i8(arr):
    q = np.clip(np.round(arr / FIELD_UNIT_MM), -127, 127).astype(int)
    return q


def write_data(m, traj, v, lines, cross, rec, t_total, path_h, path_c, backup):
    # trường khoảng cách: lấy mẫu lưới 5 mm của Map thành 10 mm
    step = int(round(FIELD_RES_MM / 5.0))
    fb = _field_i8(m.f_box[::step, ::step])
    fw = _field_i8(m.f_wall[::step, ::step])
    ny, nx = fb.shape
    rt = [t for t in m.tiles if t["id"] in m.random_tiles]
    fl = m.finish_line

    H = [HEAD, "#ifndef NAV_DATA_H", "#define NAV_DATA_H", "", "#include <stdint.h>", "",
         '#include "nav_types.h"', "",
         f"#define NAV_NOM_N        {len(traj)}",
         f"#define NAV_NOM_TIME_S   {t_total:.2f}f /* ước tính theo profile vận tốc */",
         f"#define NAV_BAK_N        {len(backup[0])} /* quỹ đạo phụ (vòng trên box 14, bên phải box 15/16) */",
         f"#define NAV_BAK_BRANCH   {backup[2]} /* NAV_BACKUP[0] = NAV_NOMINAL[NAV_BAK_BRANCH] */",
         f"#define NAV_LINE_N       {len(lines)}",
         f"#define NAV_BOX_N        {len(m.boxes)}",
         f"#define NAV_BOX_HALF     {m.box / 2:.1f}f",
         f"#define NAV_POLY_N       {len(m.polygon)}",
         f"#define NAV_RTILE_N      {len(rt)}",
         f"#define NAV_TILE_MM      {float(m.tile):.1f}f",
         f"#define NAV_FINISH_Y     {float(fl['y']):.1f}f",
         f"#define NAV_FINISH_X0    {float(fl['x_min']):.1f}f",
         f"#define NAV_FINISH_X1    {float(fl['x_max']):.1f}f",
         "",
         "/* Trường khoảng cách (int8, 1 đơn vị = 2 mm): box tĩnh (dương = ngoài box) và biên (dương = trong sân) */",
         f"#define NAV_FIELD_X0     {float(m.fx0):.1f}f",
         f"#define NAV_FIELD_Y0     {float(m.fy0):.1f}f",
         f"#define NAV_FIELD_RES    {FIELD_RES_MM:.1f}f",
         f"#define NAV_FIELD_UNIT   {FIELD_UNIT_MM:.1f}f",
         f"#define NAV_FIELD_NX     {nx}",
         f"#define NAV_FIELD_NY     {ny}",
         "",
         "extern const nav_pt_t NAV_NOMINAL[NAV_NOM_N];      /* quỹ đạo chính, mỗi 10 mm */",
         "extern const nav_pt_t NAV_BACKUP[NAV_BAK_N];       /* quỹ đạo phụ, mỗi 10 mm */",
         "extern const nav_line_t NAV_LINES[NAV_LINE_N];     /* vạch chia phần + pose chỉnh xe */",
         "extern const float NAV_BOXES[NAV_BOX_N][2];        /* tâm box tĩnh */",
         "extern const float NAV_POLY[NAV_POLY_N][2];        /* biên vùng được phép đi */",
         "extern const float NAV_RTILES[NAV_RTILE_N][4];     /* ô có thể đặt box ngẫu nhiên: x0, y0, x1, y1 */",
         "extern const int8_t NAV_FIELD_BOX[NAV_FIELD_NY * NAV_FIELD_NX];",
         "extern const int8_t NAV_FIELD_WALL[NAV_FIELD_NY * NAV_FIELD_NX];",
         "", "#endif /* NAV_DATA_H */"]
    with open(path_h, "w", encoding="utf-8") as f:
        f.write("\n".join(H) + "\n")

    C = [HEAD, '#include "nav_data.h"', "",
         "const nav_pt_t NAV_NOMINAL[NAV_NOM_N] = {"]
    for (s, x, y, th, k), vv in zip(traj, v):
        C.append(f"  {{{s:.1f}f, {x:.2f}f, {y:.2f}f, {th:.5f}f, {k:.7f}f, {vv:.3f}f}},")
    C += ["};", "", "const nav_pt_t NAV_BACKUP[NAV_BAK_N] = {"]
    for (s, x, y, th, k), vv in zip(backup[0], backup[1]):
        C.append(f"  {{{s:.1f}f, {x:.2f}f, {y:.2f}f, {th:.5f}f, {k:.7f}f, {vv:.3f}f}},")
    C += ["};", "", "const nav_line_t NAV_LINES[NAV_LINE_N] = {"]
    for ln, idx, r in zip(lines, cross, rec):
        rx, ry, rth = r["pose"] if r else (0.0, 0.0, 0.0)
        C.append(f"  {{{ln.a[0]:.1f}f, {ln.a[1]:.1f}f, {ln.b[0]:.1f}f, {ln.b[1]:.1f}f, {ln.n[0]:.5f}f, {ln.n[1]:.5f}f, "
                 f"{ln.tile}, {-1 if idx is None else idx}, {rx:.1f}f, {ry:.1f}f, {rth:.5f}f}}, /* vạch {ln.k} */")
    C += ["};", "", "const float NAV_BOXES[NAV_BOX_N][2] = {"]
    for bid, x, y in m.boxes:
        C.append(f"  {{{x:.1f}f, {y:.1f}f}}, /* #{bid} */")
    C += ["};", "", "const float NAV_POLY[NAV_POLY_N][2] = {"]
    C += [f"  {{{p[0]:.1f}f, {p[1]:.1f}f}}," for p in m.polygon]
    C += ["};", "", "const float NAV_RTILES[NAV_RTILE_N][4] = {"]
    C += [f"  {{{t['x0']:.1f}f, {t['y0']:.1f}f, {t['x0'] + m.tile:.1f}f, {t['y0'] + m.tile:.1f}f}}, /* ô {t['id']} */"
          for t in rt]
    C += ["};", ""]
    for name, arr in (("NAV_FIELD_BOX", fb), ("NAV_FIELD_WALL", fw)):
        C.append(f"const int8_t {name}[NAV_FIELD_NY * NAV_FIELD_NX] = {{")
        flat = arr.ravel()
        for i in range(0, len(flat), 32):
            C.append("  " + ",".join(str(int(q)) for q in flat[i:i + 32]) + ",")
        C += ["};", ""]
    with open(path_c, "w", encoding="utf-8") as f:
        f.write("\n".join(C) + "\n")


def export_all(ctx, traj, v, lines, cross, rec, t_total, backup):
    os.makedirs(GEN, exist_ok=True)
    write_params(ctx.cfg, ctx.m, os.path.join(GEN, "nav_params.h"))
    write_data(ctx.m, traj, v, lines, cross, rec, t_total,
               os.path.join(GEN, "nav_data.h"), os.path.join(GEN, "nav_data.c"), backup)
    return GEN
