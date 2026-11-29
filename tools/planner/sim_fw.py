"""Mô phỏng lượt thi chạy CHÍNH CODE C của firmware (lib/nav) trên máy tính.

Vật lý xe, cảm biến có nhiễu và chấm điểm giống sim.py; còn toàn bộ thuật toán trên xe (EKF, phát hiện box,
Hybrid A*, bám quỹ đạo, máy trạng thái) là thư viện C biên dịch với -DNAV_HOST và gọi qua ctypes.
Thời gian lập đường trên STM32 được giả lập bằng cách cho kết quả đến muộn theo mô hình tất định LAT_MODEL (theo số
node A* đã mở, lặp lại được giữa các lần chạy), hoặc --latency k lần thời gian tính trên PC (cách cũ, không lặp lại được).

Chạy (từ thư mục gốc project):
    tools/.venv/bin/python tools/planner/sim_fw.py                       # không có box ngẫu nhiên
    tools/.venv/bin/python tools/planner/sim_fw.py --box 1300 700 --plot
    tools/.venv/bin/python tools/planner/sim_fw.py --sweep 100           # quét tâm box trên lưới 100 mm
    tools/.venv/bin/python tools/planner/sim_fw.py --random 50 --seed 3  # 50 vị trí ngẫu nhiên
"""
import argparse
import ctypes as C
import glob
import math
import os
import subprocess
import sys

import numpy as np
from matplotlib.path import Path

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
from pipeline import OUT, Context  # noqa: E402
from sensors import Tof  # noqa: E402
from sim import score  # noqa: E402

BUILD = os.path.join(OUT, "fw")
LIB = os.path.join(BUILD, "libnav.so")
KEY_LAG_S = 0.15  # chỉnh xe: trễ giữa lúc ngắt tắt động cơ và lúc vòng lặp chính chuyển sang PAUSED
# Trễ lập đường trên STM32 (tất định): ms cố định nhánh né (làm mượt, spline), ms cố định quỹ đạo cứu, ms mỗi node A*
# đã mở. Hiệu chỉnh = 25 x thời gian đo trên PC (giả định cũ của --latency 25), khớp bình phương tối thiểu.
LAT_MODEL = (180.0, 10.0, 0.17)
# Sai số odometry hệ thống: firmware tin mm/xung = thật x ODO_SCALE (ví dụ khai báo chu vi 140 mm trong khi bánh thật
# 43 mm -> 135,1 mm: ODO_SCALE = 1,036). 1 = khớp (chỉ còn sai số ngẫu nhiên wheel_scale_sigma).
ODO_SCALE = 1.0
# Sai số tỉ lệ gyro hệ thống (GYRO_SCALE chưa hiệu chuẩn): góc gyro = thật x GYRO_ERR (thêm sai số ngẫu nhiên).
GYRO_ERR = 1.0
# Box tĩnh thật lệch so với map chuẩn: {id: (dx, dy)} mm (sân thật đặt box không đúng map).
BOX_SHIFT = {}
# Firmware nhận map đo được (như nút "Gửi map đo được" của web sau lượt quét): None = không (dùng map chuẩn);
# số = sai số đo vị trí box (mm, độ lệch chuẩn) -> mọi box được gửi = vị trí thật + nhiễu, rồi lập lại quỹ đạo chính.
FW_MAP_NOISE = None
FW_MAP_GAIN = 1.0  # trọng số biên mềm khi lập lại quỹ đạo (nav_map_replan)
FW_MAP_MIN_SHIFT = 15.0  # web chỉ gửi box đo lệch >= chừng này mm (box không lệch: giữ vị trí chuẩn, chính xác hơn số đo)
# Tốc độ bánh tối đa firmware dùng (app.c: wheel_vmax() từ mô hình động cơ đo trên xe: 0,9 x 0,896 m/s).
WHEEL_VMAX = 0.807


def build_lib():
    srcs = sorted(glob.glob(os.path.join(ROOT, "lib", "nav", "*.c"))) + [os.path.join(ROOT, "lib", "nav", "gen", "nav_data.c")]
    os.makedirs(BUILD, exist_ok=True)
    if os.path.exists(LIB) and all(os.path.getmtime(s) < os.path.getmtime(LIB) for s in
                                   srcs + glob.glob(os.path.join(ROOT, "lib", "nav", "**", "*.h"), recursive=True)):
        return
    cmd = ["cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-DNAV_HOST", "-I", os.path.join(ROOT, "lib", "nav"),
           "-shared", "-fPIC", "-o", LIB] + srcs
    subprocess.run(cmd, check=True)


class Sense(C.Structure):
    _fields_ = [("enc_l", C.c_int32), ("enc_r", C.c_int32), ("yaw", C.c_float), ("imu_ok", C.c_int)]


class Cmd(C.Structure):
    _fields_ = [("v_l", C.c_float), ("v_r", C.c_float), ("drive", C.c_int)]


class Status(C.Structure):
    _fields_ = [("state", C.c_int), ("mode", C.c_int), ("seg_kind", C.c_int), ("t", C.c_float),
                ("x", C.c_float), ("y", C.c_float), ("th", C.c_float), ("sigma_xy", C.c_float), ("v", C.c_float),
                ("idx", C.c_int), ("line", C.c_int), ("braking", C.c_int), ("in_recovery", C.c_int),
                ("n_recoveries", C.c_int), ("planning", C.c_int), ("box_valid", C.c_int), ("box_x", C.c_float),
                ("box_y", C.c_float), ("box_spread", C.c_float), ("t_finish", C.c_float),
                ("ekf_acc", C.c_uint32), ("ekf_rej", C.c_uint32), ("pause_line", C.c_int), ("reloc_ok", C.c_int),
                ("run_scan", C.c_int), ("vmax", C.c_float), ("vfast", C.c_float), ("odo_k", C.c_float),
                ("gyro_k", C.c_float),
                ("odo_k_sd", C.c_float), ("gyro_k_sd", C.c_float), ("route", C.c_int)]


class ScanFrame(C.Structure):
    _fields_ = [("t10", C.c_uint16), ("x", C.c_int16), ("y", C.c_int16), ("th", C.c_int16),
                ("r", C.c_int16 * 5), ("age2", C.c_uint8 * 5)]


class MapInfo(C.Structure):
    _fields_ = [("result", C.c_int), ("moved", C.c_int), ("custom", C.c_int), ("clear_box", C.c_float),
                ("clear_wall", C.c_float), ("clear_box_old", C.c_float), ("dev_max", C.c_float), ("t_est", C.c_float),
                ("backup", C.c_int)]


class Event(C.Structure):
    _fields_ = [("t_ms", C.c_uint32), ("code", C.c_uint8), ("a", C.c_float), ("b", C.c_float), ("c", C.c_float)]


STATE = ["READY", "RUN", "PAUSED", "FINISHED", "STUCK"]


def load():
    build_lib()
    lib = C.CDLL(LIB)
    lib.nav_init.argtypes = [C.c_float, C.c_float, C.c_float]
    lib.nav_tick.argtypes = [C.POINTER(Sense), C.POINTER(Cmd)]
    lib.nav_tof.argtypes = [C.c_int, C.c_float]
    lib.nav_key.argtypes = [C.c_int]
    lib.nav_stop_now.argtypes = []
    lib.nav_get_status.argtypes = [C.POINTER(Status)]
    lib.nav_pop_event.argtypes = [C.POINTER(Event)]
    lib.nav_pop_event.restype = C.c_int
    lib.nav_event_name.argtypes = [C.c_int]
    lib.nav_event_name.restype = C.c_char_p
    lib.nav_host_set_latency_scale.argtypes = [C.c_float]
    lib.nav_host_set_latency_model.argtypes = [C.c_float, C.c_float, C.c_float]
    lib.nav_set_profile.argtypes = [C.c_int, C.c_float, C.c_float]
    lib.nav_set_profile.restype = C.c_float
    lib.nav_scan_count.restype = C.c_int
    lib.nav_scan_get.argtypes = [C.c_int, C.POINTER(ScanFrame)]
    lib.nav_scan_get.restype = C.c_int
    lib.nav_default_vmax.restype = C.c_float
    lib.nav_default_vfast.restype = C.c_float
    lib.nav_map_set_box.argtypes = [C.c_int, C.c_float, C.c_float]
    lib.nav_map_set_box.restype = C.c_int
    lib.nav_map_replan.argtypes = [C.c_float, C.POINTER(MapInfo)]
    lib.nav_map_replan.restype = C.c_int
    lib.nav_map_reset.argtypes = []
    lib.nav_nominal_xy.argtypes = [C.c_int, C.POINTER(C.c_float), C.POINTER(C.c_float)]
    lib.nav_nominal_xy.restype = C.c_int
    lib.nav_backup_xy.argtypes = [C.c_int, C.POINTER(C.c_float), C.POINTER(C.c_float)]
    lib.nav_backup_xy.restype = C.c_int
    lib.nav_map_dirty.restype = C.c_int
    return lib


class LogWriter:
    """Ghi đúng các dòng firmware gửi lên web (tools/race_web/README.md), mỗi dòng có tiền tố "@<ms> " để web phát
    lại đúng nhịp (nút Mở log)."""

    def __init__(self, path, lib):
        self.f, self.lib = open(path, "w", encoding="utf-8"), lib
        self.sent, self.t_ns, self.t_sys, self.prev_state = 0, -1e9, -1e9, 0

    def line(self, t, s):
        self.f.write(f"@{int(round(t * 1000))} {s}\n")

    def tick(self, t, st, ev_list):
        for tm, name, a, b, c in ev_list:
            self.line(t, f"EV,{int(round(tm * 1000))},{name},{a:.1f},{b:.1f},{c:.1f}")
        run = st.state in (1, 2)
        period = (0.5 if st.run_scan else 0.1) if run else 0.5
        if t - self.t_ns >= period - 1e-9:
            self.t_ns = t
            bv = st.box_valid
            self.line(t, f"NS,{st.t:.2f},{st.state},{st.mode},{st.x:.0f},{st.y:.0f},{math.degrees(st.th):.1f},"
                         f"{st.v:.2f},{st.idx},{st.line},{st.sigma_xy:.1f},{st.braking},{st.in_recovery},"
                         f"{st.box_x if bv else 0:.0f},{st.box_y if bv else 0:.0f},{st.run_scan},0,{st.route}")
        if t - self.t_sys >= 1.0:
            self.t_sys = t
            self.line(t, f"SYS,350,180,0,0,0x00,18000,{st.odo_k:.4f},{st.gyro_k:.4f},{st.odo_k_sd:.4f},{st.gyro_k_sd:.4f}")
        n = self.lib.nav_scan_count()
        f = ScanFrame()
        while self.sent < n and self.lib.nav_scan_get(self.sent, C.byref(f)):
            self.line(t, f"SC,{self.sent},{f.t10 * 10},{f.x},{f.y},{f.th}," + ",".join(str(v) for v in f.r) + ","
                      + ",".join(str(a * 2) for a in f.age2))
            self.sent += 1
        if st.run_scan and self.prev_state == 1 and st.state != 1:
            self.line(t, f"SCN,{n}")
        self.prev_state = st.state

    def close(self):
        self.f.close()


class Result:
    pass


def run(ctx, lib, random_box=None, seed=0, noise=1.0, latency=None, tof_delay_ms=25, verbose=False,
        pause_at=None, pause_mode="free", pause_event=None, lat_model=LAT_MODEL, profile=None, log_path=None,
        fresh=True):
    """Một lượt chạy. pause_at = (t_pause, t_resume): giả lập chỉnh xe (bấm KEY lúc t_pause, đặt xe lại sau vạch
    thật vừa qua, bấm KEY lúc t_resume). pause_mode: "free" = vị trí ngang ngẫu nhiên, "table" = theo bảng.
    pause_event = (tên sự kiện, giữ s): bấm KEY ngay sau lần đầu firmware báo sự kiện đó (ví dụ DETOUR_FAIL, BOX_NEW:
    lúc tầng nền vừa lập đường), chạy tiếp sau "giữ" giây.
    Trễ lập đường: latency = None -> tất định lat_model = (ms nhánh né, ms quỹ đạo cứu, ms mỗi node A* mở); latency = k -> k * thời
    gian tính trên PC (không lặp lại được giữa các lần chạy)."""
    cfg, car, m = ctx.cfg, ctx.car, ctx.m
    sc, rc = cfg["sim"], cfg["robot"]
    rng = np.random.default_rng(seed)
    g = lambda s: rng.normal(0.0, s * noise) if s > 0 and noise > 0 else 0.0  # noqa: E731
    m_static = m.with_moved_boxes(BOX_SHIFT) if BOX_SHIFT else m  # box tĩnh thật trên sân
    static_xy = [(x, y) for _, x, y in m_static.boxes]
    true_boxes = static_xy + ([tuple(random_box)] if random_box is not None else [])
    m_true = m_static.with_extra_boxes([("R", *random_box)]) if random_box is not None else m_static
    tof = Tof(rc, m.box)
    poly = Path(m.polygon)

    r_nom, b_nom, cpr = rc["wheel_diameter_mm"] / 2, rc["track_mm"], rc["encoder_cpr_wheel"]
    rL = r_nom * (1 + g(sc["wheel_scale_sigma"]))
    rR = r_nom * (1 + g(sc["wheel_scale_sigma"]))
    gyro_bias = math.radians(g(sc["gyro_bias_dps"]))
    gyro_scale = GYRO_ERR * (1 + g(sc["gyro_scale_sigma"]))

    res_map = None
    if not fresh:  # lượt tiếp theo trên CÙNG xe (giữ hệ số EKF, map tự sửa): về READY, lập lại quỹ đạo nếu map đã sửa
        st0 = Status()
        lib.nav_get_status(C.byref(st0))
        if st0.state != 0:
            lib.nav_key(0)
        if lib.nav_map_dirty():
            res_map = MapInfo()
            lib.nav_map_replan(FW_MAP_GAIN, C.byref(res_map))
    else:
        lib.nav_init(2 * math.pi * r_nom / cpr * ODO_SCALE, b_nom, WHEEL_VMAX)
    if fresh and FW_MAP_NOISE is not None:  # map đo ở lượt quét (vị trí thật + sai số đo) -> lập lại quỹ đạo chính
        r_map = np.random.default_rng(seed + 5000)
        for (bid, bx, by), (_, nx, ny) in zip(m_static.boxes, m.boxes):
            mx, my = bx + r_map.normal(0, FW_MAP_NOISE), by + r_map.normal(0, FW_MAP_NOISE)
            if math.hypot(mx - nx, my - ny) >= FW_MAP_MIN_SHIFT:  # như web: chỉ gửi box lệch rõ so với map chuẩn
                lib.nav_map_set_box(int(bid), float(mx), float(my))
        res_map = MapInfo()
        lib.nav_map_replan(FW_MAP_GAIN, C.byref(res_map))
    if latency is None:
        lib.nav_host_set_latency_model(*lat_model)
    else:
        lib.nav_host_set_latency_scale(latency)
    prof = tuple(profile or (0, lib.nav_default_vmax()))
    if len(prof) == 2:  # (lượt, v_max): đoạn thoáng mặc định của firmware (lượt quét: không dùng)
        prof = prof + (lib.nav_default_vfast(),)
    t_est = lib.nav_set_profile(*prof)
    st = Status()
    lib.nav_get_status(C.byref(st))
    tx, ty, tth = st.x + g(sc["start_err_mm"]), st.y + g(sc["start_err_mm"]), st.th + math.radians(g(sc["start_err_deg"]))
    logw = LogWriter(log_path, lib) if log_path else None
    ev_logged = 0
    if logw:
        logw.line(0, f"INIT,tof=0x1F,imu=0x68,cal=1,noise=0.050,vmax={WHEEL_VMAX:.2f}")
        logw.line(0, f"CFG,{'scan' if st.run_scan else 'race'},{st.vmax if st.run_scan else 0.15:.2f},"
                     f"{st.vmax if not st.run_scan else lib.nav_default_vmax():.2f},0.75,{t_est:.2f},"
                     f"{st.vfast if not st.run_scan else lib.nav_default_vfast():.2f},{WHEEL_VMAX:.2f},"
                     f"{math.pi * rc['wheel_diameter_mm'] * ODO_SCALE:.2f},1.00000,1")
        if res_map is not None:  # như xe trả lời lệnh replan: MAP + quỹ đạo mới (TR)
            mi = res_map
            logw.line(0, f"MAP,{mi.result},{mi.moved},{mi.custom},{mi.clear_box:.1f},{mi.clear_wall:.1f},"
                         f"{mi.clear_box_old:.1f},{mi.dev_max:.1f},{mi.t_est:.2f},{mi.backup}")
            x, y, i = C.c_float(), C.c_float(), 0
            while lib.nav_nominal_xy(i, C.byref(x), C.byref(y)):
                logw.line(0, f"TR,{i},{x.value:.1f},{y.value:.1f}")
                i += 3
            logw.line(0, f"TRN,{i}")
            i = 0
            while lib.nav_backup_xy(i, C.byref(x), C.byref(y)):
                logw.line(0, f"TB,{i},{x.value:.1f},{y.value:.1f}")
                i += 3
            logw.line(0, f"TBN,{i}")
        logw.tick(0, st, [])
    if not fresh:  # encoder / yaw mô phỏng bắt đầu lại từ 0: một nhịp ở READY để firmware nhận mốc mới
        lib.nav_tick(C.byref(Sense(enc_l=0, enc_r=0, yaw=0.0, imu_ok=1)), C.byref(Cmd()))
    lib.nav_key(0)

    dt = sc["dt_phys_s"]
    tau = sc["motor_tau_s"]
    n_tof = max(1, round(1.0 / sc["tof_hz"] / dt))
    wl = wr = wl_c = wr_c = 0.0
    phiL = phiR = 0.0
    yaw = 0.0
    sense, cmd, ev = Sense(), Cmd(), Event()
    pending = []  # (t_deliver, i, mm)
    log = {k: [] for k in ("t", "x", "y", "th", "ex", "ey", "eth", "v", "mode", "state", "planning", "sig")}
    events, collided = [], set()
    wheel_out, wheel_out_events = [False, False], 0
    finished_t = None
    n_steps = int(sc["t_max_s"] / dt)
    still_cnt = 0
    resume_true, reloc_err = None, None
    for k in range(n_steps):
        t = k * dt
        # ---- vật lý ----
        wl += (wl_c - wl) * dt / tau
        wr += (wr_c - wr) * dt / tau
        dphiL, dphiR = wl * 1000 * dt / r_nom, wr * 1000 * dt / r_nom
        slip = sc["slip_sigma"] * math.sqrt(dt / 0.01)
        dL = dphiL * rL * (1 + g(slip))
        dR = dphiR * rR * (1 + g(slip))
        ds, dth = (dL + dR) / 2, (dR - dL) / b_nom
        tx += ds * math.cos(tth + dth / 2)
        ty += ds * math.sin(tth + dth / 2)
        tth = (tth + dth + math.pi) % (2 * math.pi) - math.pi
        phiL += dphiL
        phiR += dphiR
        yaw += ((dth / dt) * gyro_scale + gyro_bias + math.radians(g(sc["gyro_noise_dps"]))) * dt

        # ---- chỉnh xe giả lập: bấm KEY, nhấc xe, đặt sau vạch THẬT vừa qua (vị trí ngang ngẫu nhiên), bấm KEY ----
        if pause_at is not None:
            # trên xe: ngắt tắt động cơ ngay (nav_stop_now), vòng lặp chính gọi nav_key khi rảnh (có thể đang bận
            # lập đường) -> giả lập trễ KEY_LAG_S giữa hai bước
            if abs(t - pause_at[0]) < dt / 2:
                lib.nav_stop_now()
            if abs(t - (pause_at[0] + KEY_LAG_S)) < dt / 2:
                lib.nav_key(0)
            if abs(t - (pause_at[1] - 0.8)) < dt / 2:
                k_true = _true_last_line(ctx, log)
                tx, ty, tth = _place_after_line(ctx, k_true, rng, m_true, random_lateral=pause_mode.startswith("free"))
                wl = wr = wl_c = wr_c = 0.0
                events.append((t, f"(người đặt xe sau vạch thật {k_true})", tx, ty, 0))
                if verbose:
                    print(f"  {t:6.2f}s (người đặt xe sau vạch THẬT {k_true} tại x={tx:.0f}, y={ty:.0f})")
            if abs(t - pause_at[1]) < dt / 2:
                lib.nav_key(1 if pause_mode.endswith("long") else 0)  # "...long": giữ KEY = cách cũ
                resume_true = (tx, ty, tth)
            if resume_true is not None and abs(t - (pause_at[1] + 0.05)) < dt / 2:
                lib.nav_get_status(C.byref(st))
                reloc_err = math.hypot(st.x - resume_true[0], st.y - resume_true[1])
                events.append((t, f"(sai số vị trí sau khi chạy tiếp: {reloc_err:.0f} mm)", 0, 0, 0))
                if verbose:
                    print(f"  {t:6.2f}s (xe tự định vị: lệch {reloc_err:.0f} mm so với chỗ đặt thật)")

        # ---- ToF (30 Hz, trễ tof_delay_ms) ----
        if k % n_tof == 0:
            for i in range(5):
                r = tof.true_range((tx, ty, tth), i, true_boxes)
                if r is not None:
                    r = r + g(sc["tof_sigma_rel"] * r + sc["tof_sigma_mm"])
                    if noise > 0 and rng.random() < sc["tof_outlier_p"] * noise:
                        r = rng.uniform(30, tof.max_r)
                pending.append((t + tof_delay_ms / 1000.0, i, -1.0 if r is None else float(r)))
        while pending and pending[0][0] <= t:
            _, i, r = pending.pop(0)
            lib.nav_tof(i, r)

        # ---- firmware ----
        sense.enc_l = int(math.floor(phiL * cpr / (2 * math.pi)))
        sense.enc_r = int(math.floor(phiR * cpr / (2 * math.pi)))
        sense.yaw = yaw
        sense.imu_ok = 1
        cmd = Cmd(drive=7, v_l=float('nan'), v_r=float('nan'))  # rác như biến cục bộ trên xe: nav phải ghi đủ
        lib.nav_tick(C.byref(sense), C.byref(cmd))
        lib.nav_background()
        if cmd.drive:
            wl_c, wr_c = cmd.v_l / 1000.0, cmd.v_r / 1000.0
        else:
            wl_c = wr_c = 0.0
        while lib.nav_pop_event(C.byref(ev)):
            name = lib.nav_event_name(ev.code).decode()
            events.append((ev.t_ms / 1000.0, name, ev.a, ev.b, ev.c))
            if verbose:
                print(f"  {ev.t_ms / 1000:6.2f}s {name:<14} {ev.a:8.1f} {ev.b:8.1f} {ev.c:8.1f}")
            if pause_event is not None and pause_at is None and name == pause_event[0]:
                pause_at = (t + dt, t + dt + pause_event[1])  # KEY ở nhịp kế tiếp: cờ tầng nền vừa đặt chưa được xử lý
                if verbose:
                    print(f"  {t:6.2f}s (bấm KEY ngay sau {name})")

        # ---- đo đạc thật (200 Hz) ----
        if k % 5 == 0:
            lib.nav_get_status(C.byref(st))
            if logw:
                fw_ev = [e for e in events[ev_logged:] if not e[1].startswith(("!", "("))]
                ev_logged = len(events)
                logw.tick(t, st, fw_ev)
            pose = np.array([[tx, ty, tth]])
            db, dw = car.clearance(m_true, pose)
            for key, val in (("t", t), ("x", tx), ("y", ty), ("th", tth), ("ex", st.x), ("ey", st.y),
                             ("eth", st.th), ("v", st.v), ("mode", st.mode), ("state", st.state),
                             ("planning", st.planning), ("sig", st.sigma_xy)):
                log[key].append(val)
            if db[0] < 0:
                for bid, bx, by in m_true.boxes:
                    if car.clearance_to(pose, [(bid, bx, by)], m.box)[0] < 0 and bid not in collided:
                        collided.add(bid)
                        events.append((t, f"!! VA CHẠM box #{bid}", 0, 0, 0))
            for wi, wc in enumerate(car.wheels):
                wx, wy = car.world(pose, wc)
                out = not poly.contains_points(np.column_stack([wx[0], wy[0]])).any()
                if out and not wheel_out[wi]:
                    wheel_out_events += 1
                    events.append((t, "!! BÁNH RA NGOÀI", wi, 0, 0))
                wheel_out[wi] = out
            if finished_t is None:
                fl = m.finish_line
                wx, wy = car.world(pose, car.corners)
                cs = np.column_stack([wx[0], wy[0]])
                if np.all(cs[:, 1] < fl["y"]) and np.all((cs[:, 0] > fl["x_min"]) & (cs[:, 0] < fl["x_max"])):
                    finished_t = t
            still = abs(wl) < 0.005 and abs(wr) < 0.005
            still_cnt = still_cnt + 1 if still else 0
            if st.state in (3, 4) and still_cnt > 20:
                break

    if logw:
        lib.nav_get_status(C.byref(st))
        logw.t_ns = -1e9
        logw.tick(t, st, [e for e in events[ev_logged:] if not e[1].startswith(("!", "("))])
        logw.close()
    res = Result()
    res.log = {k: np.array(v) for k, v in log.items()}
    res.events = events
    res.collided = collided
    res.wheel_out_events = wheel_out_events
    res.finished_t = finished_t
    res.random_box = random_box
    res.state = STATE[st.state]
    res.reloc_err = reloc_err
    res.map = res_map
    res.box_est = (st.box_x, st.box_y) if st.box_valid else None
    res.score = score(ctx, res)
    L = res.log
    run_mask = L["state"] == 1 if len(L["x"]) else None  # chỉ tính lúc đang chạy (bỏ lúc nhấc xe)
    res.e_est = (float(np.max(np.hypot(L["x"] - L["ex"], L["y"] - L["ey"])[run_mask]))
                 if len(L["x"]) and run_mask.any() else float("nan"))
    return res


def _true_last_line(ctx, log):
    """Vạch chia phần cuối cùng mà CẢ xe thật đã qua (theo luật), tính từ quỹ đạo thật đã ghi."""
    from partitions import build_lines, car_corners
    lines = build_lines(ctx.m)
    k = 0
    for x, y, th in zip(log["x"], log["y"], log["th"]):
        while k < len(lines):
            cs = car_corners(ctx.car, (x, y, th))
            if np.all((cs - lines[k].a) @ lines[k].n > 0):
                k += 1
            else:
                break
    return k


def _place_after_line(ctx, k, rng, m_true, random_lateral=True):
    """Đặt xe sát sau vạch k: thân song song làn, vị trí ngang ngẫu nhiên (không chạm box), sai số tay 5 mm / 2°."""
    from partitions import build_lines
    if k == 0:
        a, b, n = np.array([0.0, 0.0]), np.array([600.0, 0.0]), np.array([0.0, 1.0])
    else:
        ln = build_lines(ctx.m)[k - 1]
        a, b, n = ln.a, ln.b, ln.n
    L = np.linalg.norm(b - a)
    u = (b - a) / L
    th = math.atan2(n[1], n[0])
    if not random_lateral:
        p = _resume_pose(k)
        return p[0] + rng.normal(0, 5), p[1] + rng.normal(0, 5), p[2] + math.radians(rng.normal(0, 2))
    for _ in range(200):
        al = rng.uniform(ctx.car.hw, L - ctx.car.hw)
        c = a + al * u + (2 + ctx.car.rear) * n + rng.normal(0, 5, 2)
        pose = np.array([[c[0], c[1], th + math.radians(rng.normal(0, 2))]])
        db, dw = ctx.car.clearance(m_true, pose)
        if db[0] > 10 and dw[0] > 0:
            return tuple(pose[0])
    p = _resume_pose(k)
    return p


_LINES = None


def _resume_pose(k):
    """Pose đặt lại xe sau vạch k (đọc từ lib/nav/gen/nav_data.c để khớp đúng firmware)."""
    global _LINES
    if _LINES is None:
        import re
        txt = open(os.path.join(ROOT, "lib", "nav", "gen", "nav_data.c"), encoding="utf-8").read()
        blk = txt[txt.index("NAV_LINES[NAV_LINE_N]"):]
        blk = blk[:blk.index("};")]
        _LINES = [tuple(float(v) for v in re.findall(r"-?\d+\.?\d*", ln.split("/*")[0])[8:11])
                  for ln in blk.splitlines()[1:] if ln.strip().startswith("{")]
        nom = txt[txt.index("NAV_NOMINAL[NAV_NOM_N]"):]
        first = re.findall(r"-?\d+\.?\d*", nom.splitlines()[1])
        _LINES.insert(0, (float(first[1]), float(first[2]), float(first[3])))
    return _LINES[k]


def summary(res):
    s = res.score
    est = res.box_est
    err = (math.hypot(est[0] - res.random_box[0], est[1] - res.random_box[1])
           if est is not None and res.random_box is not None else None)
    return (f"{res.state:<8} về đích={'%.2fs' % res.finished_t if res.finished_t else '—':>7} "
            f"điểm={s['total']:6.1f} va chạm={len(res.collided)} ra vạch={res.wheel_out_events} "
            f"sai số định vị max={res.e_est:5.1f}mm" + (f" sai số tâm box={err:5.1f}mm" if err is not None else ""))


def plot(ctx, res, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    m = ctx.m
    fig, ax = plt.subplots(figsize=(10, 8.5))
    ax.set_aspect("equal")
    ax.add_patch(Polygon(m.polygon, closed=True, fc="#f3f3ee", ec="black", lw=2))
    for _, x, y in m.boxes:
        ax.add_patch(Rectangle((x - 50, y - 50), 100, 100, fc="#ccc", ec="#444"))
    if res.random_box is not None:
        x, y = res.random_box
        ax.add_patch(Rectangle((x - 50, y - 50), 100, 100, fc="#ffd27a", ec="#a60"))
    if res.box_est is not None:
        x, y = res.box_est
        ax.add_patch(Rectangle((x - 50, y - 50), 100, 100, fc="none", ec="red", ls="--"))
    L = res.log
    ax.plot(L["x"], L["y"], "b-", lw=1.2, label="xe thật")
    ax.plot(L["ex"], L["ey"], "r:", lw=1, label="EKF ước lượng")
    ax.set_xlim(-50, 1850)
    ax.set_ylim(-320, 1240)
    ax.legend(loc="upper right")
    ax.set_title(summary(res), fontsize=8)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description="Mô phỏng firmware C (lib/nav)")
    p.add_argument("--box", nargs=2, type=float)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--noise", type=float, default=1.0)
    p.add_argument("--latency", type=float, default=None,
                   help="trễ lập đường = k * thời gian PC (không lặp lại được); mặc định: mô hình tất định LAT_MODEL")
    p.add_argument("--lat-model", nargs=3, type=float, default=LAT_MODEL,
                   metavar=("MS_DETOUR", "MS_RECOVERY", "MS_PER_NODE"),
                   help="mô hình trễ tất định: ms cố định (nhánh né / quỹ đạo cứu) + ms mỗi node A* mở "
                        "(mặc định %(default)s)")
    p.add_argument("--pause-event", nargs=2, metavar=("EVENT", "HOLD_S"),
                   help="bấm KEY ngay sau sự kiện EVENT (ví dụ DETOUR_FAIL), chạy tiếp sau HOLD_S giây")
    p.add_argument("--vmax", type=float, help="lượt thi với v_max này (m/s), như lệnh 'race v' của web")
    p.add_argument("--vfast", type=float, help="lượt thi: v ở đoạn thoáng (m/s, mặc định của firmware 0,8)")
    p.add_argument("--scan", type=float, metavar="V", help="lượt quét map ở tốc độ V (m/s), như lệnh 'scan v'")
    p.add_argument("--log", help="ghi các dòng xe gửi lên web vào file (thử tools/race_web bằng nút Mở log)")
    p.add_argument("--sweep", type=float, default=0, help="quét tâm box trên lưới (mm)")
    p.add_argument("--random", type=int, default=0)
    p.add_argument("--mc", type=int, default=0, help="Monte-Carlo: số seed cho mỗi vị trí")
    p.add_argument("--plot", action="store_true")
    p.add_argument("--pause", nargs=2, type=float, metavar=("T_PAUSE", "T_RESUME"), help="giả lập chỉnh xe")
    p.add_argument("--pause-table", action="store_true", help="khi chỉnh xe: đặt đúng vị trí trong bảng (mặc định: ngẫu nhiên)")
    p.add_argument("--odo-scale", type=float, default=1.0,
                   help="sai số odometry hệ thống: firmware tin mm/xung = thật x K (chu vi khai báo / thật)")
    p.add_argument("--gyro-err", type=float, default=1.0, help="sai số tỉ lệ gyro hệ thống: góc gyro = thật x K")
    p.add_argument("-v", "--verbose", action="store_true")
    a = p.parse_args()
    global ODO_SCALE, GYRO_ERR
    ODO_SCALE, GYRO_ERR = a.odo_scale, a.gyro_err
    ctx = Context()
    lib = load()
    os.makedirs(os.path.join(OUT, "sim"), exist_ok=True)
    prof = (1, a.scan, a.scan) if a.scan else None
    if not a.scan and (a.vmax or a.vfast):
        prof = (0, a.vmax or lib.nav_default_vmax()) + ((a.vfast,) if a.vfast else ())

    if a.sweep or a.random:
        if a.sweep:
            xs = np.arange(1200 + 50, 1800 - 49, a.sweep)
            ys = np.arange(50, 1200 - 49, a.sweep)
            cands = [(x, y) for y in ys for x in xs]
        else:
            r2 = np.random.default_rng(a.seed + 1000)
            cands = [(r2.uniform(1250, 1750), r2.uniform(50, 1150)) for _ in range(a.random * 4)]
        cands = [c for c in cands if ctx.m.box_fits(*c)][: a.random or None]
        rows = []
        for n, c in enumerate(cands):
            for sd in range(max(1, a.mc)):
                res = run(ctx, lib, c, seed=a.seed + sd, noise=a.noise, latency=a.latency,
                          lat_model=tuple(a.lat_model), pause_at=tuple(a.pause) if a.pause else None, profile=prof,
                          pause_mode="table" if a.pause_table else "free",
                          pause_event=(a.pause_event[0], float(a.pause_event[1])) if a.pause_event else None)
                ok = res.finished_t is not None and not res.collided and not res.wheel_out_events
                rows.append((c, res, ok))
                print(f"[{n + 1:3}/{len(cands)}] box ({c[0]:6.0f},{c[1]:6.0f}) seed {a.seed + sd}: {summary(res)}"
                      + ("" if ok else "   <-- LỖI"))
                if a.plot and not ok:
                    plot(ctx, res, os.path.join(OUT, "sim", f"fw_fail_{int(c[0])}_{int(c[1])}_{a.seed + sd}.png"))
        n_ok = sum(r[2] for r in rows)
        fin = [r[1].finished_t for r in rows if r[1].finished_t]
        print(f"\nTổng {len(rows)} lượt: sạch {n_ok} ({100 * n_ok / len(rows):.0f}%), "
              f"về đích {len(fin)}, va chạm {sum(len(r[1].collided) > 0 for r in rows)}, "
              f"ra vạch {sum(r[1].wheel_out_events > 0 for r in rows)}, "
              f"thời gian TB {np.mean(fin) if fin else float('nan'):.2f}s, "
              f"điểm TB {np.mean([r[1].score['total'] for r in rows]):.1f}")
        return 0

    res = run(ctx, lib, tuple(a.box) if a.box else None, seed=a.seed, noise=a.noise, latency=a.latency,
              verbose=True, pause_at=tuple(a.pause) if a.pause else None,
              pause_mode="table" if a.pause_table else "free", lat_model=tuple(a.lat_model), profile=prof,
              log_path=a.log,
              pause_event=(a.pause_event[0], float(a.pause_event[1])) if a.pause_event else None)
    print(summary(res))
    print("  " + "; ".join(res.score["detail"]))
    if a.plot:
        path = os.path.join(OUT, "sim", "fw_run.png")
        plot(ctx, res, path)
        print("Ảnh:", os.path.relpath(path, ROOT))
    return 0


if __name__ == "__main__":
    sys.exit(main())
