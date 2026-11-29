#include "nav.h"

#include <math.h>
#include <string.h>

#include "course.h"
#include "detector.h"
#include "ekf.h"
#include "gen/nav_data.h"
#include "gen/nav_params.h"
#include "mapfix.h"
#include "nav_port.h"
#include "planner.h"
#include "reloc.h"
#include "scanlog.h"
#include "tracker.h"

#ifdef NAV_HOST
#include <time.h>
int nav_host_backup = 1; /* mô phỏng: 0 = tắt quỹ đạo phụ, nhận box từ xa, tăng tốc (để so với bản trước) */
int nav_host_blind = 0;  /* mô phỏng: 1 = tắt nhận box (bộ phát hiện chính + từ xa): xe chỉ biết box khi phanh khẩn cấp */
int nav_host_prox = 1;   /* mô phỏng: 0 = tắt giảm tốc theo khoảng cách tới vật lạ (để so) */
#define BACKUP_ON nav_host_backup
#define BLIND     nav_host_blind
#define PROX_ON   nav_host_prox
#else
#define BACKUP_ON 1
#define BLIND     0
#define PROX_ON   1
#endif

#define CTRL_DIV         5       /* bám quỹ đạo 200 Hz (nav_tick chạy 1 kHz) */
#define DT_TICK          0.001f
#define DT_CTRL          (DT_TICK * CTRL_DIV)
#define TOF_LATENCY_S    0.025f  /* số đo ToF trễ trung bình ~25 ms (nửa khung đo 33 ms + chờ đọc) */
#define TOF_PER_TICK     1       /* mỗi ms xử lý tối đa 1 số đo (EKF + raycast), giữ ngắt ngắn; ToF chỉ ~150 số đo/s */
#define DET_EXPECT_GAP   50.0f   /* ngắn hơn khoảng cách mong đợi chừng này mm thì là vật lạ */
#define DET_CONE_WIDEN   DEG2RAD(5.0f) /* nón kiểm tra vật lạ rộng hơn nón thật (bù sai số hướng) */
#define FRONT_DROPOUT_MM 45.0f   /* M0 vừa đo gần hơn chừng này mà báo ngoài tầm: coi là vật quá gần, không phải trống */
/* Giảm tốc dần theo khoảng cách tới vật lạ (không phải box tĩnh theo map) mà M0 / L45 / R45 thấy: v cho phép =
 * sqrt(V_CREEP² + 2 a (d - ngưỡng phanh - quãng phản ứng)), tức xe tới mép vùng phanh khẩn cấp với tốc độ bò, phanh
 * ở đó gần như dừng tại chỗ. */
#define PROX_RANGE_MM    350.0f  /* xét vật lạ trong tầm này */
#define PROX_A           1.5f    /* m/s² (bánh được giảm tốc tối đa 2,5 m/s²) */
#define PROX_V_CREEP     0.10f   /* m/s: tốc độ khi tới mép vùng phanh */
#define PROX_REACT_S     0.05f   /* trễ số đo + chu kỳ đo: quãng đi thêm trước khi số đo mới phản ánh */
#define SIDE_STATIC_GAP  20.0f   /* L45 / R45: số đo không ngắn hơn khoảng cách tới box tĩnh theo map quá chừng này = box
                                  * tĩnh (quỹ đạo vốn đi cách box tĩnh 3-5 cm), không phanh */
#define PLAN_V_CAP       0.30f   /* m/s: giảm tốc trong lúc đang lập nhánh né */
#define PLAN_MARGIN_MM   80.0f   /* quãng xe đi thêm trong lúc lập nhánh né (~0,25 s ở PLAN_V_CAP) */
#define STILL_MMS        5.0f    /* hai bánh chậm hơn mức này = đứng yên */
#define GIVE_UP_S        3.0f
#define REJOIN_MM        300.0f  /* đi được chừng này trên đoạn tiến cuối thì coi như đã về lại quỹ đạo */
#define RESUME_SIGMA_XY  10.0f  /* độ bất định vị trí sau khi đặt lại xe (tự định vị sai số ~10 mm) */
#define RESUME_SIGMA_XY_TABLE 40.0f /* chạy tiếp từ vị trí trong bảng (người đặt xe lệch dọc vạch) */
#define COAST_STILL_MS   100     /* sau lệnh dừng: đứng yên chừng này thì thôi tính odometry */
#define COAST_MAX_MS     1500
#define RESUME_SIGMA_TH  DEG2RAD(3.0f)
#define DETOUR_RETRY_MAX 3
#define SPIN_DONE_TH     DEG2RAD(2.0f)
#define RELOC_PERIOD_MS  300     /* khi đang dừng: tự định vị lại mỗi chừng này */
#define RELOC_FRESH_MS   600     /* số đo ToF cũ hơn chừng này thì bỏ qua cảm biến đó */
#define V_FAST_DEFAULT   0.80f   /* m/s: đoạn thoáng của lượt thi (traj_speed_t), không quá tốc độ bánh tối đa */
#define FAST_M0_MARGIN   200.0f  /* mm: chạy vượt v_max chỉ khi M0 thấy trống đủ quãng phanh + chừng này */
#define MAPFIX_PERIOD_MS 150     /* tầng nền: thử khớp lại vị trí box tĩnh lệch (mapfix.h) mỗi chừng này */
#define MAPFIX_RES_MAX   100.0f  /* mm: số đo lệch map nhiều hơn = vật khác (box ngẫu nhiên / nhiễu), không dùng */
#define STATIC_TRIG      20.0f   /* mm: quỹ đạo phía trước đi sát box tĩnh (đã sửa) hơn chừng này thì lập nhánh né */
/* Nhận box ngẫu nhiên từ xa (trước khi bộ phát hiện chính đủ số đo < NAV_DET_MAX_RANGE): số đo ToF tới HINT_RANGE_MM
 * mà map box tĩnh không giải thích được (ngắn hơn hẳn trục cảm biến, không box tĩnh nào trong nón ở đúng khoảng cách
 * đó) và trỏ vào chỗ đặt được box ngẫu nhiên. HINT_MIN số đo gần nhau (nhìn từ các chỗ khác nhau) là đủ để quyết
 * định tuyến (chính / phụ) ngay. */
#define HINT_RANGE_MM    1000.0f
#define HINT_N           16
#define HINT_WIN_S       0.6f    /* s: số đo cũ hơn chừng này không tính */
#define HINT_VOTE_MM     60.0f   /* tâm ứng viên của hai số đo cách nhau ít hơn chừng này = cùng một box */
#define HINT_ARC_PTS     15      /* số điểm trên cung đo (nón mở rộng, mỗi HINT_ARC_STEP) */
#define HINT_ARC_MAX     (3 * HINT_ARC_PTS) /* tâm ứng viên: mỗi điểm chạm 3 cách (góc / mặt đứng / mặt ngang box) */
#define HINT_MIN         3
#define HINT_MOVE_MM     40.0f   /* tâm ước lượng dời hơn chừng này thì xét lại tuyến */
#define HINT_VOTE_S      0.03f
#define HINT_INFLATE     50.0f   /* mm mỗi phía: ước lượng từ xa thô hơn bộ phát hiện chính (đường nối, quỹ đạo phụ) */
#define HINT_INFLATE_MIN 25.0f   /* mm: lần thử nối thứ hai (box đã gần) trước khi dừng lập quỹ đạo cứu */
#define HINT_BLOCK_INFLATE 20.0f /* mm: khi xét box từ xa có chắn quỹ đạo chính không (đổi tuyến nhầm tốn ~1 s; box
                                  * chắn thật mà bỏ sót thì bộ phát hiện chính vẫn đổi tuyến khi tới gần) */
#define HINT_ARC_STEP    DEG2RAD(2.5f)
#define HINT_CONE_MARGIN DEG2RAD(1.5f) /* nón thật của cảm biến + sai số hướng EKF (không nới 5° như bộ phát hiện chính:
                                        * trong hành lang / sát box 14 nón nới luôn chạm mép box tĩnh -> mất số đo xa) */
#define HINT_EXP_RAYS    9       /* tia dò box tĩnh trong nón để tính khoảng cách mong đợi */
#define HINT_GAP_MM      40.0f   /* ngắn hơn khoảng cách mong đợi ít nhất chừng này (và 3 sigma nhiễu ToF + 10) mới là vật lạ */
#define HINT_POS_M_MIN   10.0f   /* mm: phóng to box tĩnh khi tính khoảng cách mong đợi = 2 sigma vị trí EKF, kẹp */
#define HINT_POS_M_MAX   30.0f
#define HINT_RT_MARGIN   150.0f  /* ngắt: chỉ chuyển số đo có điểm chạm gần ô 4/5 chừng này */
#define ROUTE_PREFIX_MARGIN 5    /* điểm: chuyển tuyến bằng ghép sẵn chỉ khi xe còn trước điểm tách chừng này */
#define BOOST_PERIOD_MS  100     /* tầng nền: xét chạy nhanh (box đã biết, đường còn lại thoáng) mỗi chừng này */
#define BOOST_SIGMA_MAX  20.0f   /* mm: chỉ chạy nhanh khi EKF chắc vị trí (sau khi đặt lại xe sai có thể lệch nhiều) */
/* Phanh khẩn cấp kéo dài (vật cản ngay trước mũi xe): lùi theo đúng đường xe vừa đi rồi vòng qua vật cản vào quỹ đạo
 * phụ (hoặc về quỹ đạo đang đi nếu quỹ đạo phụ không dùng được). Ngắt ghi lại đường đã đi. */
#define HIST_N           24      /* điểm đường đã đi (cách nhau HIST_STEP_MM, cũ nhất bị bỏ) */
#define HIST_STEP_MM     30.0f
#define HIST_GAP_MM      80.0f   /* vị trí nhảy xa hơn chừng này so với điểm mới nhất: đường cũ không còn nối với xe */
#define HIST_TURN_MAX    DEG2RAD(40.0f) /* đổi hướng gắt hơn giữa hai đoạn liên tiếp (sau khi xoay tại chỗ): bỏ đường cũ */
#define BRK_REV_MM       200.0f  /* lùi theo đường đã đi chừng này trước khi lập đường vòng qua vật cản */
#define BRK_MATCH_MM     40.0f   /* điểm chạm M0 cách mặt box bộ phát hiện đã thấy ít hơn chừng này: cùng box đó */
#define BRK_STATIC_MM    25.0f   /* điểm chạm M0 sát box tĩnh (theo map) hơn chừng này: vật cản là box tĩnh */
#define BRK_INFLATE      50.0f   /* box suy từ điểm chạm M0: không biết box lệch sang bên nào của điểm chạm */
#define BRK_INFLATE_MIN  20.0f   /* lần thử thứ hai (lối đi hẹp) */
#define BRK_BAK_NEAR_MM  600.0f  /* chỉ vào quỹ đạo phụ khi xe cách nó không quá chừng này */
#define BRK_BUDGET       (2 * AS_NODES) /* tổng node A* cho các lần thử lùi theo đường đã đi (xe đang đứng chờ) */

/* ============================ hàng đợi một chiều (một bên ghi, một bên đọc) ============================ */
#define TOFQ_N 32
#define DETQ_N 64
#define EVQ_N  32
#define MAPQ_N 32
typedef struct {
  uint8_t i;
  float mm;
} tofq_t;
typedef struct {
  float sx, sy, sa, r, t;
  int odd; /* ngắn hơn hẳn map (cho bộ phát hiện chính); 0 = chỉ để nhận box từ xa */
} detq_t;

static tofq_t tofq[TOFQ_N];
static volatile uint32_t tofq_w, tofq_r; /* vòng lặp chính -> ngắt */
static detq_t detq[DETQ_N];
static volatile uint32_t detq_w, detq_r; /* ngắt -> vòng lặp nền */
static nav_event_t evq[EVQ_N];
static volatile uint32_t evq_w, evq_r;   /* cả hai -> vòng lặp chính (ghi trong vùng găng) */
typedef struct {
  float sx, sy, sa, r;
  int16_t box, odd; /* odd: ngắn hơn hẳn map (vật lạ có thể là box ngẫu nhiên) */
} mapq_t;
static mapq_t mapq[MAPQ_N];
static volatile uint32_t mapq_w, mapq_r; /* ngắt -> vòng lặp nền: số đo trúng box tĩnh (phát hiện box lệch) */
static uint32_t mapfix_last;
static int map_dirty; /* map được sửa trong lúc chạy mà quỹ đạo chính chưa lập lại theo nó */
static nav_map_info_t map_info = {.result = -1}; /* kết quả lập lại quỹ đạo chính gần nhất */
static int bak_ok = 1; /* quỹ đạo phụ dùng được với map đang dùng */
static float rt_x0, rt_y0, rt_x1, rt_y1; /* khung bao các ô có thể đặt box ngẫu nhiên */

/* ============================ trạng thái ============================ */
enum { PK_NOMINAL = 0, PK_DETOUR, PK_RECOVERY };
enum { REQ_NONE = 0, REQ_RECOVERY, REQ_RESUME };
enum { PEND_NONE = 0, PEND_DETOUR, PEND_RECOVERY, PEND_RESUME };
enum { PR_NONE = 0, PR_BACKUP_PREFIX, PR_BACKUP_ASTAR, PR_BACKUP_RCV, PR_FAST }; /* chuyển tuyến / tăng tốc */ /* kết quả kiểu nhánh né mà là chuyển tuyến / tăng tốc */

static plan_t plans[2];
static int plan_kind[2];
static volatile int act; /* plan đang chạy; chỉ đổi khi ngắt nhận kết quả, hoặc khi bấm KEY */
static volatile int route; /* NAV_ROUTE_MAIN / NAV_ROUTE_BACKUP: tuyến đang theo (đổi khi ngắt nhận kết quả) */
static int plan_fast[2];   /* plan đã có profile chạy nhanh (quỹ đạo phụ / sau khi qua box) */

static float mm_per_count = 0.1f, track_mm = 68.0f, wheel_vmax = 0.85f;
/* lượt đang chọn (nav_set_profile): quét map hay thi, v_max, v_fast; thời gian ước tính của quỹ đạo chính */
static int run_scan;
static float prof_vmax = NAV_V_MAX, prof_vfast = NAV_V_MAX, prof_t_est = NAV_NOM_TIME_S;
#define SCAN_PERIOD_MIN_MS 100 /* khung quét 10 Hz (vừa băng thông BLE); lượt dài thì thưa ra để đủ NAV_SCAN_MAX khung */
static ekf_t ekf;
static int32_t enc_prev[2];
static float yaw_prev, vl_est, vr_est; /* mm/s đã lọc (theo encoder, chưa nhân hệ số odometry) */
static float w_est;                    /* rad/s đã lọc (theo gyro, chưa nhân hệ số gyro) */
static int have_prev;
static uint32_t now_ms, tick_div;
static nav_cmd_t cmd_last; /* lệnh bánh tính ở nhịp 200 Hz, giữ nguyên cho các nhịp 1 kHz ở giữa */

/* phần của ngắt */
static struct {
  nav_state_t state;
  nav_mode_t mode;
  int seg, idx;
  float v_cmd, t, t_finish, halt_until, stop_since, last_front, stop_thr;
  int in_recovery, attempts, n_recoveries, have_rec_base;
  int stopped_front, front_close;
  float side_last[2]; /* L45, R45: số đo gần nhất KHÔNG phải box tĩnh (box tĩnh / xa = NAV_TOF_MAX_MM) */
  float prox[3];      /* L45, M0, R45: khoảng cách tới vật lạ (không phải box tĩnh) gần nhất, NAV_TOF_MAX_MM = không có */
  int side_close[2];  /* số lần liên tiếp L45 / R45 đo vật lạ gần hơn ngưỡng phanh */
  int clear_n[3];     /* L45, M0, R45: số lần đo liên tiếp thấy trống (xa hơn ngưỡng + 40 mm, hoặc box tĩnh với L45/R45):
                       * nhả phanh cần 2 lần như lúc phanh (một số đo nhiễu đột biến không làm xe nhả phanh rồi nhích vào vật) */
  uint32_t ekf_acc, ekf_rej;
  float hist[HIST_N][2]; /* đường xe vừa đi (cũ -> mới) */
  int hist_n;
  int brk;                 /* lần dừng lập quỹ đạo cứu đang chờ là do phanh khẩn cấp */
  float brk_x, brk_y, brk_a; /* điểm chạm M0 lúc đó, hướng tia */
} c;

/* cờ trao đổi giữa hai tầng */
static volatile int stop_req; /* nav_stop_now(): động cơ tắt và điều khiển đứng yên tới khi nav_key() xử lý */
static volatile int coasting; /* sau lệnh dừng xe còn trôi: vẫn tính odometry + đếm vạch tới khi đứng yên */
static uint32_t coast_ms, coast_still_ms;
static volatile int need_recovery, rerecover, planning_detour, detour_retry, route_retry;
static volatile int req_kind;
static nav_pose_t req_pose;
static int req_brake;            /* yêu cầu quỹ đạo cứu sau phanh khẩn cấp (điểm chạm M0 req_bx, req_by, tia req_ba) */
static float req_bx, req_by, req_ba;
static volatile int pend_kind;
static int pend_ok, pend_plan, pend_split, pend_offset, pend_idx, pend_exp, pend_created, pend_route;
static uint32_t pend_ready_ms;

/* tự định vị khi đang dừng (ngắt ghi số đo, nền tính) */
static float rl_r[NAV_TOF_N];
static uint32_t rl_t[NAV_TOF_N], rl_last;
static reloc_t rl_res;

/* phần của vòng lặp nền */
static int planned_valid, retries;
static float planned_x, planned_y;
/* box ngẫu nhiên thấy từ xa (trước bộ phát hiện chính) */
typedef struct {
  float sx, sy, sa, r, t; /* số đo (cung ở khoảng cách r trong nón) */
} hint_t;
static hint_t hints[HINT_N];
static int hint_n, hint_valid, hint_nc;
static float hint_x, hint_y;
static float hint_c[HINT_ARC_MAX][2]; /* các vị trí box có thể (nhìn từ một hướng: dọc cung đo, không phân biệt được) */
static int route_fail_valid; /* lần chuyển tuyến hỏng gần nhất (không thử lại với cùng vị trí box) */
static float route_fail_x, route_fail_y;
static uint32_t boost_last;
#ifdef NAV_HOST
static float host_latency_scale, host_ms_detour, host_ms_recovery, host_ms_per_exp;
void nav_host_set_latency_scale(float k) { host_latency_scale = k, host_ms_per_exp = 0; }
void nav_host_set_latency_model(float ms_detour, float ms_recovery, float ms_per_exp)
{
  host_ms_detour = ms_detour, host_ms_recovery = ms_recovery, host_ms_per_exp = ms_per_exp;
}
#endif

/* ============================ sự kiện ============================ */
static void ev(uint8_t code, float a, float b, float cc)
{
  NAV_CRIT_ENTER();
  if (evq_w - evq_r < EVQ_N) {
    evq[evq_w % EVQ_N] = (nav_event_t){now_ms, code, a, b, cc};
    evq_w++;
  }
  NAV_CRIT_EXIT();
}

int nav_pop_event(nav_event_t *e)
{
  if (evq_r == evq_w) return 0;
  *e = evq[evq_r % EVQ_N];
  NAV_BARRIER();
  evq_r++;
  return 1;
}

const char *nav_event_name(int code)
{
  static const char *const N[] = {"?", "START", "LINE", "BOX_NEW", "BOX_UPDATE", "DETOUR", "DETOUR_LATE",
                                  "DETOUR_FAIL", "NO_DETOUR", "BRAKE", "BRAKE_CLEAR", "HALT", "RECOVERY",
                                  "RECOVERY_FAIL", "REJOIN", "PAUSE", "RESUME", "FINISH", "STUCK", "CROSS_FINISH",
                                  "RESET", "MAPFIX", "BACKUP", "FAST", "BOX_FAR", "BRAKE_RCV"};
  return code > 0 && code < (int)(sizeof N / sizeof N[0]) ? N[code] : "?";
}

/* ============================ khởi tạo / KEY ============================ */
static void reset_run_state(void)
{
  memset(&c, 0, sizeof c);
  c.stop_since = -1;
  c.last_front = NAV_TOF_MAX_MM;
  c.side_last[0] = c.side_last[1] = NAV_TOF_MAX_MM;
  c.prox[0] = c.prox[1] = c.prox[2] = NAV_TOF_MAX_MM;
  c.clear_n[0] = c.clear_n[1] = c.clear_n[2] = 2;
  c.stop_thr = NAV_STOP_FRONT_MM;
  stop_req = coasting = 0;
  need_recovery = rerecover = planning_detour = detour_retry = route_retry = 0;
  route = NAV_ROUTE_MAIN;
  plan_fast[0] = plan_fast[1] = 0;
  hint_n = hint_valid = hint_nc = route_fail_valid = 0;
  boost_last = 0;
  req_kind = REQ_NONE;
  pend_kind = PEND_NONE;
  planned_valid = 0;
  retries = 0;
  tofq_r = tofq_w;
  detq_r = detq_w;
  mapq_r = mapq_w;
  mapfix_reset();
}

/* Quỹ đạo chính với profile vận tốc của lượt đang chọn (v_max, đoạn thoáng v_fast, hãm mạnh sau vạch đích). */
static void load_nominal(plan_t *p)
{
  plan_from_nominal(p);
  prof_t_est = traj_speed_profile(&p->t, &(traj_speed_t){prof_vmax, prof_vfast, 0});
}

static void go_ready(void)
{
  reset_run_state();
  planner_set_speed(prof_vmax, prof_vfast);
  load_nominal(&plans[0]);
  plan_kind[0] = PK_NOMINAL;
  act = 0;
  det_reset();
  course_reset(0);
  const nav_pt_t *p0 = &NAV_NOMINAL[0];
  ekf_reset(&ekf, (nav_pose_t){p0->x, p0->y, p0->th}, NAV_P0_XY, NAV_P0_TH);
  c.state = NAV_READY;
}

void nav_init(float mpc, float track, float vmax)
{
  mm_per_count = mpc, track_mm = track, wheel_vmax = vmax;
  geom_init();
  rt_x0 = rt_y0 = NAV_INF, rt_x1 = rt_y1 = -NAV_INF;
  for (int k = 0; k < NAV_RTILE_N; k++) {
    rt_x0 = fminf(rt_x0, NAV_RTILES[k][0]), rt_y0 = fminf(rt_y0, NAV_RTILES[k][1]);
    rt_x1 = fmaxf(rt_x1, NAV_RTILES[k][2]), rt_y1 = fmaxf(rt_y1, NAV_RTILES[k][3]);
  }
  tofmodel_init();
  have_prev = 0;
  now_ms = tick_div = 0;
  vl_est = vr_est = w_est = 0;
  cmd_last = (nav_cmd_t){0, 0, 0};
  evq_r = evq_w;
  run_scan = 0, prof_vmax = NAV_V_MAX; /* mặc định: lượt thi, v_max của quỹ đạo lập sẵn */
  prof_vfast = nav_default_vfast();
  traj_reset_nominal(); /* bật nguồn: map chuẩn (geom_init) + quỹ đạo chính / phụ lập sẵn */
  traj_reset_backup();
  bak_ok = 1;
  map_dirty = 0, map_info.result = -1, mapfix_last = 0;
  const nav_pt_t *p0 = &NAV_NOMINAL[0];
  ekf_init(&ekf, (nav_pose_t){p0->x, p0->y, p0->th}, NAV_P0_XY, NAV_P0_TH); /* hệ số odometry / gyro = 1 */
  go_ready(); /* các lượt sau chỉ đặt lại vị trí, giữ hệ số đã học */
}

void nav_key(int long_press)
{
  NAV_CRIT_ENTER();
  switch (c.state) {
  case NAV_READY: { /* bắt đầu lượt chạy: xe đặt đúng pose xuất phát của quỹ đạo */
    /* lượt quét: ghi khung mới; lượt thi: giữ nguyên khung của lượt quét trước (web còn xin lại được) */
    uint32_t per = (uint32_t)(prof_t_est * 1000.0f * 1.3f / NAV_SCAN_MAX); /* dư 30 % cho lúc giảm tốc / né */
    if (run_scan) scan_reset(per > SCAN_PERIOD_MIN_MS ? per : SCAN_PERIOD_MIN_MS);
    c.state = NAV_RUN;
    c.mode = MODE_TRACK;
    ev(EV_START, (float)run_scan, prof_vmax, prof_t_est);
    break;
  }
  case NAV_RUN: { /* dừng để nhấc xe */
    c.state = NAV_PAUSED;
    req_kind = REQ_NONE;
    pend_kind = PEND_NONE;
    /* cờ tầng nền đặt trong lúc ngắt đang đứng yên chờ lệnh dừng (nav_stop_now) chưa được ngắt xử lý: bỏ, để không
     * mang sang lần chạy tiếp (gây dừng / lập lại quỹ đạo cứu vô ích) */
    need_recovery = rerecover = detour_retry = planning_detour = 0;
    if (!coasting) coast_ms = coast_still_ms = 0;
    coasting = 1;
    rl_res.ok = 0;
    for (int i = 0; i < NAV_TOF_N; i++) rl_t[i] = now_ms - 10 * RELOC_FRESH_MS;
    ev(EV_PAUSE, (float)course_last_line(), 0, 0);
    break;
  }
  case NAV_PAUSED: { /* đã đặt lại xe sát sau vạch vừa qua: chạy tiếp từ vị trí tự định vị (nếu chắc chắn),
                      * không thì (hoặc khi giữ KEY) từ vạch xe tự đếm + pose trong bảng chỉnh xe */
    int automatic = !long_press && rl_res.ok && rl_res.confident;
    int k = automatic ? rl_res.line : course_last_line();
    nav_pose_t p = automatic ? rl_res.pose : course_resume_pose(k);
    course_reset(k);
    /* vị trí theo bảng: không biết người đặt xe ở đâu dọc vạch -> độ bất định lớn để EKF tin ToF hơn */
    ekf_reset(&ekf, p, automatic ? RESUME_SIGMA_XY : RESUME_SIGMA_XY_TABLE, RESUME_SIGMA_TH);
    c.state = NAV_RUN;
    c.mode = MODE_HALT;
    c.v_cmd = 0;
    c.stopped_front = c.front_close = c.side_close[0] = c.side_close[1] = 0;
    c.side_last[0] = c.side_last[1] = NAV_TOF_MAX_MM;
    c.prox[0] = c.prox[1] = c.prox[2] = NAV_TOF_MAX_MM;
    c.clear_n[0] = c.clear_n[1] = c.clear_n[2] = 2;
    c.stop_since = -1;
    c.halt_until = c.t + 0.3f;
    /* xe đã được người đặt lại: lượt cứu xe tính lại từ đầu (không thì sau vài lần cứu hỏng trước khi dừng, xe
     * không cứu nữa và báo kẹt ngay khi gặp vật cản) */
    c.attempts = c.n_recoveries = 0;
    c.in_recovery = c.have_rec_base = 0;
    c.hist_n = c.brk = 0; /* đường đã đi không còn nối với chỗ xe được đặt */
    need_recovery = rerecover = detour_retry = planning_detour = 0;
    coasting = 0;
    {
      det_est_t e = det_estimate(); /* quỹ đạo chạy tiếp được lập với tâm box này */
      planned_valid = e.valid, planned_x = e.x, planned_y = e.y;
      retries = 0;
    }
    req_pose = p;
    req_kind = REQ_RESUME;
    have_prev = 0;
    ev(EV_RESUME, (float)k, (float)automatic, p.x);
    break;
  }
  default: /* FINISHED / STUCK: về trạng thái chờ để chạy lại */
    go_ready();
    break;
  }
  stop_req = 0; /* lệnh dừng (nếu có) đã được xử lý bằng chuyển trạng thái ở trên */
  NAV_CRIT_EXIT();
}

void nav_reset(void)
{
  NAV_CRIT_ENTER();
  int prev = c.state;
  go_ready(); /* xoá cờ / hàng đợi / quỹ đạo đang chạy / box ngẫu nhiên, EKF về điểm xuất phát (giữ ks, kg) */
  scan_reset(0); /* xoá khung quét; lượt quét kế tiếp đặt lại chu kỳ khung */
  rl_res.ok = 0;
  ev(EV_RESET, (float)prev, 0, 0);
  NAV_CRIT_EXIT();
}

void nav_stop_now(void)
{
  if (c.state != NAV_RUN) return;
  if (!coasting) coast_ms = coast_still_ms = 0;
  stop_req = 1, coasting = 1;
}

nav_state_t nav_state(void) { return c.state; }

uint32_t nav_time_ms(void) { return now_ms; }

float nav_default_vmax(void) { return NAV_V_MAX; }

float nav_default_vfast(void) { return fminf(V_FAST_DEFAULT, wheel_vmax); }

/* ============================ map đo được ============================ */
int nav_map_set_box(int id, float x, float y) { return c.state == NAV_READY && map_set_box(id - 1, x, y); }

int nav_map_dirty(void) { return map_dirty; }

int nav_map_replan(float soft_gain, nav_map_info_t *mi)
{
  if (c.state != NAV_READY) return 0;
  map_dirty = 0;
  plan_info_t info = {0};
  int res;
  if (!map_moved_count()) { /* map chuẩn: dùng lại quỹ đạo lập sẵn (chính + phụ) */
    traj_reset_nominal();
    traj_reset_backup();
    bak_ok = 1;
    res = 1;
  } else {
    int r = plan_nominal_repair(&plans[1], soft_gain, &info); /* plans[1] rảnh khi READY */
    res = r == PLAN_OK ? 1 : plans[1].nseg && info.clear_box > info.clear_box_old + 1.0f ? 2 : 0;
    if (res && !traj_store_nominal(&plans[1].t)) res = 0; /* quá dài để lưu: giữ quỹ đạo cũ */
    /* quỹ đạo phụ theo map mới, tách từ quỹ đạo chính đang dùng (plans[0] cũng rảnh: go_ready nạp lại) */
    plan_info_t bi;
    int br;
    traj_load_nominal(&plans[1].t);
    bak_ok = plan_backup_repair(&plans[1].t, &plans[0], &bi, &br) == PLAN_OK && traj_store_backup(&plans[0].t, br);
    if (!bak_ok) traj_reset_backup();
  }
  NAV_CRIT_ENTER();
  go_ready(); /* nạp quỹ đạo chính mới + profile vận tốc */
  NAV_CRIT_EXIT();
  nav_map_status(&map_info);
  map_info.result = res;
  if (!map_moved_count()) map_info.clear_box_old = map_info.clear_box;
  else map_info.clear_box_old = info.clear_box_old;
  if (mi) *mi = map_info;
  return res;
}

void nav_map_reset(void)
{
  if (c.state != NAV_READY) return;
  map_reset();
  traj_reset_nominal();
  traj_reset_backup();
  bak_ok = 1;
  map_dirty = 0;
  NAV_CRIT_ENTER();
  go_ready();
  NAV_CRIT_EXIT();
  map_info.result = -1;
}

void nav_map_status(nav_map_info_t *mi)
{
  int result = map_info.result;
  float old = map_info.clear_box_old;
  traj_t *t = &plans[0].t; /* READY: quỹ đạo chính vừa nạp */
  float db = 0, dw = 0, dev = 0;
  if (c.state == NAV_READY) {
    traj_clearance(t, 0, t->n, 0, 0, &db, &dw);
    for (int i = 0; i < t->n; i += 2) { /* lệch so với bản Flash (thưa cho nhanh) */
      float bd = NAV_INF;
      for (int k = 0; k < NAV_NOM_N; k += 2) bd = fminf(bd, sqf(NAV_NOMINAL[k].x - t->p[i].x) + sqf(NAV_NOMINAL[k].y - t->p[i].y));
      dev = fmaxf(dev, bd);
    }
  }
  *mi = (nav_map_info_t){.result = result, .moved = map_moved_count(), .custom = traj_nominal_custom(),
                         .clear_box = db, .clear_wall = dw, .clear_box_old = old, .dev_max = sqrtf(dev),
                         .t_est = prof_t_est, .backup = bak_ok};
}

int nav_nominal_xy(int i, float *x, float *y) { return traj_nominal_xy(i, x, y); }

int nav_backup_xy(int i, float *x, float *y)
{
  nav_pt_t p;
  if (!traj_backup_pt(i, &p)) return 0;
  *x = p.x, *y = p.y;
  return 1;
}

float nav_start_tof_expected(int i)
{
  const nav_pt_t *p0 = &NAV_NOMINAL[0];
  return i >= 0 && i < NAV_TOF_N ? tof_expected(p0->x, p0->y, p0->th, i, 0, NAV_TOF_MAX_MM) : -1;
}

float nav_set_profile(int scan, float vmax, float vfast)
{
  if (c.state != NAV_READY) return -1;
  NAV_CRIT_ENTER();
  run_scan = scan ? 1 : 0;
  prof_vmax = vmax;
  prof_vfast = scan ? vmax : fminf(fmaxf(vfast, vmax), wheel_vmax); /* lượt quét: đều một tốc độ */
  planner_set_speed(prof_vmax, prof_vfast);
  load_nominal(&plans[0]);
  plan_kind[0] = PK_NOMINAL;
  act = 0;
  float t = prof_t_est;
  NAV_CRIT_EXIT();
  return t;
}

void nav_tof(int i, float mm)
{
  if (tofq_w - tofq_r >= TOFQ_N) return; /* đầy: bỏ */
  tofq[tofq_w % TOFQ_N] = (tofq_t){(uint8_t)i, mm};
  NAV_BARRIER();
  tofq_w++;
}

/* ============================ tầng ngắt: số đo ToF ============================ */
/* L45 / R45: khoảng cách ngắn nhất tới box tĩnh trong nón (nới DET_CONE_WIDEN), box tĩnh phóng to theo sai số vị trí
 * EKF (2 sigma, kẹp): tia sượt góc box tĩnh rất nhạy với vài mm lệch vị trí (mô phỏng: L45 sượt góc box tĩnh khi EKF lệch
 * 16 mm -> tưởng vật lạ, phanh nhầm). Chỉ gọi khi số đo đã gần hơn ngưỡng phanh (hiếm). */
static float side_static_expected(float sx, float sy, float sa, float r)
{
  const float near2 = sqf(r + 2 * NAV_BOX_HALF + HINT_POS_M_MAX); /* box xa hơn số đo: không cần xét */
  const float m = clampf(2.0f * sqrtf(ekf.P[0][0] + ekf.P[1][1]), HINT_POS_M_MIN, HINT_POS_M_MAX);
  const float half = NAV_TOF_FOV / 2 + DET_CONE_WIDEN;
  float e = NAV_TOF_MAX_MM;
  for (int k = 0; k < HINT_EXP_RAYS; k++) {
    float a = sa - half + 2 * half * k / (HINT_EXP_RAYS - 1);
    for (int b = 0; b < NAV_BOX_N; b++) {
      if (sqf(g_boxes[b][0] - sx) + sqf(g_boxes[b][1] - sy) > near2) continue;
      float t = tof_ray_box(sx, sy, a, g_boxes[b][0], g_boxes[b][1], NAV_BOX_HALF + m);
      if (t >= 0 && t < e) e = t;
    }
  }
  return e;
}

static void process_tof(int i, float r)
{
  if (i == 2) { /* M0: phanh khẩn cấp khi đo gần 2 lần liên tiếp */
    if (r <= 0) {
      /* Ngoài tầm. VL53L0X cũng báo ngoài tầm khi vật QUÁ GẦN (chạm / < ~3 cm): vừa đo thấy vật rất gần thì không coi
       * là phía trước đã trống (không thì phanh nhả, xe nhích vào box rồi phanh lại, lặp mãi). Vật xa hơn thì "ngoài
       * tầm" là thật (xe đã quay đi): nhả như cũ. */
      if (c.last_front > FRONT_DROPOUT_MM) c.last_front = NAV_TOF_MAX_MM, c.front_close = 0, c.clear_n[1]++;
    } else {
      c.last_front = r;
      c.front_close = r < c.stop_thr ? c.front_close + 1 : 0;
      c.clear_n[1] = r > c.stop_thr + 40 ? c.clear_n[1] + 1 : 0;
    }
  }
  /* L45 / R45: vùng an toàn như M0 (cùng ngưỡng, 2 lần liên tiếp), trừ số đo trúng box tĩnh theo map (xét ở dưới) */
  const int sd = i == 1 ? 0 : i == 3 ? 1 : -1;
  const int px = i >= 1 && i <= 3 ? i - 1 : -1; /* L45, M0, R45: giảm tốc theo khoảng cách tới vật lạ */
  if (sd >= 0 && r <= 0 && c.side_last[sd] > FRONT_DROPOUT_MM) /* ngoài tầm (trừ khi vừa thấy vật quá gần) */
    c.side_last[sd] = NAV_TOF_MAX_MM, c.side_close[sd] = 0, c.clear_n[px]++;
  if (sd >= 0 && r > 0 && r < 10) c.side_last[sd] = r, c.side_close[sd]++, c.clear_n[px] = 0; /* sát thân xe */
  if (px >= 0 && (r > 0 ? r < 10 : c.prox[px] <= FRONT_DROPOUT_MM)) c.prox[px] = fminf(c.prox[px], 10.0f);
  else if (px >= 0 && (r <= 0 || r >= PROX_RANGE_MM)) c.prox[px] = NAV_TOF_MAX_MM;
  if (r < 10 || r > NAV_TOF_MAX_MM) return;
  /* Bù trễ: số đo được lấy trước đây TOF_LATENCY_S, lúc đó xe còn ở phía sau (v*trễ dọc đường, w*trễ về góc). Dự
   * đoán số đo (EKF) và vị trí vật lạ (bộ phát hiện) tính tại pose lúc đo đó, không phải pose hiện tại: ở 0,8 m/s
   * xe đã đi thêm 20 mm, đủ để nón cảm biến bên hông lệch khỏi mép box. */
  const float v = 0.5f * (vl_est + vr_est) * ekf.x[EKF_KS], w = w_est * ekf.x[EKF_KG];
  const float bth = w * TOF_LATENCY_S, thm = ekf.x[2] - bth / 2;
  const float back[3] = {v * TOF_LATENCY_S * cosf(thm), v * TOF_LATENCY_S * sinf(thm), bth};
  const float mx = ekf.x[0] - back[0], my = ekf.x[1] - back[1], mth = ekf.x[2] - back[2];
#if NAV_EKF_ENABLE
  int st = ekf_update_tof(&ekf, i, r, back, 0);
  if (st == EKF_ACCEPT) c.ekf_acc++;
  else if (st == EKF_REJECT) c.ekf_rej++;
#endif
  if (r >= HINT_RANGE_MM && px < 0) return;
  float sx, sy, sa;
  tof_sensor_pose(mx, my, mth, i, &sx, &sy, &sa);
  if (px >= 0 && r < PROX_RANGE_MM) { /* vật lạ: ngắn hơn hẳn khoảng cách tới box tĩnh (phóng to theo sai số EKF) */
    int foreign = r < side_static_expected(sx, sy, sa, r) - SIDE_STATIC_GAP;
    c.prox[px] = foreign ? r : NAV_TOF_MAX_MM;
    if (sd >= 0) {
      int close = foreign && r < c.stop_thr;
      c.side_close[sd] = close ? c.side_close[sd] + 1 : 0;
      c.side_last[sd] = close ? r : NAV_TOF_MAX_MM;
    }
  } else if (sd >= 0) {
    c.side_close[sd] = 0, c.side_last[sd] = NAV_TOF_MAX_MM;
  }
  if (sd >= 0) c.clear_n[px] = c.side_last[sd] > c.stop_thr + 40 ? c.clear_n[px] + 1 : 0;
  if (r >= HINT_RANGE_MM) return;
  int odd = 0;
  if (r < NAV_DET_MAX_RANGE) {
    float exp_r = tof_expected_wide(mx, my, mth, i, DET_CONE_WIDEN, NAV_TOF_MAX_MM);
    odd = !(exp_r >= 0 && r >= exp_r - DET_EXPECT_GAP);
    /* Số đo trúng box tĩnh (theo map đang dùng): cho tầng nền kiểm tra box đó có đặt lệch map không (mapfix.h). Chỉ
     * khi đang bám quỹ đạo bình thường (lúc cứu xe / xoay sát vật cản định vị kém hơn, dễ "sửa" nhầm). */
    if (c.mode == MODE_TRACK && !c.in_recovery && mapq_w - mapq_r < MAPQ_N) {
      int sb;
      float se = tof_expected_box(mx, my, mth, i, NAV_DET_MAX_RANGE + 100, &sb);
      if (sb >= 0 && se > 0 && fabsf(r - se) < MAPFIX_RES_MAX) {
        mapq[mapq_w % MAPQ_N] = (mapq_t){sx, sy, sa, r, (int16_t)sb, (int16_t)odd};
        NAV_BARRIER();
        mapq_w++;
      }
    }
  }
  /* Vật lạ (ngắn hơn hẳn khoảng cách mong đợi theo map) cho bộ phát hiện chính; số đo trỏ vào ô 4/5 (kể cả xa, kể cả
   * không "lạ" theo nón mở rộng: box ngẫu nhiên có thể nằm sau mép box tĩnh trong nón) cho bước nhận box từ xa ở tầng
   * nền. Hàng đợi gần đầy thì chỉ nhận số đo lạ (tầng nền đang bận lập đường). */
  if (!odd) {
    if (detq_w - detq_r >= DETQ_N * 3 / 4) return;
    float px = sx + r * cosf(sa), py = sy + r * sinf(sa);
    if (px < rt_x0 - HINT_RT_MARGIN || px > rt_x1 + HINT_RT_MARGIN || py < rt_y0 - HINT_RT_MARGIN ||
        py > rt_y1 + HINT_RT_MARGIN)
      return;
  }
  if (detq_w - detq_r >= DETQ_N) return;
  detq[detq_w % DETQ_N] = (detq_t){sx, sy, sa, r, c.t, odd};
  NAV_BARRIER();
  detq_w++;
}

/* ============================ tầng ngắt: bám quỹ đạo ============================ */
static void start_segment(int s)
{
  const plan_t *P = &plans[act];
  c.seg = s;
  const plan_seg_t *S = &P->seg[s];
  c.mode = S->kind == SEG_SPIN ? MODE_SPIN : MODE_TRACK;
  c.idx = S->i0;
  c.v_cmd = 0;
}

static int base_seg_index(const plan_t *P)
{
  for (int i = P->nseg - 1; i >= 0; i--)
    if (P->seg[i].kind == SEG_FWD) return i;
  return P->nseg - 1;
}

static void accept_pending(void)
{
  int kind = pend_kind;
  const plan_seg_t *S = &plans[act].seg[c.seg];
  if (kind == PEND_DETOUR) {
    int ok_mode = c.mode == MODE_TRACK && S->kind == SEG_FWD && !c.in_recovery;
    int new_idx = c.idx - pend_offset;
    if (ok_mode && pend_ok && new_idx >= 0 && new_idx < pend_split - 2) {
      act = pend_plan;
      if (pend_route != PR_FAST) c.seg = 0; /* tăng tốc: cùng hình dạng, cùng các đoạn (có thể là đường cứu) */
      c.idx = new_idx;
      if (pend_route == PR_FAST) {
        ev(EV_FAST, (float)new_idx, (float)plans[act].t.n, 0);
      } else if (pend_route != PR_NONE) {
        route = NAV_ROUTE_BACKUP;
        ev(EV_BACKUP, (float)pend_split, (float)new_idx, (float)(pend_route == PR_BACKUP_ASTAR));
      } else {
        ev(EV_DETOUR, (float)pend_split, (float)new_idx, 0);
      }
    } else if (ok_mode && pend_ok && pend_route != PR_FAST) {
      ev(EV_DETOUR_LATE, (float)pend_split, (float)new_idx, 0);
      /* điểm tách đã ở sau xe: lập lại từ vị trí hiện tại */
      if (pend_route == PR_NONE) detour_retry = 1;
      else route_retry = 1;
    }
  } else if (c.mode == MODE_HALT) {
    if (pend_ok) {
      act = pend_plan;
      c.in_recovery = 1;
      c.have_rec_base = 1;
      c.stopped_front = c.front_close = c.side_close[0] = c.side_close[1] = 0;
      c.side_last[0] = c.side_last[1] = NAV_TOF_MAX_MM;
      c.prox[0] = c.prox[1] = c.prox[2] = NAV_TOF_MAX_MM;
      c.clear_n[0] = c.clear_n[1] = c.clear_n[2] = 2;
      c.stop_since = -1;
      c.attempts = 0; /* đếm lần hỏng LIÊN TIẾP; số lần cứu thành công đã giới hạn bằng n_recoveries */
      if (kind == PEND_RECOVERY) c.n_recoveries++;
      start_segment(0);
      ev(EV_RECOVERY, (float)plans[act].nseg, (float)pend_exp, (float)pend_created);
      if (pend_route == PR_BACKUP_RCV && route != NAV_ROUTE_BACKUP) {
        route = NAV_ROUTE_BACKUP;
        ev(EV_BACKUP, 0, 0, 2);
      }
    } else if (kind == PEND_RESUME) { /* không lập được: bám thẳng quỹ đạo nền từ điểm gần nhất */
      c.seg = base_seg_index(&plans[act]);
      c.mode = MODE_TRACK;
      c.idx = pend_idx;
      c.v_cmd = 0;
      ev(EV_RECOVERY_FAIL, -1, (float)pend_exp, (float)pend_created);
    } else {
      c.attempts++;
      ev(EV_RECOVERY_FAIL, (float)c.attempts, (float)pend_exp, (float)pend_created);
      if (c.have_rec_base && c.attempts < NAV_RCV_MAX_ATTEMPTS + 2) c.halt_until = c.t + 0.5f;
      else c.mode = MODE_TRACK;
    }
  }
  pend_kind = PEND_NONE;
}

/* Ghi đường xe vừa đi (đi tiến). Lùi: bỏ các điểm đã ở trước thân xe (phần còn lại vẫn là đường sau xe). */
static void hist_update(nav_pose_t p, int rev)
{
  int n = c.hist_n;
  if (rev) {
    float cx = cosf(p.th), sy = sinf(p.th);
    while (n > 0 && (c.hist[n - 1][0] - p.x) * cx + (c.hist[n - 1][1] - p.y) * sy > 0) n--;
    c.hist_n = n;
    return;
  }
  if (n > 0) {
    float dx = p.x - c.hist[n - 1][0], dy = p.y - c.hist[n - 1][1], d2 = dx * dx + dy * dy;
    if (d2 < HIST_STEP_MM * HIST_STEP_MM) return;
    if (d2 > HIST_GAP_MM * HIST_GAP_MM) {
      n = 0;
    } else if (n > 1) {
      float ax = c.hist[n - 1][0] - c.hist[n - 2][0], ay = c.hist[n - 1][1] - c.hist[n - 2][1];
      if (fabsf(wrap_pi(atan2f(dy, dx) - atan2f(ay, ax))) > HIST_TURN_MAX) {
        c.hist[0][0] = c.hist[n - 1][0], c.hist[0][1] = c.hist[n - 1][1];
        n = 1;
      }
    }
  }
  if (n == HIST_N) {
    memmove(c.hist[0], c.hist[1], sizeof c.hist[0] * (HIST_N - 1));
    n--;
  }
  c.hist[n][0] = p.x, c.hist[n][1] = p.y;
  c.hist_n = n + 1;
}

/* Cảm biến làm xe phanh: 2 = M0, 1 = L45, 3 = R45 (vật gần nhất); *d = số đo của nó. */
static int brake_sensor(float *d)
{
  int k = 2;
  float m = c.last_front;
  if (c.side_last[0] < m) k = 1, m = c.side_last[0];
  if (c.side_last[1] < m) k = 3, m = c.side_last[1];
  *d = m;
  return k;
}

/* Phanh khẩn cấp kéo dài: ghi điểm chạm của cảm biến làm xe phanh (vật cản) cho lần lập quỹ đạo cứu. */
static void brake_mark(nav_pose_t p)
{
  float sx, sy, sa, r;
  int k = brake_sensor(&r);
  r = fminf(r, NAV_STOP_FRONT_MM);
  tof_sensor_pose(p.x, p.y, p.th, k, &sx, &sy, &sa);
  c.brk = 1, c.brk_x = sx + r * cosf(sa), c.brk_y = sy + r * sinf(sa), c.brk_a = sa;
}

static void control_step(nav_cmd_t *out)
{
  const float t = c.t;
  nav_pose_t pose = ekf_pose(&ekf);
  int still = fabsf(vl_est) < STILL_MMS && fabsf(vr_est) < STILL_MMS;
  twist_t tw = {0, 0};

  if (pend_kind != PEND_NONE && (int32_t)(now_ms - pend_ready_ms) >= 0) accept_pending();

  const plan_t *P = &plans[act];
  const plan_seg_t *S = &P->seg[c.seg];

  /* tâm box thay đổi nhiều khi đang cứu: dừng lại, lập lại quỹ đạo cứu */
  if (rerecover && c.mode != MODE_HALT && c.n_recoveries < NAV_RCV_MAX) {
    rerecover = 0;
    c.in_recovery = 0;
    c.brk = 0;
    c.mode = MODE_HALT;
    ev(EV_HALT, 2, 0, 0);
  }
  /* kẹt trước vật cản (phanh khẩn cấp kéo dài), hoặc không còn nhánh né đi tiến: dừng để lập quỹ đạo cứu. Phanh khẩn
   * cấp: cả khi đang đi quỹ đạo cứu (trước đây xe đứng mãi trước vật cản, chỉ báo kẹt khi đã hết lượt cứu). */
  if (NAV_RCV_ENABLE && c.mode == MODE_TRACK && S->kind == SEG_FWD && c.attempts < NAV_RCV_MAX_ATTEMPTS &&
      c.n_recoveries < NAV_RCV_MAX) {
    int stuck = c.stop_since >= 0 && t - c.stop_since > NAV_RCV_TRIGGER_S;
    if (stuck || (need_recovery && !c.in_recovery)) {
      ev(EV_HALT, stuck ? 0 : 1, 0, 0);
      if (stuck) brake_mark(pose);
      else c.brk = 0;
      need_recovery = 0;
      c.in_recovery = 0;
      c.mode = MODE_HALT;
    }
  }

  int at_end = 0;
  if (c.mode == MODE_HALT) {
    c.v_cmd = 0;
    if (still && t >= c.halt_until && req_kind == REQ_NONE && pend_kind == PEND_NONE) {
      req_pose = pose;
      req_brake = c.brk, req_bx = c.brk_x, req_by = c.brk_y, req_ba = c.brk_a;
      NAV_BARRIER();
      req_kind = REQ_RECOVERY;
    }
  } else if (c.mode == MODE_SPIN) {
    tw = track_spin(pose.th, S->th);
    int spun = fabsf(wrap_pi(S->th - pose.th)) < SPIN_DONE_TH && fabsf(vr_est - vl_est) < 10.0f;
    if (spun && c.seg < P->nseg - 1) {
      start_segment(c.seg + 1);
    } else if (spun && still) { /* quỹ đạo cứu kết thúc bằng đoạn xoay (A* tới thẳng vùng đích): về đích */
      c.state = NAV_FINISHED;
      c.t_finish = t;
      ev(EV_FINISH, t, pose.x, pose.y);
    }
  } else { /* bám quỹ đạo tiến / lùi */
    int win = S->i1 - c.idx;
    if (win > 40) win = 40;
    if (win > 0) c.idx = traj_nearest(&P->t, pose.x, pose.y, c.idx, win);
    int seg_end = c.idx >= S->i1 - 2;
    if (seg_end && c.seg < P->nseg - 1) {
      start_segment(c.seg + 1);
    } else {
      if (c.in_recovery && c.seg == P->nseg - 1 && (c.idx - S->i0) * NAV_SAMPLE_MM > REJOIN_MM) {
        c.in_recovery = 0;
        ev(EV_REJOIN, (float)c.idx, 0, 0);
      }
      at_end = seg_end;
      int fwd = S->kind == SEG_FWD;
      const nav_pt_t *ref = &P->t.p[c.idx];
      int look = c.idx + (int)(NAV_LOOKAHEAD_MM / NAV_SAMPLE_MM);
      if (look > S->i1 - 1) look = S->i1 - 1;
      float vr = at_end ? 0 : fmaxf(P->t.p[look].v, NAV_V_MIN);
      /* phanh khẩn cấp (chỉ khi đi tiến); tự chạy lại khi phía trước đã trống */
      /* phanh khẩn cấp: M0, hoặc L45 / R45 thấy vật lạ (không phải box tĩnh) gần hơn ngưỡng 2 lần liên tiếp */
      int close = c.front_close >= 2 || c.side_close[0] >= 2 || c.side_close[1] >= 2;
      int clear = c.clear_n[0] >= 2 && c.clear_n[1] >= 2 && c.clear_n[2] >= 2;
      if (fwd && close && !at_end) {
        if (!c.stopped_front) {
          float d;
          int k = brake_sensor(&d);
          ev(EV_BRAKE, d, k == 2 ? 0 : (float)k, 0);
        }
        c.stopped_front = 1;
      } else if (c.stopped_front && clear) {
        c.stopped_front = 0;
        ev(EV_BRAKE_CLEAR, c.last_front, 0, 0);
      }
      if (c.stopped_front && fwd) vr = 0;
      /* giảm tốc dần theo khoảng cách tới vật lạ gần nhất (M0 / L45 / R45) */
      float dp = fminf(c.prox[1], fminf(c.prox[0], c.prox[2]));
      if (PROX_ON && fwd && dp < PROX_RANGE_MM) {
        float room = dp - c.stop_thr - c.v_cmd * PROX_REACT_S * 1000.0f;
        vr = fminf(vr, sqrtf(PROX_V_CREEP * PROX_V_CREEP + 2 * PROX_A * fmaxf(room, 0) / 1000.0f));
      }
      /* đoạn thoáng (v > v_max): chỉ khi M0 thấy trống đủ quãng phanh về v_max, không thì giữ v_max */
      if (fwd && vr > prof_vmax) {
        float room = c.last_front - FAST_M0_MARGIN;
        vr = fmaxf(prof_vmax, fminf(vr, room > 0 ? sqrtf(2 * NAV_A_DEC * room / 1000.0f) : 0));
      }
      if ((planning_detour || pend_kind == PEND_DETOUR) && fwd) vr = fminf(vr, PLAN_V_CAP);
      c.v_cmd = vr > c.v_cmd ? fminf(vr, c.v_cmd + NAV_A_ACC * DT_CTRL) : vr;
      tw = track_kanayama(pose, ref, c.v_cmd, !fwd);
      if (at_end && still && c.seg == P->nseg - 1) {
        c.state = NAV_FINISHED;
        c.t_finish = t;
        ev(EV_FINISH, t, pose.x, pose.y);
      }
    }
  }

  if (c.mode == MODE_SPIN) c.hist_n = 0; /* xoay tại chỗ: đường cũ không còn nằm ngay sau thân xe */
  else if (c.mode == MODE_TRACK) hist_update(pose, plans[act].seg[c.seg].kind == SEG_REV);

  c.stop_thr = c.in_recovery ? NAV_RCV_STOP_FRONT : NAV_STOP_FRONT_MM;
  if (c.stopped_front) {
    if (c.stop_since < 0) c.stop_since = t;
  } else {
    c.stop_since = -1;
  }
  int no_more = !NAV_RCV_ENABLE || c.attempts >= NAV_RCV_MAX_ATTEMPTS || c.n_recoveries >= NAV_RCV_MAX;
  if (c.state == NAV_RUN && still && c.stop_since >= 0 && t - c.stop_since > GIVE_UP_S && no_more) {
    c.state = NAV_STUCK;
    ev(EV_STUCK, t, 0, 0);
  }

  /* vạch chia phần */
  int k = course_update(pose);
  if (k) {
    ev(EV_LINE, (float)k, t, 0);
    if (k == course_line_count()) ev(EV_CROSS_FINISH, t, 0, 0);
  }

  float vl, vr;
  twist_to_wheels(tw, track_mm, wheel_vmax, &vl, &vr);
  out->v_l = vl * 1000.0f, out->v_r = vr * 1000.0f;
  out->drive = c.state == NAV_RUN;
}

void nav_tick(const nav_sense_t *in, nav_cmd_t *out)
{
  now_ms++;
  /* odometry */
  float dl = 0, dr = 0, dth = 0;
  if (have_prev) {
    dl = (float)(in->enc_l - enc_prev[0]) * mm_per_count;
    dr = (float)(in->enc_r - enc_prev[1]) * mm_per_count;
    dth = in->imu_ok ? wrap_pi(in->yaw - yaw_prev) : (dr - dl) / track_mm;
  }
  enc_prev[0] = in->enc_l, enc_prev[1] = in->enc_r, yaw_prev = in->yaw, have_prev = 1;
  vl_est += 0.05f * (dl / DT_TICK - vl_est); /* lọc ~20 ms */
  vr_est += 0.05f * (dr / DT_TICK - vr_est);
  w_est += 0.05f * (dth / DT_TICK - w_est);

  /* Không chạy, hoặc có lệnh dừng đang chờ vòng nền xử lý (nav_stop_now): tắt động cơ, đứng yên máy trạng thái
   * (không nhận kết quả lập đường, không đổi chế độ) và không đưa số đo vào EKF / bộ phát hiện box. */
  if (c.state != NAV_RUN || stop_req) {
    while (tofq_r != tofq_w) { /* đang dừng: giữ số đo mới nhất cho tự định vị; trạng thái khác: bỏ */
      tofq_t q = tofq[tofq_r % TOFQ_N];
      NAV_BARRIER();
      tofq_r++;
      if (c.state == NAV_PAUSED && q.i < NAV_TOF_N) rl_r[q.i] = q.mm, rl_t[q.i] = now_ms;
    }
    /* Vừa dừng (động cơ thả trôi), xe còn trôi vài cm: vẫn tính odometry và đếm vạch, để vạch xe tự đếm khớp vạch
     * trọng tài thấy (chỉnh xe theo bảng dùng vạch này). Đứng yên COAST_STILL_MS thì thôi: sau đó người nhấc xe. */
    if (coasting && (c.state == NAV_RUN || c.state == NAV_PAUSED)) {
      ekf_predict(&ekf, 0.5f * (dl + dr), dth, DT_TICK);
      if (++tick_div >= CTRL_DIV) {
        tick_div = 0;
        int k = course_update(ekf_pose(&ekf));
        if (k) ev(EV_LINE, (float)k, c.t, 1);
      }
      int still = fabsf(vl_est) < STILL_MMS && fabsf(vr_est) < STILL_MMS;
      coast_still_ms = still ? coast_still_ms + 1 : 0;
      if (++coast_ms >= COAST_MAX_MS || coast_still_ms >= COAST_STILL_MS) coasting = 0;
    } else {
      coasting = 0;
    }
    if (!coasting) coast_ms = coast_still_ms = 0;
    cmd_last = (nav_cmd_t){0, 0, 0};
    *out = cmd_last;
    return;
  }
  c.t += DT_TICK;
  ekf_predict(&ekf, 0.5f * (dl + dr), dth, DT_TICK);
  for (int n = 0; n < TOF_PER_TICK && tofq_r != tofq_w; n++) {
    tofq_t q = tofq[tofq_r % TOFQ_N];
    NAV_BARRIER();
    tofq_r++;
    if (run_scan) scan_tof(q.i, q.mm, now_ms);
    process_tof(q.i, q.mm);
  }
  if (++tick_div >= CTRL_DIV) {
    tick_div = 0;
    control_step(&cmd_last);
  }
  if (run_scan && c.state == NAV_RUN) scan_tick(now_ms, (uint32_t)(c.t * 1000.0f), ekf_pose(&ekf));
  if (c.state != NAV_RUN) cmd_last = (nav_cmd_t){0, 0, 0};
  *out = cmd_last; /* luôn ghi đủ lệnh mỗi nhịp */
}

/* ============================ tầng nền ============================ */
static uint32_t bg_clock_ms(void)
{
#ifdef NAV_HOST
  return (uint32_t)((double)clock() * 1000.0 / CLOCKS_PER_SEC);
#else
  return 0;
#endif
}

static void post_route(int kind, int ok, int plan_id, int split, int offset, int idx, const plan_info_t *info,
                       uint32_t t_start, int pr)
{
  uint32_t ready = now_ms;
#ifdef NAV_HOST
  if (host_ms_per_exp > 0) /* tất định: theo khối lượng tính (lặp lại được, dùng để so sánh trước / sau khi sửa) */
    ready += (uint32_t)((kind == PEND_DETOUR ? host_ms_detour : host_ms_recovery) +
                        host_ms_per_exp * (float)info->expanded);
  else
    ready += (uint32_t)((bg_clock_ms() - t_start) * host_latency_scale);
#else
  (void)t_start;
#endif
  NAV_CRIT_ENTER();
  pend_ok = ok, pend_plan = plan_id, pend_split = split, pend_offset = offset, pend_idx = idx;
  pend_exp = info->expanded, pend_created = info->created;
  pend_ready_ms = ready;
  pend_route = pr;
  plan_kind[plan_id] = kind == PEND_DETOUR ? PK_DETOUR : PK_RECOVERY;
  plan_fast[plan_id] = pr != PR_NONE && pr != PR_BACKUP_RCV; /* đã có profile nhanh (đường cứu: tăng tốc sau) */
  NAV_BARRIER();
  pend_kind = kind;
  NAV_CRIT_EXIT();
}

static void post(int kind, int ok, int plan_id, int split, int offset, int idx, const plan_info_t *info,
                 uint32_t t_start)
{
  post_route(kind, ok, plan_id, split, offset, idx, info, t_start, PR_NONE);
}

typedef struct {
  nav_state_t state;
  nav_mode_t mode;
  int seg, seg_kind, idx, in_recovery, a;
} snap_t;

static snap_t snapshot(void)
{
  snap_t s;
  NAV_CRIT_ENTER();
  s.state = c.state, s.mode = c.mode, s.seg = c.seg, s.idx = c.idx, s.in_recovery = c.in_recovery, s.a = act;
  s.seg_kind = plans[act].seg[c.seg].kind;
  NAV_CRIT_EXIT();
  return s;
}

/* Khoảng trống nhỏ nhất thân xe - box xb dọc plan P từ điểm i0 tới hết đoạn nền. */
static float remain_clear(const plan_t *P, int i0, const nav_xbox_t *xb)
{
  const plan_seg_t *bs = plan_base_seg(P);
  float d = NAV_INF;
  for (int i = i0 > bs->i0 ? i0 : bs->i0; i < bs->i1; i++) {
    const nav_pt_t *p = &P->t.p[i];
    d = fminf(d, body_clear_xbox(p->x, p->y, p->th, xb));
  }
  return d;
}

/* Box ngẫu nhiên (bx, by), phóng to infl mỗi phía, chắn quỹ đạo chính phía trước (dưới biên mềm) mà quỹ đạo phụ thì
 * thoáng: chuyển sang quỹ đạo phụ. Xe còn trước điểm tách: ghép sẵn (không cần A*); đã qua: A* (chỉ đi tiến) từ phía
 * trước xe nối vào quỹ đạo phụ. 1 = đã gửi kết quả cho ngắt; 0 = không chuyển (để nhánh né / quỹ đạo cứu lo);
 * -1 = nên đổi tuyến nhưng box đã ở quá gần để nối đi tiến (cần quỹ đạo cứu lùi / xoay vào quỹ đạo phụ). */
/* Box (bx, by) chắn plan P phía trước điểm i0 (box phóng to infl_block, dưới biên mềm), còn quỹ đạo phụ thì không
 * (thân xe cách box phóng to infl_safe >= biên cứng và cách box thật >= biên mềm). Chỉ khi đang ở tuyến chính. */
static int backup_better(const plan_t *P, int i0, float bx, float by, float infl_block, float infl_safe,
                         const float (*alt)[2], int n_alt)
{
  if (!BACKUP_ON || route != NAV_ROUTE_MAIN || !bak_ok) return 0;
  nav_xbox_t xk = {1, bx, by, NAV_BOX_HALF + infl_block};
  if (remain_clear(P, i0, &xk) >= NAV_BOX_SOFT) return 0;
  for (int k = -1; k < n_alt; k++) { /* tâm ước lượng và mọi vị trí box có thể khác */
    float x = k < 0 ? bx : alt[k][0], y = k < 0 ? by : alt[k][1];
    nav_xbox_t xs = {1, x, y, NAV_BOX_HALF + infl_safe}, x0 = {1, x, y, NAV_BOX_HALF};
    if (plan_backup_clear(&xs) < NAV_BOX_HARD || plan_backup_clear(&x0) < NAV_BOX_SOFT) return 0;
  }
  return 1;
}

/* Lập nhánh né (port của sim._replan): phát hiện sớm thì tách từ quỹ đạo chính ở trước box, muộn thì tách
 * ngay trước vị trí xe. Không né được bằng đi tiến -> yêu cầu quỹ đạo cứu. */
static void do_detour(int late_only, int quiet)
{
  snap_t s = snapshot();
  if (s.state != NAV_RUN || s.mode != MODE_TRACK || s.seg_kind != SEG_FWD || s.in_recovery) return;
  det_est_t e = det_estimate(); /* box ngẫu nhiên (nếu đã thấy); box tĩnh đã sửa nằm sẵn trong map */
  float unc = det_uncertainty();
  const plan_t *base = &plans[s.a];
  plan_t *out = &plans[1 - s.a];
  plan_info_t info;
  uint32_t t0 = bg_clock_ms();
  planning_detour = 1;
  int r, exp_total = 0;
  if (!late_only && plan_kind[s.a] == PK_NOMINAL) {
    r = plan_detour(base, s.idx, e.valid, e.x, e.y, unc, STATIC_TRIG, 0, out, &info);
    if (r == PLAN_NOT_NEEDED) {
      planning_detour = 0;
      if (!quiet) ev(EV_NO_DETOUR, info.clear_box, 0, 0);
      return;
    }
    int now_idx = snapshot().idx - (s.idx - info.car_idx); /* ngắt sẽ kiểm tra lại lúc nhận kết quả */
    if (r == PLAN_OK && info.split_idx > now_idx + 2) {
      post(PEND_DETOUR, 1, 1 - s.a, info.split_idx, s.idx - info.car_idx, 0, &info, t0);
      planning_detour = 0;
      return;
    }
    exp_total = info.expanded;
    s = snapshot();
    if (stop_req || s.state != NAV_RUN) { /* KEY / lệnh dừng trong lúc lập: bỏ, không lập tiếp */
      planning_detour = 0;
      return;
    }
  }
  int margin = 8 + (int)(PLAN_MARGIN_MM / NAV_SAMPLE_MM);
  r = plan_detour(base, s.idx, e.valid, e.x, e.y, unc, STATIC_TRIG, s.idx + margin, out, &info);
  info.expanded += exp_total;
  if (r == PLAN_NOT_NEEDED) {
    if (!quiet) ev(EV_NO_DETOUR, info.clear_box, 1, 0);
  } else if (r == PLAN_OK) {
    post(PEND_DETOUR, 1, 1 - s.a, info.split_idx, s.idx - info.car_idx, 0, &info, t0);
  } else {
    ev(EV_DETOUR_FAIL, (float)info.expanded, (float)info.created, 0);
    /* Trên quỹ đạo phụ (box đã biết, chỉ có một box): không tìm được nhánh xa box hơn mà đường đang chạy vẫn cách box
     * thật (chưa phóng to) >= biên cứng -> chạy tiếp, không dừng lập quỹ đạo cứu. */
    nav_xbox_t x0 = {1, e.x, e.y, NAV_BOX_HALF};
    if (!(route == NAV_ROUTE_BACKUP && e.valid && remain_clear(base, s.idx, &x0) >= NAV_BOX_HARD)) need_recovery = 1;
  }
  planning_detour = 0;
}

/* Vật cản làm xe phanh khẩn cấp (điểm chạm M0 hx, hy; tia hướng ha). 2 = box ngẫu nhiên bộ phát hiện đã thấy (khớp
 * điểm chạm); 1 = box suy từ điểm chạm: mặt box ở đó, tâm sâu thêm nửa cạnh theo trục gần tia nhất, phóng to vì không
 * biết box lệch sang bên nào; 0 = box tĩnh của map (đã có trong mọi kiểm tra va chạm; o = box ngẫu nhiên nếu đã thấy). */
static int brake_obstacle(float hx, float hy, float ha, nav_xbox_t *o)
{
  det_est_t e = det_estimate();
  if (e.valid && fabsf(box_sdf(hx, hy, e.x, e.y, NAV_BOX_HALF)) < BRK_MATCH_MM) {
    *o = (nav_xbox_t){1, e.x, e.y, NAV_BOX_HALF + det_uncertainty()};
    return 2;
  }
  float fb = field_box(hx, hy);
  if (fb > -900.0f && fb < BRK_STATIC_MM) {
    *o = (nav_xbox_t){e.valid, e.x, e.y, NAV_BOX_HALF + det_uncertainty()};
    return 0;
  }
  float ca = cosf(ha), sa = sinf(ha);
  int ax = fabsf(ca) >= fabsf(sa);
  *o = (nav_xbox_t){1, hx + (ax ? copysignf(NAV_BOX_HALF, ca) : 0), hy + (ax ? 0 : copysignf(NAV_BOX_HALF, sa)),
                    NAV_BOX_HALF + BRK_INFLATE};
  return 1;
}

static int backup_near(nav_pose_t p)
{
  nav_pt_t q;
  for (int i = 0; traj_backup_pt(i, &q); i++)
    if (sqf(q.x - p.x) + sqf(q.y - p.y) < sqf(BRK_BAK_NEAR_MM)) return 1;
  return 0;
}

/* Sau phanh khẩn cấp: lùi theo đúng đường xe vừa đi BRK_REV_MM rồi vòng qua vật cản vào quỹ đạo phụ (vật cản không
 * phải box tĩnh, xe ở gần quỹ đạo phụ, quỹ đạo phụ thoáng vật cản hoặc đang đi chính nó), không được thì về quỹ đạo đang
 * đi. *bak = nên vào quỹ đạo phụ; *o = vật cản (cho các lần thử không lùi theo đường đã đi nếu ở đây hỏng). */
static int brake_plan(const plan_t *base, plan_t *out, plan_info_t *info, int *pr, int *bak, nav_xbox_t *o, int *src_out)
{
  static float h[HIST_N][2];
  int nh;
  NAV_CRIT_ENTER();
  nh = c.hist_n;
  memcpy(h, c.hist, sizeof h);
  NAV_CRIT_EXIT();
  int src = *src_out = brake_obstacle(req_bx, req_by, req_ba, o);
  *bak = BACKUP_ON && bak_ok && src > 0 && backup_near(req_pose) &&
         (route == NAV_ROUTE_BACKUP || plan_backup_clear(o) >= NAV_BOX_HARD);
  static const float INF_M0[] = {BRK_INFLATE, BRK_INFLATE_MIN};
  const int n_inf = src == 1 ? 2 : 1;
  int r = PLAN_FAIL, tgt = *bak ? 0 : 1, budget = BRK_BUDGET;
  for (; tgt < 2; tgt++) { /* 0 = quỹ đạo phụ, 1 = quỹ đạo đang đi */
    for (int a = 0; a < n_inf && r != PLAN_OK; a++) {
      nav_xbox_t xb = *o;
      if (src == 1) xb.half = NAV_BOX_HALF + INF_M0[a];
      plan_info_t one = {0};
      for (int w = 0; w < 2 && r != PLAN_OK && budget > 0; w++) {
        if (w && one.created < AS_NODES) break; /* chỉ lập lại "tham" hơn khi hết node */
        r = plan_brake((const float (*)[2])h, nh, BRK_REV_MM, req_pose, &xb, tgt ? base : NULL,
                       w ? 4.5f : NAV_RCV_H_WEIGHT, out, &one);
        if (r < 0) break; /* đường đã đi không dùng được để lùi theo */
        info->expanded += one.expanded, budget -= one.expanded;
        if (one.created > info->created) info->created = one.created;
      }
      if (r == PLAN_OK) *o = xb;
      if (r < 0) break;
    }
    if (r != PLAN_FAIL) break;
  }
  if (r != PLAN_OK) { /* các lần thử không lùi theo đường đã đi: box suy từ M0 phóng to ít (xe đang đứng sát nó) */
    o->half = NAV_BOX_HALF + (src == 1 ? BRK_INFLATE_MIN : 0);
    return PLAN_FAIL;
  }
  *pr = tgt == 0 ? PR_BACKUP_RCV : PR_NONE;
  return PLAN_OK;
}

static void handle_request(void)
{
  int kind = req_kind;
  snap_t s = snapshot();
  const plan_t *base = &plans[s.a];
  plan_t *out = &plans[1 - s.a];
  const plan_seg_t *bs = plan_base_seg(base);
  int idx = traj_nearest(&base->t, req_pose.x, req_pose.y, bs->i0, bs->i1 - bs->i0);
  det_est_t e = det_estimate();
  plan_info_t info = {0}, one = {0};
  uint32_t t0 = bg_clock_ms();
  /* A* hết bộ nhớ node (vùng hẹp sát box): lập lại NGAY với heuristic "tham" hơn (ít node hơn, đường dài hơn chút)
   * thay vì để ngắt hỏi lại đúng câu cũ (xe đứng yên, kết quả y hệt). Hỏng vì lý do khác thì không thử lại.
   * Biên cứng chỉ được nới (relax) khi chạy tiếp sau chỉnh xe: nới cả lúc cứu xe trong khi chạy làm đường cứu đi quá
   * sát box (mô phỏng: va chạm mới ở box 1450,50). */
  /* (Đã thử phóng to box lạ theo độ bất định như nhánh né: mô phỏng không tốt hơn - hoà trên 2 tập 330 + 258 lượt.) */
  static const float H_WEIGHT[] = {NAV_RCV_H_WEIGHT, 3.0f, 4.5f};
  int r = PLAN_FAIL, pr = PR_NONE;
  /* Box chắn quỹ đạo chính, quỹ đạo phụ thoáng: đường cứu nhập vào quỹ đạo phụ (đi vòng trong hành lang hẹp quanh box
   * để về quỹ đạo chính chậm hơn nhiều). Không được thì cứu về quỹ đạo chính như cũ. */
  /* box: bộ phát hiện chính, chưa có thì box thấy từ xa (phóng to vì ước lượng thô) */
  const int far = !e.valid && hint_valid && route == NAV_ROUTE_MAIN;
  float bx = far ? hint_x : e.x, by = far ? hint_y : e.y, b_inf = far ? HINT_INFLATE : 0;
  int has = e.valid; /* box cho quỹ đạo cứu về quỹ đạo đang đi (pass 1) */
  float rx = e.x, ry = e.y, r_inf = 0;
  int to_bak = kind == REQ_RECOVERY &&
               (e.valid ? backup_better(base, idx, e.x, e.y, det_uncertainty(), det_uncertainty(), 0, 0)
                        : far && backup_better(base, idx, bx, by, HINT_BLOCK_INFLATE, HINT_INFLATE,
                                               (const float (*)[2])hint_c, hint_nc));
  const int brake = kind == REQ_RECOVERY && req_brake;
  int src = 0, rev = 0;
  nav_xbox_t o = {0};
  if (brake) { /* phanh khẩn cấp: lùi theo đường vừa đi rồi vào quỹ đạo phụ */
    r = brake_plan(base, out, &info, &pr, &to_bak, &o, &src);
    if (r == PLAN_OK) rev = 1;
    else if (o.on) { /* không lùi theo được: quỹ đạo cứu như cũ nhưng biết vật cản ở chỗ phanh */
      bx = rx = o.x, by = ry = o.y, b_inf = r_inf = o.half - NAV_BOX_HALF;
      has = 1;
    }
  }
  for (int pass = to_bak ? 0 : 1; pass < 2 && r != PLAN_OK; pass++) {
    for (unsigned a = 0; a < sizeof H_WEIGHT / sizeof H_WEIGHT[0]; a++) {
      if (a && (stop_req || one.created < AS_NODES)) break;
      r = pass == 0 ? plan_recovery_backup(bx, by, b_inf, req_pose, H_WEIGHT[a], out, &one)
                    : plan_recovery(base, idx, has, rx, ry, r_inf, req_pose, H_WEIGHT[a], kind == REQ_RESUME,
                                    route == NAV_ROUTE_BACKUP, out, &one);
      info.expanded += one.expanded;
      if (one.created > info.created) info.created = one.created;
      if (r == PLAN_OK) break;
    }
    if (r == PLAN_OK && pass == 0) pr = PR_BACKUP_RCV;
  }
  if (brake && r == PLAN_OK) {
    if (src > 0) planned_valid = 1, planned_x = o.x, planned_y = o.y; /* đã lập theo vật cản này */
    ev(EV_BRAKE_RCV, rev ? out->t.p[out->seg[0].i1 - 1].s : 0, (float)(pr == PR_BACKUP_RCV), (float)src);
  }
  post_route(kind == REQ_RESUME ? PEND_RESUME : PEND_RECOVERY, r == PLAN_OK, 1 - s.a, 0, 0, idx, &info, t0, pr);
  req_kind = REQ_NONE;
}

static int try_route(float bx, float by, float infl_block, float infl, const float (*alt)[2], int n_alt)
{
  if (!BACKUP_ON || route != NAV_ROUTE_MAIN || !bak_ok) return 0;
  snap_t s = snapshot();
  if (s.state != NAV_RUN || s.mode != MODE_TRACK || s.seg_kind != SEG_FWD || s.in_recovery) return 0;
  const plan_t *base = &plans[s.a];
  if (s.seg != base_seg_index(base)) return 0;
  if (route_fail_valid && hypotf(bx - route_fail_x, by - route_fail_y) <= NAV_DET_REPLAN_SHIFT) return 0;
  if (!backup_better(base, s.idx + 5, bx, by, infl_block, infl, alt, n_alt)) return 0;
  nav_xbox_t xb = {1, bx, by, NAV_BOX_HALF + infl};
  plan_t *out = &plans[1 - s.a];
  plan_info_t info = {0};
  uint32_t t0 = bg_clock_ms();
  const int br = traj_backup_branch();
  if (plan_kind[s.a] == PK_NOMINAL && base->nseg == 1 && s.idx < br - ROUTE_PREFIX_MARGIN &&
      plan_switch_prefix(base, &xb, out) == PLAN_OK) {
    info.split_idx = br;
    post_route(PEND_DETOUR, 1, 1 - s.a, br, 0, 0, &info, t0, PR_BACKUP_PREFIX);
    route_fail_valid = 0;
    return 1;
  }
  planning_detour = 1; /* ngắt giảm tốc còn PLAN_V_CAP trong lúc lập */
  int margin = 8 + (int)(PLAN_MARGIN_MM / NAV_SAMPLE_MM);
  int r = plan_switch_astar(base, s.idx, &xb, s.idx + margin, out, &info);
  if (r == PLAN_OK && !stop_req) {
    post_route(PEND_DETOUR, 1, 1 - s.a, info.split_idx, s.idx - info.car_idx, 0, &info, t0, PR_BACKUP_ASTAR);
    route_fail_valid = 0;
  } else {
    route_fail_valid = 1, route_fail_x = bx, route_fail_y = by;
  }
  planning_detour = 0;
  return r == PLAN_OK ? 1 : -1;
}

/* Tâm box ứng viên dọc cung đo của h: điểm chạm p nằm trên mặt box quay về phía cảm biến - chạm góc (tâm = p + nửa cạnh
 * theo cả x, y), mặt đứng (chỉ theo x) hoặc mặt ngang (chỉ theo y) - và box đặt được ở đó. Trả về số tâm;
 * -1 nếu số đo giải thích được bằng map box tĩnh: không ngắn hơn hẳn khoảng cách mong đợi (tia ngắn nhất tới box tĩnh
 * trong nón thật của cảm biến + sai số hướng). */
static float hint_pos_m = 15.0f; /* mm: box tĩnh phóng to theo sai số vị trí EKF (hint_add cập nhật) */
static int hint_cands(const hint_t *h, float c[HINT_ARC_MAX][2])
{
  const float r = h->r, half = NAV_TOF_FOV / 2 + HINT_CONE_MARGIN;
  float e = NAV_TOF_MAX_MM;
  for (int k = 0; k < HINT_EXP_RAYS; k++) {
    float a = h->sa - half + 2 * half * k / (HINT_EXP_RAYS - 1);
    for (int b = 0; b < NAV_BOX_N; b++) {
      /* phóng to box tĩnh theo sai số vị trí: tia sượt góc box ở mép nón rất nhạy với vài mm lệch vị trí (đã gặp: lệch
       * 13 mm -> tia dự đoán trượt góc box 15, khoảng cách mong đợi nhảy 250 -> 470 mm, báo nhầm vật lạ) */
      float t = tof_ray_box(h->sx, h->sy, a, g_boxes[b][0], g_boxes[b][1], NAV_BOX_HALF + hint_pos_m);
      if (t >= 0 && t < e) e = t;
    }
  }
  if (r > e - fmaxf(HINT_GAP_MM, 3.0f * (NAV_TOF_SIGMA_REL * r + NAV_TOF_SIGMA_MM) + 10.0f)) return -1; /* > 3 sigma */
  int n = 0;
  for (int k = 0; k < HINT_ARC_PTS; k++) {
    float a = -half + k * HINT_ARC_STEP;
    if (a > half + 1e-4f) break;
    float dx = cosf(h->sa + a), dy = sinf(h->sa + a), px = h->sx + r * dx, py = h->sy + r * dy;
    const float ox = dx >= 0 ? NAV_BOX_HALF : -NAV_BOX_HALF, oy = dy >= 0 ? NAV_BOX_HALF : -NAV_BOX_HALF;
    const float off[3][2] = {{ox, oy}, {ox, 0}, {0, oy}};
    for (int m = 0; m < 3; m++) {
      float bx = px + off[m][0], by = py + off[m][1];
      if (rbox_fits(bx, by)) c[n][0] = bx, c[n][1] = by, n++;
    }
  }
  return n;
}

/* Gom số đo thấy từ xa: mỗi số đo cho một cung tâm ứng viên; tâm box là chỗ nhiều cung (số đo khác nhau, nhìn từ các
 * chỗ khác nhau) gặp nhau nhất. 1 = có ước lượng mới (lần đầu, hoặc tâm dời > HINT_MOVE_MM). */
static int hint_add(const detq_t *q)
{
  static float cn[HINT_ARC_MAX][2], co[HINT_ARC_MAX][2];
  hint_t h = {q->sx, q->sy, q->sa, q->r, q->t};
  {
    NAV_CRIT_ENTER();
    float sxy = sqrtf(ekf.P[0][0] + ekf.P[1][1]);
    NAV_CRIT_EXIT();
    hint_pos_m = clampf(2.0f * sxy, HINT_POS_M_MIN, HINT_POS_M_MAX);
  }
  int nn = hint_cands(&h, cn);
  if (nn <= 0) return 0;
  int w = 0;
  for (int k = 0; k < hint_n; k++)
    if (q->t - hints[k].t < HINT_WIN_S) hints[w++] = hints[k];
  hint_n = w;
  if (hint_n == HINT_N) memmove(hints, hints + 1, sizeof(hint_t) * --hint_n);
  hints[hint_n++] = h;
  /* bỏ phiếu tốn ~1-2 ms trên xe: đã có ước lượng thì tối đa mỗi HINT_VOTE_S một lần (số đo vẫn được giữ) */
  static float t_vote = -1e9f;
  if (hint_valid && q->t - t_vote < HINT_VOTE_S) return 0;
  t_vote = q->t;
  /* phiếu cho từng tâm ứng viên của số đo mới: mỗi số đo khác có ứng viên gần nó (<= HINT_VOTE_MM) góp một phiếu */
  static int vote[HINT_ARC_MAX];
  static float sx_[HINT_ARC_MAX], sy_[HINT_ARC_MAX], x0[HINT_ARC_MAX], x1[HINT_ARC_MAX], y0[HINT_ARC_MAX],
      y1[HINT_ARC_MAX];
  for (int i = 0; i < nn; i++)
    vote[i] = 1, sx_[i] = cn[i][0], sy_[i] = cn[i][1], x0[i] = x1[i] = h.sx, y0[i] = y1[i] = h.sy;
  for (int k = 0; k < hint_n - 1; k++) {
    int no = hint_cands(&hints[k], co);
    for (int i = 0; i < nn; i++) {
      float bd = HINT_VOTE_MM * HINT_VOTE_MM;
      int bj = -1;
      for (int j = 0; j < no; j++) {
        float d = sqf(co[j][0] - cn[i][0]) + sqf(co[j][1] - cn[i][1]);
        if (d < bd) bd = d, bj = j;
      }
      if (bj < 0) continue;
      vote[i]++, sx_[i] += co[bj][0], sy_[i] += co[bj][1];
      x0[i] = fminf(x0[i], hints[k].sx), x1[i] = fmaxf(x1[i], hints[k].sx);
      y0[i] = fminf(y0[i], hints[k].sy), y1[i] = fmaxf(y1[i], hints[k].sy);
    }
  }
  int vmax = 0;
  for (int i = 0; i < nn; i++)
    if (vote[i] >= HINT_MIN && fmaxf(x1[i] - x0[i], y1[i] - y0[i]) >= 20.0f && vote[i] > vmax) /* nhìn từ >= 2 chỗ */
      vmax = vote[i];
  if (!vmax) return 0;
  /* mọi ứng viên được nhiều phiếu nhất: các vị trí box có thể; tâm ước lượng = trung bình */
  int nc = 0;
  float mx = 0, my = 0;
  for (int i = 0; i < nn; i++) {
    if (vote[i] != vmax || fmaxf(x1[i] - x0[i], y1[i] - y0[i]) < 20.0f) continue;
    hint_c[nc][0] = sx_[i] / vote[i], hint_c[nc][1] = sy_[i] / vote[i];
    mx += hint_c[nc][0], my += hint_c[nc][1], nc++;
  }
  mx /= nc, my /= nc;
  if (hint_valid && hypotf(mx - hint_x, my - hint_y) <= HINT_MOVE_MM && nc == hint_nc) return 0;
  hint_valid = 1, hint_x = mx, hint_y = my, hint_nc = nc;
  return 1;
}

/* Box đã biết (bộ phát hiện chính), xe đã qua box và đường còn lại thoáng (>= biên mềm): chỉ còn một box ngẫu nhiên
 * nên phía trước không còn gì lạ - chạy v_fast mọi nơi (giới hạn gia tốc ngang trong cua, M0 vẫn chốt như đoạn thoáng).
 * Chỉ lượt thi. */
static void maybe_boost(void)
{
  if (!BACKUP_ON || run_scan || prof_vfast <= prof_vmax + 0.01f || now_ms - boost_last < BOOST_PERIOD_MS) return;
  boost_last = now_ms;
  det_est_t e = det_estimate();
  if (!e.valid) return;
  float sig2;
  NAV_CRIT_ENTER();
  sig2 = ekf.P[0][0] + ekf.P[1][1];
  NAV_CRIT_EXIT();
  if (sig2 > BOOST_SIGMA_MAX * BOOST_SIGMA_MAX) return;
  snap_t s = snapshot();
  if (s.state != NAV_RUN || s.mode != MODE_TRACK || s.seg_kind != SEG_FWD || s.in_recovery || plan_fast[s.a]) return;
  const plan_t *P = &plans[s.a];
  const plan_seg_t *bs = plan_base_seg(P);
  if (s.seg != base_seg_index(P)) return;
  /* tuyến chính: chỉ sau khi đã qua box; quỹ đạo phụ đã được chọn vì không vướng box */
  if (route == NAV_ROUTE_MAIN && traj_nearest(&P->t, e.x, e.y, bs->i0, bs->i1 - bs->i0) > s.idx) return;
  nav_xbox_t xb = {1, e.x, e.y, NAV_BOX_HALF + det_uncertainty()};
  if (remain_clear(P, s.idx, &xb) < NAV_BOX_SOFT) return;
  plan_t *out = &plans[1 - s.a];
  memcpy(out, P, sizeof *out);
  plan_profile_fast(out, &xb);
  plan_info_t info = {0};
  post_route(PEND_DETOUR, 1, 1 - s.a, out->t.n, 0, 0, &info, bg_clock_ms(), PR_FAST);
}

static void on_box(int kind)
{
  det_est_t e = det_estimate();
  ev(kind == DET_NEW ? EV_BOX_NEW : EV_BOX_UPDATE, e.x, e.y, e.spread);
  float shift = planned_valid ? hypotf(e.x - planned_x, e.y - planned_y) : NAV_INF;
  if (shift <= NAV_DET_REPLAN_SHIFT) return;
  snap_t s = snapshot();
  if (s.state != NAV_RUN) return;
  if (NAV_RCV_ENABLE && (s.in_recovery || s.mode == MODE_SPIN)) { /* đang cứu: lập lại quỹ đạo cứu */
    planned_valid = 1, planned_x = e.x, planned_y = e.y;
    rerecover = 1;
    return;
  }
  if (try_route(e.x, e.y, det_uncertainty(), det_uncertainty(), 0, 0) > 0) { /* chắn quỹ đạo chính, phụ thoáng: đổi tuyến */
    planned_valid = 1, planned_x = e.x, planned_y = e.y;
    retries = 0;
    return;
  }
  const plan_t *P = &plans[s.a];
  const plan_seg_t *bs = plan_base_seg(P);
  int j_box = traj_nearest(&P->t, e.x, e.y, bs->i0, bs->i1 - bs->i0);
  if (s.mode == MODE_TRACK && s.seg_kind == SEG_FWD && j_box > s.idx) {
    planned_valid = 1, planned_x = e.x, planned_y = e.y;
    retries = 0;
    do_detour(0, 0);
  }
}

/* Box thấy từ xa (chưa đủ số đo cho bộ phát hiện chính): quyết định tuyến ngay. */
static void on_hint(void)
{
  ev(EV_BOX_FAR, hint_x, hint_y, (float)route);
  /* Không nối đi tiến được (box đã gần): dừng NGAY rồi lập quỹ đạo cứu vào quỹ đạo phụ theo vị trí thấy từ xa, không
   * chạy tiếp tới sát box chờ bộ phát hiện chính (handle_request). */
  const float (*alt)[2] = (const float (*)[2])hint_c;
  if (try_route(hint_x, hint_y, HINT_BLOCK_INFLATE, HINT_INFLATE, alt, hint_nc) >= 0) return;
  route_fail_valid = 0; /* thử lại ngay với box phóng to ít hơn (A* thường hỏng vì phần phóng to của ước lượng thô) */
  if (try_route(hint_x, hint_y, HINT_BLOCK_INFLATE, HINT_INFLATE_MIN, alt, hint_nc) < 0) need_recovery = 1;
}

/* Box tĩnh đặt lệch map (mapfix.h): sửa map, rồi né nếu quỹ đạo phía trước giờ đi quá sát box đó. */
static void map_watch(void)
{
  det_est_t e = det_estimate();
  while (mapq_r != mapq_w) {
    mapq_t q = mapq[mapq_r % MAPQ_N];
    NAV_BARRIER();
    mapq_r++;
    /* điểm chạm gần box ngẫu nhiên đã biết, hoặc vật lạ trong ô 4/5 (box ngẫu nhiên chưa nhận ra): không phải bằng
     * chứng box tĩnh lệch (không thì box tĩnh bị "kéo" về phía box ngẫu nhiên) */
    float px = q.sx + q.r * cosf(q.sa), py = q.sy + q.r * sinf(q.sa);
    if (e.valid && fabsf(px - e.x) < 2.4f * NAV_BOX_HALF && fabsf(py - e.y) < 2.4f * NAV_BOX_HALF) continue;
    if (q.odd && in_rtiles(px, py)) continue;
    mapfix_add(q.sx, q.sy, q.sa, q.r, q.box);
  }
  if (now_ms - mapfix_last < MAPFIX_PERIOD_MS) return;
  mapfix_last = now_ms;
  int b;
  float x, y;
  if (!mapfix_check(&b, &x, &y) || !map_set_box(b, x, y)) return;
  map_dirty = 1;
  ev(EV_MAPFIX, (float)(b + 1), x, y);
  snap_t s = snapshot();
  if (s.state != NAV_RUN) return;
  if (NAV_RCV_ENABLE && (s.in_recovery || s.mode == MODE_SPIN)) { /* đang cứu: lập lại quỹ đạo cứu với map mới */
    rerecover = 1;
    return;
  }
  if (s.mode == MODE_TRACK && s.seg_kind == SEG_FWD) do_detour(0, 1); /* HALT: lần lập quỹ đạo cứu tới dùng map mới */
}

/* Đang dừng để chỉnh xe: xe đứng yên trên sân thì tự định vị lại bằng ToF (kết quả hiển thị bằng LED). */
static void reloc_update(void)
{
  if (now_ms - rl_last < RELOC_PERIOD_MS) return;
  rl_last = now_ms;
  float r[NAV_TOF_N];
  int n = 0, k_hint, moving;
  {
    NAV_CRIT_ENTER();
    for (int i = 0; i < NAV_TOF_N; i++) {
      int fresh = now_ms - rl_t[i] < RELOC_FRESH_MS;
      r[i] = fresh ? rl_r[i] : -2.0f;
      n += fresh;
    }
    k_hint = course_last_line();
    moving = fabsf(vl_est) > STILL_MMS || fabsf(vr_est) > STILL_MMS;
    NAV_CRIT_EXIT();
  }
  if (n < 3 || moving) { /* đang bị nhấc / thiếu số đo */
    rl_res.ok = 0;
    return;
  }
  det_est_t e = det_estimate();
  nav_xbox_t xb = {e.valid, e.x, e.y, NAV_BOX_HALF};
  reloc_t res = reloc_solve(r, k_hint, &xb);
  {
    NAV_CRIT_ENTER();
    rl_res = res;
    NAV_CRIT_EXIT();
  }
}

void nav_background(void)
{
  if (c.state == NAV_PAUSED) {
    reloc_update();
    return;
  }
  if (stop_req) return; /* có lệnh dừng chờ nav_key: không lập đường mới */
  if (pend_kind != PEND_NONE) return; /* chờ ngắt nhận kết quả trước */
  if (req_kind != REQ_NONE) {
    handle_request();
    return;
  }
  if (detour_retry) {
    detour_retry = 0;
    if (retries++ < DETOUR_RETRY_MAX) do_detour(1, 0);
    else need_recovery = 1;
    return;
  }
  if (route_retry) { /* chuyển tuyến đến muộn (xe đã qua điểm tách): lập lại từ vị trí hiện tại */
    route_retry = 0;
    det_est_t e = det_estimate();
    int ok = retries++ < DETOUR_RETRY_MAX &&
             (e.valid ? try_route(e.x, e.y, det_uncertainty(), det_uncertainty(), 0, 0) > 0
                      : hint_valid && try_route(hint_x, hint_y, HINT_BLOCK_INFLATE, HINT_INFLATE,
                                                (const float (*)[2])hint_c, hint_nc) > 0);
    if (!ok && e.valid) do_detour(1, 0);
    return;
  }
  /* Số đo bất thường -> khớp box (bộ phát hiện chính, < NAV_DET_MAX_RANGE); số đo trỏ vào ô 4/5 mà map không giải
   * thích được -> nhận box từ xa (khi bộ phát hiện chính chưa thấy box). Mỗi lần gọi xử lý vài số đo. */
  for (int n = 0; n < 4 && detq_r != detq_w; n++) {
    detq_t q = detq[detq_r % DETQ_N];
    NAV_BARRIER();
    detq_r++;
    int kind = q.odd && !BLIND ? det_add(q.sx, q.sy, q.sa, q.r, q.t) : DET_NONE;
    if (kind != DET_NONE) on_box(kind);
    else if (!BLIND && BACKUP_ON && bak_ok && route == NAV_ROUTE_MAIN && !det_estimate().valid && hint_add(&q))
      on_hint(); /* tuyến chính, chưa quyết định: thấy box từ xa thì quyết định tuyến ngay */
    if (pend_kind != PEND_NONE || stop_req) return;
  }
  map_watch();
  if (pend_kind == PEND_NONE && !stop_req) maybe_boost();
}

void nav_get_status(nav_status_t *s)
{
  NAV_CRIT_ENTER();
  s->state = c.state, s->mode = c.mode, s->seg_kind = plans[act].seg[c.seg].kind;
  s->t = c.t;
  s->pose = ekf_pose(&ekf);
  s->sigma_xy = sqrtf(ekf.P[0][0] + ekf.P[1][1]);
  s->v = c.v_cmd, s->idx = c.idx, s->line = course_last_line();
  s->braking = c.stopped_front, s->in_recovery = c.in_recovery, s->n_recoveries = c.n_recoveries;
  s->planning = planning_detour || req_kind != REQ_NONE;
  s->t_finish = c.t_finish;
  s->ekf_acc = c.ekf_acc, s->ekf_rej = c.ekf_rej;
  s->run_scan = run_scan, s->vmax = prof_vmax, s->vfast = prof_vfast;
  s->odo_k = ekf.x[EKF_KS], s->gyro_k = ekf.x[EKF_KG];
  s->odo_k_sd = sqrtf(ekf.P[EKF_KS][EKF_KS]), s->gyro_k_sd = sqrtf(ekf.P[EKF_KG][EKF_KG]);
  s->route = route;
  s->reloc_ok = rl_res.ok && rl_res.confident;
  s->pause_line = s->reloc_ok ? rl_res.line : course_last_line();
  NAV_CRIT_EXIT();
  det_est_t e = det_estimate();
  s->box_valid = e.valid, s->box_x = e.x, s->box_y = e.y, s->box_spread = e.spread;
}
