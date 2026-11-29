/* Điều hướng lượt thi tự động: bám quỹ đạo lập sẵn, định vị EKF, phát hiện và né box ngẫu nhiên, cứu xe
 * khi kẹt, dừng / chạy tiếp khi chỉnh xe.
 *
 * Chia hai tầng:
 *   nav_tick()       - gọi trong ngắt 1 kHz: odometry + EKF, xử lý số đo ToF, bám quỹ đạo (200 Hz),
 *                      phanh khẩn cấp, máy trạng thái. Không bao giờ chạy lâu.
 *   nav_background() - gọi liên tục ở vòng lặp chính: khớp vị trí box, lập nhánh né / quỹ đạo cứu
 *                      (Hybrid A*, có thể mất vài trăm ms). Kết quả được nav_tick() nhận ở nhịp kế tiếp.
 *
 * Trạng thái lượt chạy: READY (chờ KEY) -> RUN -> FINISHED. Trong RUN bấm KEY -> PAUSED (động cơ tắt, nhấc xe
 * đặt sát sau vạch chia phần vừa qua). Trong PAUSED xe liên tục tự định vị bằng ToF (reloc.h).
 * Bấm KEY -> chạy tiếp từ vị trí tự định vị; giữ KEY (long_press) -> chạy tiếp từ vạch xe tự đếm + pose
 * trong bảng chỉnh xe (khi tự định vị báo sai). */
#ifndef NAV_H
#define NAV_H

#include "nav_types.h"

typedef struct {
  int32_t enc_l, enc_r; /* xung encoder tích luỹ (chiều tiến = tăng) */
  float yaw;            /* rad, góc tích phân từ gyro (dương = quay trái) */
  int imu_ok;           /* 0 = không có gyro: dùng chênh lệch encoder */
} nav_sense_t;

typedef struct {
  float v_l, v_r; /* mm/s vận tốc đặt cho bánh trái / phải */
  int drive;      /* 1 = điều khiển bánh theo v_l, v_r; 0 = tắt động cơ */
} nav_cmd_t;

typedef enum { NAV_READY = 0, NAV_RUN, NAV_PAUSED, NAV_FINISHED, NAV_STUCK } nav_state_t;
typedef enum { MODE_TRACK = 0, MODE_SPIN, MODE_HALT } nav_mode_t;
/* Tuyến đang theo: quỹ đạo chính, hoặc quỹ đạo phụ (vòng trên box 14, xuống bên phải box 15/16) khi box ngẫu nhiên
 * chắn quỹ đạo chính. */
enum { NAV_ROUTE_MAIN = 0, NAV_ROUTE_BACKUP };

typedef struct {
  nav_state_t state;
  nav_mode_t mode;
  int seg_kind;          /* SEG_FWD / SEG_REV / SEG_SPIN */
  float t;               /* s từ lúc bấm chạy */
  nav_pose_t pose;       /* pose ước lượng */
  float sigma_xy;        /* độ bất định vị trí (mm) */
  float v;               /* m/s vận tốc đặt */
  int idx, line;         /* chỉ số điểm quỹ đạo đang bám, vạch chia phần cuối đã qua */
  int braking, in_recovery, n_recoveries, planning;
  int box_valid;
  float box_x, box_y, box_spread;
  float t_finish;
  uint32_t ekf_acc, ekf_rej;
  int pause_line;        /* PAUSED: vạch sẽ dùng khi chạy tiếp (tự định vị nếu chắc chắn, không thì vạch tự đếm) */
  int reloc_ok;          /* PAUSED: 1 = tự định vị chắc chắn */
  int run_scan;          /* 1 = lượt quét map (nav_set_profile), 0 = lượt thi */
  float vmax, vfast;     /* m/s v_max / v đoạn thoáng của lượt */
  float odo_k, gyro_k;   /* hệ số quãng đường / gyro EKF đã học (1 = khớp thông số khai báo) */
  float odo_k_sd, gyro_k_sd;
  int route;             /* NAV_ROUTE_MAIN / NAV_ROUTE_BACKUP */
} nav_status_t;

/* Khung quét (lượt quét map): vị trí EKF lúc lấy khung + số đo ToF mới nhất của từng cảm biến.
 * r: mm đã hiệu chuẩn; -1 = ngoài tầm; -2 = không có số đo mới từ khung trước. age2: tuổi số đo (2 ms / đơn vị). */
#define NAV_SCAN_MAX 256
typedef struct {
  uint16_t t10;     /* thời gian từ lúc bắt đầu chạy, 10 ms / đơn vị */
  int16_t x, y, th; /* mm, mm, mrad */
  int16_t r[5];
  uint8_t age2[5];
} nav_scan_frame_t;

/* Sự kiện để ghi log (in ở vòng lặp chính, không in trong ngắt) */
enum {
  EV_START = 1, EV_LINE, EV_BOX_NEW, EV_BOX_UPDATE, EV_DETOUR, EV_DETOUR_LATE, EV_DETOUR_FAIL, EV_NO_DETOUR,
  EV_BRAKE, EV_BRAKE_CLEAR, EV_HALT, EV_RECOVERY, EV_RECOVERY_FAIL, EV_REJOIN, EV_PAUSE, EV_RESUME, EV_FINISH,
  EV_STUCK, EV_CROSS_FINISH, EV_RESET, EV_MAPFIX,
  EV_BACKUP,  /* đã chuyển sang quỹ đạo phụ: a = điểm tách, b = chỉ số xe, c = 0 ghép sẵn / 1 nối bằng A* / 2 đường cứu */
  EV_FAST,    /* box đã biết và đã qua, đường còn lại thoáng: chạy v_fast. a = chỉ số xe, b = số điểm */
  EV_BOX_FAR, /* thấy box ngẫu nhiên từ xa (chưa đủ số đo cho bộ phát hiện chính): a, b = tâm ước lượng, c = tuyến */
  EV_BRAKE_RCV /* sau phanh khẩn cấp đã lập đường: a = mm lùi theo đường vừa đi (0 = không lùi theo được), b = 1 vào quỹ
                * đạo phụ / 0 về quỹ đạo đang đi, c = vật cản: 0 box tĩnh, 1 suy từ điểm chạm M0, 2 box đã phát hiện */
};
typedef struct {
  uint32_t t_ms;
  uint8_t code;
  float a, b, c;
} nav_event_t;

/* mm_per_count: quãng đường mỗi xung; track_mm: khoảng cách 2 bánh; wheel_vmax: m/s tối đa mỗi bánh. */
void nav_init(float mm_per_count, float track_mm, float wheel_vmax);
void nav_tick(const nav_sense_t *in, nav_cmd_t *out); /* 1 kHz */
void nav_tof(int i, float mm);                        /* số đo mới của ToF i (mm đã hiệu chuẩn, <= 0: ngoài tầm) */
/* Nút KEY: bấm (0) hoặc giữ ~1 s (1). Gọi ở vòng lặp chính (cùng tầng với nav_background), KHÔNG gọi trong ngắt:
 * chuyển trạng thái đụng tới quỹ đạo / bộ phát hiện box mà tầng nền có thể đang dùng. */
void nav_key(int long_press);
/* Gọi được trong ngắt: đang RUN thì tắt động cơ ngay ở nhịp nav_tick kế tiếp và giữ nguyên máy trạng thái tới khi
 * nav_key() được gọi (vòng lặp chính có thể đang bận lập đường vài trăm ms). Trạng thái khác: không làm gì. */
void nav_stop_now(void);
/* Về READY từ BẤT KỲ trạng thái nào (gọi ở vòng lặp chính, như nav_key): tắt động cơ, xoá lượt đang chạy, box ngẫu
 * nhiên đã thấy, khung quét đã ghi; vị trí về điểm xuất phát. GIỮ hệ số quãng / gyro EKF đã học và lượt / tốc độ
 * đang chọn. Sự kiện RESET (a = trạng thái trước đó). */
void nav_reset(void);
nav_state_t nav_state(void);                          /* gọi được trong ngắt */
uint32_t nav_time_ms(void);                           /* đồng hồ của nav (ms từ nav_init), cùng mốc với sự kiện */
/* Chọn lượt (chỉ khi READY, gọi ở vòng lặp chính): scan = 1 lượt quét map, 0 lượt thi; vmax m/s cho quỹ đạo chính,
 * nhánh né và quỹ đạo cứu; vfast m/s ở đoạn thoáng (thân xe cách xa box) khi M0 thấy phía trước trống - chỉ lượt
 * thi, kẹp trong [vmax, tốc độ bánh tối đa]. Trả về thời gian ước tính (s) của quỹ đạo chính (tới lúc dừng hẳn),
 * -1 nếu không ở READY. Lượt quét ghi khung quét (nav_scan_*) suốt lúc chạy.
 * Mặc định sau nav_init: thi, NAV_V_MAX, nav_default_vfast(). */
float nav_set_profile(int scan, float vmax, float vfast);
float nav_default_vmax(void);                         /* v_max quỹ đạo lập sẵn (config.json) */
float nav_default_vfast(void);                        /* v đoạn thoáng mặc định (0,8, không quá tốc độ bánh) */
/* ---- Map đo được (lượt quét): vị trí box tĩnh thật + quỹ đạo chính lập lại theo nó. Chỉ khi READY, vòng lặp chính.
 * Mọi thứ dùng box tĩnh (EKF, phát hiện box, nhánh né / quỹ đạo cứu, tự định vị) theo map này. ---- */
typedef struct {
  int result;          /* lần lập lại gần nhất: 1 đạt (khoảng trống cứng), 2 chưa đạt nhưng tốt hơn bản cũ (đã dùng),
                        * 0 không lập được (giữ quỹ đạo cũ), -1 chưa lập */
  int moved;           /* số box khác map chuẩn */
  int custom;          /* 1 = đang chạy quỹ đạo lập lại (không phải bản lập sẵn) */
  float clear_box, clear_wall; /* khoảng trống nhỏ nhất của quỹ đạo đang dùng theo map đang dùng (mm) */
  float clear_box_old; /* của quỹ đạo lập sẵn theo map đang dùng (để so) */
  float dev_max;       /* lệch xa nhất so với quỹ đạo lập sẵn (mm) */
  float t_est;         /* thời gian ước tính của lượt đang chọn (s) */
  int backup;          /* 1 = quỹ đạo phụ dùng được với map đang dùng (lập lại theo map nếu map khác chuẩn) */
} nav_map_info_t;
int nav_map_set_box(int id, float x, float y);              /* id 1..17; 1 = được (lệch <= 120 mm, không chồng box) */
int nav_map_replan(float soft_gain, nav_map_info_t *info);  /* lập lại quỹ đạo chính; trả về info.result */
void nav_map_reset(void);                                   /* về map chuẩn + quỹ đạo lập sẵn */
void nav_map_status(nav_map_info_t *info);
/* 1 = trong lượt vừa chạy xe đã tự sửa vị trí box tĩnh (thấy box đặt lệch map, sự kiện MAPFIX) mà quỹ đạo chính
 * chưa lập lại: bên gọi nên gọi nav_map_replan khi xe về READY (trước lượt sau). */
int nav_map_dirty(void);
int nav_nominal_xy(int i, float *x, float *y);              /* điểm i (mỗi 10 mm) của quỹ đạo chính đang dùng */
int nav_backup_xy(int i, float *x, float *y);               /* điểm i của quỹ đạo phụ đang dùng; 0 = hết */

/* Khoảng cách ToF i mong đợi (mm) khi xe đặt đúng vị trí xuất phát, theo map chuẩn (tia ngắn nhất trong nón);
 * < 0: không thấy box nào. Dùng để kiểm tra cảm biến / chỗ đặt xe trước khi chạy. */
float nav_start_tof_expected(int i);
int nav_scan_count(void);                             /* số khung quét đã ghi trong lượt quét gần nhất */
int nav_scan_get(int seq, nav_scan_frame_t *f);       /* 1 = có khung seq (0 .. count-1) */
void nav_background(void);
void nav_get_status(nav_status_t *s);
int nav_pop_event(nav_event_t *e);                    /* 1 = có sự kiện */
const char *nav_event_name(int code);

#ifdef NAV_HOST
void nav_host_set_latency_scale(float k); /* mô phỏng: kết quả lập đường đến muộn k lần thời gian tính trên PC */
/* mô phỏng, tất định: kết quả đến muộn (ms_detour hoặc ms_recovery) + ms_per_exp * (số node A* đã mở). */
void nav_host_set_latency_model(float ms_detour, float ms_recovery, float ms_per_exp);
/* kiểm thử trực tiếp (lib/nav/nav_host.c) */
int nav_host_test_plan(int recovery, float x, float y, float th, int has_box, float bx, float by, float inflate,
                       int *expanded, int *created, int *nseg);
int nav_host_reloc(const float *r, int k_hint, int has_box, float bx, float by, float *x, float *y, float *th,
                   int *line, float *margin);
#endif

#endif /* NAV_H */
