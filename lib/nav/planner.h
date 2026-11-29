/* Lập quỹ đạo trên xe (chạy ở vòng lặp nền, không phải trong ngắt):
 *   plan_detour  : nhánh né box ngẫu nhiên - tách khỏi quỹ đạo đang bám trước box, nhập lại sau box
 *                  (chỉ đi tiến). Hybrid A* -> làm mượt -> spline -> profile vận tốc.
 *   plan_recovery: quỹ đạo cứu khi kẹt - được lùi và xoay tại chỗ, từ pose hiện tại về lại quỹ đạo sau box
 *                  (hoặc đi thẳng qua vạch đích). Kết quả là chuỗi đoạn xoay / lùi / tiến.
 * Một "plan" gồm các điểm quỹ đạo và danh sách đoạn; đoạn TIẾN cuối cùng luôn đi tới cuối quỹ đạo (đích),
 * và là "quỹ đạo nền" cho lần lập sau. */
#ifndef NAV_PLANNER_H
#define NAV_PLANNER_H

#include "astar.h"

enum { SEG_FWD = 0, SEG_REV, SEG_SPIN };
#define PLAN_SEG_MAX 12

typedef struct {
  uint8_t kind;
  int16_t i0, i1; /* điểm [i0, i1) trong plan.t (đoạn xoay: không có điểm) */
  float th;       /* đoạn xoay: hướng cần đạt */
} plan_seg_t;

typedef struct {
  traj_t t;
  int nseg;
  plan_seg_t seg[PLAN_SEG_MAX];
} plan_t;

enum { PLAN_FAIL = 0, PLAN_OK, PLAN_NOT_NEEDED };

typedef struct {
  int split_idx, join_idx; /* chỉ số trong plan MỚI: tách / nhập (nhánh né) */
  int car_idx;             /* chỉ số trong plan mới ứng với vị trí xe lúc lập */
  int expanded, created;   /* thống kê A* */
  float clear_box;         /* khoảng trống nhỏ nhất tới box ngẫu nhiên (chưa phóng to) */
  float clear_wall, dev_max; /* plan_nominal_repair: khoảng trống tới biên, lệch xa nhất so với bản Flash (mm) */
  float clear_box_old;     /* plan_nominal_repair: khoảng trống tới box của bản Flash theo map đang dùng */
} plan_info_t;

void plan_from_nominal(plan_t *p);
/* Tốc độ (m/s) cho nhánh né và đoạn về đích của quỹ đạo cứu (mặc định NAV_V_MAX): v_max, và v_fast ở đoạn thoáng
 * (traj_speed_t); đoạn cứu chạy min(NAV_RCV_V, v_max). */
void planner_set_speed(float v_max, float v_fast);
const plan_seg_t *plan_base_seg(const plan_t *p); /* đoạn tiến cuối cùng */

/* base: plan đang chạy; car_idx: chỉ số điểm xe đang bám trong base; min_split: không tách trước chỉ số này.
 * has_box: có box ngẫu nhiên tại (bx, by) (phóng to inflate mỗi phía). static_trig > 0: cũng né đoạn đi sát box tĩnh
 * của map đang dùng hơn chừng này mm (box tĩnh vừa được sửa vị trí). PLAN_NOT_NEEDED: không đoạn nào cần né. */
int plan_detour(const plan_t *base, int car_idx, int has_box, float bx, float by, float inflate, float static_trig,
                int min_split, plan_t *out, plan_info_t *info);
/* has_box = 0: chưa biết box (ví dụ sau khi chỉnh xe), chỉ cần quay lại quỹ đạo.
 * join_any = 1: quỹ đạo nền phía trước không đi sát box (quỹ đạo phụ) thì nhập lại ở đâu phía trước xe cũng được;
 * 0 (hoặc box nằm trên quỹ đạo nền): nhập lại sau box.
 * h_weight: trọng số heuristic của A* (NAV_RCV_H_WEIGHT; lớn hơn = ít node hơn khi lập lại sau lần hết bộ nhớ).
 * relax = 1: cho phép xuất phát sát vật cản hơn biên tối thiểu (xe vừa được người đặt lại).
 * info->created == AS_NODES: hết node. */
int plan_recovery(const plan_t *base, int car_idx, int has_box, float bx, float by, float inflate, nav_pose_t pose,
                  float h_weight, int relax, int join_any, plan_t *out, plan_info_t *info);

/* Lập lại quỹ đạo chính theo map box đang dùng (vị trí box đo ở lượt quét, geom.h): làm mượt lại quỹ đạo lập sẵn
 * (giữ điểm xuất phát / đích) với vị trí box mới - đẩy đường ra ngoài biên mềm của box thật, soft_gain: trọng số
 * biên mềm (xem smooth_path) - rồi nội suy spline. Ghi vào out. Trả về PLAN_OK nếu mọi điểm giữ khoảng trống cứng
 * (thân xe - box >= NAV_BOX_HARD, trong sân), PLAN_FAIL nếu không; info: khoảng trống, độ lệch so với bản Flash. */
int plan_nominal_repair(plan_t *out, float soft_gain, plan_info_t *info);

/* ---- Quỹ đạo phụ (traj.h: vòng phía trên box 14, xuống bên phải box 15/16) khi box ngẫu nhiên chắn quỹ đạo chính.
 * Cả hai chạy nhanh (v_fast mọi nơi, chỉ còn giới hạn gia tốc ngang): box ngẫu nhiên đã biết và không chắn đường. ---- */
float plan_backup_clear(const nav_xbox_t *xb); /* khoảng trống thân xe tới box dọc quỹ đạo phụ */
void plan_profile_fast(plan_t *p, const nav_xbox_t *xb); /* profile chạy nhanh (v_fast mọi nơi) cho đoạn tiến cuối */
/* Xe còn trước điểm tách, base là quỹ đạo chính: base[0..điểm tách) + quỹ đạo phụ (chỉ số trước điểm tách giữ nguyên).
 * PLAN_FAIL nếu quỹ đạo phụ không bắt đầu đúng ở điểm tách của base (quỹ đạo chính khác bản lập quỹ đạo phụ). */
int plan_switch_prefix(const plan_t *base, const nav_xbox_t *xb, plan_t *out);
/* Xe đã qua điểm tách: Hybrid A* (chỉ đi tiến) từ điểm trên base >= min_split tới quỹ đạo phụ (hoặc qua vạch đích),
 * tránh xb; ghép base (phía sau) + đoạn nối + phần còn lại của quỹ đạo phụ. info: split_idx, car_idx như nhánh né. */
int plan_switch_astar(const plan_t *base, int car_idx, const nav_xbox_t *xb, int min_split, plan_t *out,
                      plan_info_t *info);
/* Quỹ đạo cứu (lùi / xoay được) từ pose nhập vào quỹ đạo phụ (box ngẫu nhiên chắn quỹ đạo chính ngay trước xe). */
int plan_recovery_backup(float bx, float by, float inflate, nav_pose_t pose, float h_weight, plan_t *out,
                         plan_info_t *info);
/* Sau phanh khẩn cấp: lùi theo ĐÚNG đường xe vừa đi (hist: các điểm xe đã đi qua, cũ -> mới; an toàn vì thân xe vừa
 * quét qua đó, phía sau xe không có cảm biến) tối đa rev_mm, rồi quỹ đạo cứu (A*, lùi / xoay được) tránh xb từ cuối
 * đoạn lùi nhập vào quỹ đạo phụ (base = NULL) hoặc đoạn nền của base; box nằm sát đường nhập thì nhập sau box.
 * -1 = đường đã đi không dùng được để lùi theo (quá ngắn / không nằm ngay sau xe). */
int plan_brake(const float (*hist)[2], int nh, float rev_mm, nav_pose_t pose, const nav_xbox_t *xb,
               const plan_t *base, float h_weight, plan_t *out, plan_info_t *info);
/* Lập lại quỹ đạo phụ theo map đang dùng, xuất phát từ quỹ đạo chính nom (đã lập lại): *branch = điểm tách trên nom.
 * PLAN_OK: giữ biên cứng, hoặc chưa giữ được (khe hẹp) nhưng xa box hơn bản lập sẵn theo map này (info: khoảng trống). */
int plan_backup_repair(const traj_t *nom, plan_t *out, plan_info_t *info, int *branch);

#endif /* NAV_PLANNER_H */
