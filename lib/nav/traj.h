/* Quỹ đạo: dãy điểm cách đều ~NAV_SAMPLE_MM theo độ dài cung.
 *   - spline bậc 3 (điều kiện not-a-knot) qua các điểm điều khiển, lấy mẫu đều theo độ dài cung thật
 *   - profile vận tốc: v <= v_max, trong cua v <= sqrt(a_lat / |k|), duyệt xuôi giới hạn tăng tốc,
 *     duyệt ngược giới hạn giảm tốc -> xe tự giảm tốc dần trước khúc cua rồi tăng tốc lại khi ra cua
 *   - tìm điểm gần nhất, kiểm tra khoảng trống thân xe dọc quỹ đạo */
#ifndef NAV_TRAJ_H
#define NAV_TRAJ_H

#include "geom.h"

#define TRAJ_MAX 480 /* điểm (4.8 m), đủ cho quỹ đạo chính 2.7 m + đường vòng */

typedef struct {
  int n;
  nav_pt_t p[TRAJ_MAX];
} traj_t;

/* Quỹ đạo chính: bản lập sẵn trong Flash, hoặc bản lập lại trên xe theo map đo được (traj_store_nominal) nếu có. */
void traj_load_nominal(traj_t *t);
int traj_store_nominal(const traj_t *t);  /* lưu (gọn, trong RAM) làm quỹ đạo chính; v tính lại khi nạp; 0 = quá dài */
void traj_reset_nominal(void);            /* về bản trong Flash */
int traj_nominal_custom(void);            /* 1 = đang dùng bản lập lại */
int traj_nominal_xy(int i, float *x, float *y); /* điểm i của quỹ đạo chính hiện dùng; 0 = hết */
/* Quỹ đạo phụ (vòng phía trên box 14, xuống bên phải box 15/16): bản lập sẵn NAV_BACKUP hoặc bản lập lại theo map đo
 * được. Điểm 0 trùng điểm traj_backup_branch() của quỹ đạo chính hiện dùng. */
int traj_backup_n(void);
int traj_backup_branch(void);
int traj_backup_pt(int i, nav_pt_t *p);            /* 0 = ngoài phạm vi (s, v của điểm không dùng) */
int traj_load_backup(nav_pt_t *dst, int max);      /* chép cả quỹ đạo phụ (s tính từ 0, v = 0); 0 = không đủ chỗ */
int traj_store_backup(const traj_t *t, int branch);
void traj_reset_backup(void);
void traj_recompute_s(traj_t *t);
/* Tính lại k và th từ toạ độ (sai phân), dùng khi ghép các đoạn. */
void traj_recompute_heading(traj_t *t, int i0, int i1);
/* Tốc độ của lượt. v_max: mọi nơi. v_fast > v_max: được chạy nhanh hơn ở chỗ thân xe cách xa box (đoạn thẳng
 * thoáng); khoảng trống tính với box tĩnh + xb (box ngẫu nhiên đã biết, có thể NULL). */
typedef struct {
  float v_max, v_fast;
  const nav_xbox_t *xb;
} traj_speed_t;
#define TRAJ_FAST_CLEAR_LO 45.0f /* mm khoảng trống thân xe - box: dưới mức này chỉ v_max */
#define TRAJ_FAST_CLEAR_HI 70.0f /* từ mức này: v_fast (ở giữa: nội suy) */
#define TRAJ_A_DEC_FINISH  2.0f  /* m/s²: hãm sau khi CẢ xe đã qua vạch đích (giờ đã tính xong) */
/* Đặt v cho n điểm (bắt đầu và kết thúc ở v = 0), trả về thời gian chạy ước tính (s). */
float traj_profile(nav_pt_t *p, int n, const traj_speed_t *sp);
float traj_speed_profile(traj_t *t, const traj_speed_t *sp); /* cả quỹ đạo */
/* Điểm gần (x, y) nhất trong [i0, i0 + win). win <= 0: cả quỹ đạo. */
int traj_nearest(const traj_t *t, float x, float y, int i0, int win);
/* Spline qua n điểm P (n >= 2), lấy mẫu mỗi step mm, ghi vào out (tối đa max_out điểm, s bắt đầu từ 0).
 * Trả về số điểm. */
int traj_spline(const float (*P)[2], int n, float step, nav_pt_t *out, int max_out);
/* Khoảng trống nhỏ nhất (chính xác) dọc các điểm [i0, i1). reverse = 1: thân xe quay ngược hướng chuyển động. */
void traj_clearance(const traj_t *t, int i0, int i1, int reverse, const nav_xbox_t *xb, float *d_box, float *d_wall);

#endif /* NAV_TRAJ_H */
