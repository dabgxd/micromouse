/* Bám quỹ đạo kiểu Kanayama:
 *   v = v_ref*cos(e_th) + k_x*e_x
 *   w = v_ref*(k_ref + k_y*e_y + k_th*sin(e_th))
 * (e_x, e_y: sai lệch điểm tham chiếu trong hệ toạ độ xe, tính bằng m; e_th: sai lệch hướng).
 * Số hạng v_ref*k_ref là bù trước theo độ cong quỹ đạo, phần còn lại kéo xe về đúng đường.
 * Khi lùi: điều khiển một "xe ảo" quay ngược 180° rồi đảo dấu vận tốc. */
#ifndef NAV_TRACKER_H
#define NAV_TRACKER_H

#include "nav_types.h"

typedef struct {
  float v; /* m/s, dương = tiến */
  float w; /* rad/s, dương = quay trái */
} twist_t;

twist_t track_kanayama(nav_pose_t est, const nav_pt_t *ref, float v_ref, int reverse);
/* Xoay tại chỗ về hướng th_target: điều khiển P, giới hạn tốc độ quay. */
twist_t track_spin(float th_est, float th_target);
/* Đổi (v, w) sang vận tốc 2 bánh (m/s), giữ nguyên tỉ lệ khi vượt v_wheel_max. */
void twist_to_wheels(twist_t t, float track_mm, float v_wheel_max, float *vl, float *vr);

#endif /* NAV_TRACKER_H */
