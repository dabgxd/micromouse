/* Kiểu dữ liệu dùng chung của thư viện điều hướng (lib/nav).
 * Đơn vị: mm, rad; vận tốc m/s. Gốc toạ độ: góc dưới-trái ô 1 (tại vạch xuất phát), x sang phải, y lên trên.
 * Góc dương = quay trái (ngược chiều kim đồng hồ). Pose của xe là tâm trục bánh. */
#ifndef NAV_TYPES_H
#define NAV_TYPES_H

#include <stdint.h>

typedef struct {
  float x, y, th;
} nav_pose_t;

/* Một điểm quỹ đạo: độ dài cung s (mm), vị trí, hướng chuyển động, độ cong k (1/mm), vận tốc đặt v (m/s). */
typedef struct {
  float s, x, y, th, k, v;
} nav_pt_t;

/* Vạch chia phần: đoạn a-b, pháp tuyến n theo chiều đi, chỉ số mẫu quỹ đạo chính khi cả xe vừa qua,
 * pose đặt lại xe (rx, ry, rth) khi chỉnh xe sau vạch này. */
typedef struct {
  float ax, ay, bx, by, nx, ny;
  int16_t tile, traj_idx;
  float rx, ry, rth;
} nav_line_t;

#endif /* NAV_TYPES_H */
