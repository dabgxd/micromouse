/* Hybrid A* trong không gian (x, y, th) cho xe vi sai, bán kính quay >= NAV_R_MIN.
 *   - primitive: 5 cung đi tiến (thẳng, cua nhẹ/gắt trái/phải); khi cứu xe thêm 5 cung lùi và xoay tại chỗ
 *   - chi phí: quãng đường + phạt độ cong, đổi độ cong, đi gần vật cản (dưới mức "soft"), lùi, đổi chiều
 *   - heuristic: khoảng cách ngắn nhất trên lưới 2D (8 hướng) từ vùng đích, tránh ô bị chặn
 *   - va chạm: 3 hình tròn phủ thân xe tra trên trường khoảng cách (nhanh, an toàn hơn thân thật vài mm)
 * Bộ nhớ tĩnh, giới hạn AS_NODES node; vượt quá thì báo thất bại. */
#ifndef NAV_ASTAR_H
#define NAV_ASTAR_H

#include "traj.h"

#define AS_NODES    3000 /* đủ cho mọi tình huống đã mô phỏng (nhiều nhất ~1800); mỗi node 12 byte */
#define AS_PATH_MAX 160

typedef struct {
  float x, y, th, k;
  int8_t dir; /* +1 tiến, -1 lùi, 0 xoay tại chỗ (dir của bước đi TỚI node này) */
} as_node_t;

typedef struct {
  const nav_xbox_t *xb;    /* box thêm (box ngẫu nhiên đã phóng to), có thể NULL */
  float box_hard, wall_hard; /* khoảng trống tối thiểu */
  /* Biên nới quanh điểm xuất phát (quỹ đạo cứu: xe đang đứng sát vật cản hơn biên an toàn): trong bán kính near_r
   * quanh (near_x, near_y) dùng box_hard_near / wall_hard_near. near_r = 0: không nới. */
  float near_x, near_y, near_r, box_hard_near, wall_hard_near;
  int allow_reverse;       /* 1 = cho lùi + xoay tại chỗ (quỹ đạo cứu) */
  float h_weight;          /* > 1: weighted A* (nhanh hơn, đường dài hơn tối đa h_weight lần) */
  /* đích: nhập lại quỹ đạo base tại mẫu [join_i0, join_i1) (cách <= 30 mm, lệch hướng <= 15°),
   * hoặc đi thẳng qua vạch đích */
  const nav_pt_t *base; /* điểm quỹ đạo nền (chỉ dùng [join_i0, join_i1)) */
  int join_i0, join_i1;
  int check_start;
} as_query_t;

typedef struct {
  int ok;
  int n;                       /* số node trên đường đi */
  int expanded, created;       /* để thống kê / chỉnh tham số */
  as_node_t path[AS_PATH_MAX]; /* từ điểm xuất phát tới đích */
} as_result_t;

void astar_plan(const as_query_t *q, nav_pose_t start, as_result_t *res);

#endif /* NAV_ASTAR_H */
