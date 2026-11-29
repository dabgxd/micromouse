/* Mô hình 5 cảm biến ToF VL53L0X: bắn NAV_TOF_RAYS tia trong nón đo vào các box (hình vuông song song trục).
 * VL53L0X trả về mục tiêu gần nhất trong nón, nên khoảng cách mong đợi = tia ngắn nhất. */
#ifndef NAV_TOFMODEL_H
#define NAV_TOFMODEL_H

#include "geom.h"

#define NAV_TOF_RAYS 5

extern float tof_ray_off[NAV_TOF_RAYS]; /* góc lệch của từng tia so với trục cảm biến */

void tofmodel_init(void);

/* Vị trí + hướng của cảm biến i khi xe ở pose (x, y, th). */
void tof_sensor_pose(float x, float y, float th, int i, float *sx, float *sy, float *sa);

/* Khoảng cách mong đợi theo box tĩnh (+ xb nếu có), tia ngắn nhất trong nón. Không trúng gì: trả về < 0. */
float tof_expected(float x, float y, float th, int i, const nav_xbox_t *xb, float max_r);
/* Như trên nhưng nón mở rộng thêm widen (rad) mỗi bên, nhiều tia hơn: khoảng cách NGẮN NHẤT mà box tĩnh có thể
 * gây ra khi pose ước lượng lệch vài độ. Dùng để quyết định số đo có phải vật lạ không (tránh "box ma" khi góc
 * box tĩnh nằm sát mép nón). */
float tof_expected_wide(float x, float y, float th, int i, float widen, float max_r);

/* Như tof_expected (chỉ box tĩnh), kèm chỉ số box tĩnh cho khoảng cách ngắn nhất (*box = -1: không trúng box nào). */
float tof_expected_box(float x, float y, float th, int i, float max_r, int *box);
/* Giao tia (ox, oy) hướng a với hình vuông tâm (cx, cy) nửa cạnh h: khoảng cách, < 0 nếu không trúng. */
float tof_ray_box(float ox, float oy, float a, float cx, float cy, float h);

/* Dự đoán cho EKF: chỉ hợp lệ khi CẢ nón rơi trên cùng một mặt của cùng một box tĩnh và góc tới đủ nhỏ.
 * Trả về khoảng cách (mm) hoặc < 0 nếu không dùng được. */
float tof_predict(float x, float y, float th, int i, float max_r, float max_inc);

#endif /* NAV_TOFMODEL_H */
