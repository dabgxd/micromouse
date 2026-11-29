/* Tự động sinh bởi tools/planner/plan.py (export_c.py) - KHÔNG SỬA TAY. */
#ifndef NAV_DATA_H
#define NAV_DATA_H

#include <stdint.h>

#include "nav_types.h"

#define NAV_NOM_N        268
#define NAV_NOM_TIME_S   5.76f /* ước tính theo profile vận tốc */
#define NAV_BAK_N        180 /* quỹ đạo phụ (vòng trên box 14, bên phải box 15/16) */
#define NAV_BAK_BRANCH   136 /* NAV_BACKUP[0] = NAV_NOMINAL[NAV_BAK_BRANCH] */
#define NAV_LINE_N       24
#define NAV_BOX_N        17
#define NAV_BOX_HALF     50.0f
#define NAV_POLY_N       8
#define NAV_RTILE_N      2
#define NAV_TILE_MM      600.0f
#define NAV_FINISH_Y     0.0f
#define NAV_FINISH_X0    1200.0f
#define NAV_FINISH_X1    1800.0f

/* Trường khoảng cách (int8, 1 đơn vị = 2 mm): box tĩnh (dương = ngoài box) và biên (dương = trong sân) */
#define NAV_FIELD_X0     -150.0f
#define NAV_FIELD_Y0     -450.0f
#define NAV_FIELD_RES    10.0f
#define NAV_FIELD_UNIT   2.0f
#define NAV_FIELD_NX     211
#define NAV_FIELD_NY     181

extern const nav_pt_t NAV_NOMINAL[NAV_NOM_N];      /* quỹ đạo chính, mỗi 10 mm */
extern const nav_pt_t NAV_BACKUP[NAV_BAK_N];       /* quỹ đạo phụ, mỗi 10 mm */
extern const nav_line_t NAV_LINES[NAV_LINE_N];     /* vạch chia phần + pose chỉnh xe */
extern const float NAV_BOXES[NAV_BOX_N][2];        /* tâm box tĩnh */
extern const float NAV_POLY[NAV_POLY_N][2];        /* biên vùng được phép đi */
extern const float NAV_RTILES[NAV_RTILE_N][4];     /* ô có thể đặt box ngẫu nhiên: x0, y0, x1, y1 */
extern const int8_t NAV_FIELD_BOX[NAV_FIELD_NY * NAV_FIELD_NX];
extern const int8_t NAV_FIELD_WALL[NAV_FIELD_NY * NAV_FIELD_NX];

#endif /* NAV_DATA_H */
