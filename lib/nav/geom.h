/* Hình học sân và thân xe:
 *   - map box tĩnh ĐANG DÙNG (g_boxes): mặc định là map chuẩn (nav_data.c); sửa được vị trí từng box theo số đo của
 *     lượt quét (map_set_box) - mọi thứ dùng box tĩnh (mô hình ToF / EKF, kiểm tra va chạm, A*, phát hiện box, tự định
 *     vị) đều theo map này
 *   - trường khoảng cách tới box tĩnh / biên sân: map chuẩn tra bảng nội suy song tuyến sinh sẵn trong nav_data.c;
 *     map đã sửa thì tính giải tích (mỗi ô 100 mm chỉ xét vài box có thể gần nhất, nhanh gần như tra bảng)
 *   - khoảng cách giải tích tới một box (box ngẫu nhiên, có thể phóng to theo độ bất định)
 *   - khoảng trống quanh thân xe: bản chính xác (các điểm trên chu vi) và bản nhanh (3 hình tròn phủ thân xe,
 *     dùng trong Hybrid A* và làm mượt; luôn an toàn hơn bản chính xác vài mm ở hai bên sườn) */
#ifndef NAV_GEOM_H
#define NAV_GEOM_H

#include "nav_types.h"

#define NAV_PI    3.14159265358979f
#define NAV_2PI   6.28318530717959f
#define NAV_INF   1e30f
#define DEG2RAD(d) ((d) * (NAV_PI / 180.0f))

float wrap_pi(float a);
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
static inline float sqf(float v) { return v * v; }

/* Box có thể thêm vào map (box ngẫu nhiên). on = 0: không có. half = nửa cạnh (đã cộng phần phóng to). */
typedef struct {
  int on;
  float x, y, half;
} nav_xbox_t;

float box_sdf(float px, float py, float cx, float cy, float half); /* dương ngoài, âm trong */

extern float g_boxes[][2]; /* tâm box tĩnh đang dùng (NAV_BOX_N box, thứ tự như NAV_BOXES: chỉ số = id - 1) */
void map_reset(void);                       /* về map chuẩn */
/* 1 = được (lệch <= MAP_MAX_SHIFT so với map chuẩn, không chồng box khác). Gọi ở tầng nền (dựng lại lưới ~ms). */
int map_set_box(int i, float x, float y);
int map_moved_count(void);                  /* số box đang khác map chuẩn */
#define MAP_MAX_SHIFT 120.0f
float field_box(float x, float y);  /* khoảng cách tới box tĩnh gần nhất (mm); ngoài lưới: -1000 */
float field_wall(float x, float y); /* khoảng cách tới biên sân, dương = bên trong (mm); ngoài lưới: -1000 */

int in_rtiles(float x, float y);  /* điểm nằm trong ô có thể đặt box ngẫu nhiên */
int rbox_fits(float x, float y);  /* box tâm (x, y) nằm gọn trong các ô đó và không chồng box tĩnh */
int near_static_box(float x, float y, float margin); /* điểm nằm trong (hoặc cách < margin) một box tĩnh */

void geom_init(void); /* dựng sẵn các điểm chu vi xe và các hình tròn phủ thân */

/* Khoảng trống nhỏ nhất từ thân xe tới box (tĩnh + xb) và tới biên (dương = an toàn). */
void body_clear_exact(float x, float y, float th, const nav_xbox_t *xb, float *d_box, float *d_wall);
void body_clear_fast(float x, float y, float th, const nav_xbox_t *xb, float *d_box, float *d_wall);
/* Khoảng trống chính xác chỉ tới box xb (bỏ qua map). */
float body_clear_xbox(float x, float y, float th, const nav_xbox_t *xb);

/* 4 góc thân xe ở toạ độ thế giới: trước-trái, sau-trái, sau-phải, trước-phải. */
void body_corners(float x, float y, float th, float out[4][2]);

#endif /* NAV_GEOM_H */
