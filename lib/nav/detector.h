/* Phát hiện box ngẫu nhiên và ước lượng tâm ở VỊ TRÍ LIÊN TỤC (không theo lưới).
 *
 * Mỗi số đo "bất thường" (ngắn hơn hẳn khoảng cách mong đợi theo map, trong tầm NAV_DET_MAX_RANGE) cho một
 * cung điểm ở khoảng cách r trong nón đo: VL53L0X trả về mục tiêu gần nhất nên ít nhất một điểm trên cung nằm
 * trên mặt box, các điểm còn lại và phần tia phía trước phải trống. Gom các số đo gần nhau (nhìn từ >= 2 vị trí)
 * rồi khớp hình vuông 100 mm: tìm tâm làm nhỏ nhất tổng sai lệch (có chặn trên để chống số đo đột biến).
 * Chỉ có MỘT box ngẫu nhiên: khi đã đủ NAV_DET_LOCK_READS số đo thì khoá ước lượng. */
#ifndef NAV_DETECTOR_H
#define NAV_DETECTOR_H

#include "tofmodel.h"

enum { DET_NONE = 0, DET_NEW, DET_UPDATE };

typedef struct {
  int valid;
  float x, y;       /* tâm ước lượng */
  float spread;     /* bán kính vùng các tâm gần tối ưu (mm) */
  int n;            /* số số đo thuộc box */
} det_est_t;

void det_reset(void);
/* Thêm một số đo bất thường: cảm biến ở (sx, sy) hướng sa, khoảng cách r, thời điểm t (s).
 * Trả về DET_NEW / DET_UPDATE khi ước lượng thay đổi, DET_NONE nếu không. */
int det_add(float sx, float sy, float sa, float r, float t);
det_est_t det_estimate(void);
float det_uncertainty(void); /* mm mỗi phía để phóng to box khi lập nhánh né */

#endif /* NAV_DETECTOR_H */
