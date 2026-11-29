/* Tự định vị lại sau khi chỉnh xe (luật Điều 5: đặt xe sát sau vạch chia phần vừa qua, vị trí ngang tuỳ ý).
 *
 * Xe đứng yên, đọc 5 ToF rồi thử mọi vị trí đặt xe có thể: vài vạch quanh vạch xe tự đếm, mỗi vạch mọi vị trí
 * ngang (bước 10 mm), thân xe song song làn, đuôi xe sát vạch. Với mỗi vị trí tính 5 khoảng cách mong đợi theo
 * map (box tĩnh + box ngẫu nhiên nếu đã thấy) và so với số đo thật; chọn vị trí khớp nhất.
 * Nếu vị trí tốt thứ hai (ở chỗ khác hẳn) khớp gần bằng thì coi là không chắc chắn. */
#ifndef NAV_RELOC_H
#define NAV_RELOC_H

#include "geom.h"

typedef struct {
  int ok;          /* có ít nhất một vị trí hợp lệ */
  int confident;   /* vị trí tốt nhất hơn hẳn các chỗ khác */
  int line;        /* vạch đặt xe (0 = vạch xuất phát) */
  nav_pose_t pose; /* pose tâm trục bánh */
  float cost, margin;
} reloc_t;

/* r[i]: số đo ToF (mm; -1 = ngoài tầm; -2 = không có số đo, bỏ qua cảm biến này). k_hint: vạch xe tự đếm.
 * xb: box ngẫu nhiên đã biết (có thể NULL). */
reloc_t reloc_solve(const float r[], int k_hint, const nav_xbox_t *xb);

/* Pose đặt xe sau vạch k, tâm xe cách đầu vạch "along" mm. Trả về 0 nếu k không hợp lệ. */
int reloc_line_pose(int k, float along, nav_pose_t *p, float *len);

#endif /* NAV_RELOC_H */
