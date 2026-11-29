/* Làm mượt đường gấp khúc của Hybrid A* trước khi nội suy spline:
 * lấy mẫu lại mỗi NAV_SM_SPACING mm rồi tối ưu (gradient descent + line search) tổng chi phí
 *   độ mượt (đạo hàm bậc 2) + đi gần vật cản (soft/hard) + vượt độ cong cho phép + lệch khỏi đường gốc.
 * Giữ cố định 2 điểm đầu và 2 điểm cuối để giữ hướng lúc tách / nhập quỹ đạo. */
#ifndef NAV_SMOOTH_H
#define NAV_SMOOTH_H

#include "geom.h"

#define SM_MAX 128

/* Trả về số điểm ghi vào out (<= SM_MAX), 0 nếu lỗi. soft_gain: nhân trọng số phạt đi vào biên mềm (1 = như lúc
 * lập quỹ đạo chính trên máy tính; lớn hơn = ưu tiên giữ ngoài biên mềm hơn là đường ngắn / mượt). */
int smooth_path(const float (*in)[2], int n_in, const nav_xbox_t *xb, float soft_gain, float (*out)[2]);

#endif /* NAV_SMOOTH_H */
