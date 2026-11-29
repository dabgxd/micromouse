/* Ghi khung quét cho lượt quét map (dùng riêng trong lib/nav; API đọc ra nằm ở nav.h).
 * Ghi trong nav_tick (ngắt), đọc ở vòng lặp chính: một bên ghi, một bên đọc; số khung được công bố sau khi khung
 * đã ghi xong (rào bộ nhớ), nên bên đọc không bao giờ thấy khung ghi dở. */
#ifndef NAV_SCANLOG_H
#define NAV_SCANLOG_H

#include "nav.h"

void scan_reset(uint32_t period_ms);                             /* xoá, đặt chu kỳ khung */
void scan_tof(int i, float mm, uint32_t now_ms);                 /* mỗi số đo ToF (mm đã hiệu chuẩn, <= 0: ngoài tầm) */
void scan_tick(uint32_t now_ms, uint32_t t_run_ms, nav_pose_t p); /* mỗi nhịp 1 kHz khi đang chạy lượt quét */

#endif /* NAV_SCANLOG_H */
