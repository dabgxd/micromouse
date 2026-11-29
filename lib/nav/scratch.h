/* Bộ nhớ nháp dùng chung (một vùng tĩnh) cho các thuật toán nặng chạy ở TẦNG NỀN (vòng lặp chính):
 *   Hybrid A* (astar.c), làm mượt đường (smooth.c), spline (traj.c), tự định vị (reloc.c), khớp box (detector.c).
 * Chúng chạy lần lượt, mỗi hàm chỉ cần nháp TRONG một lần gọi và không gọi lồng nhau khi đang giữ nháp, nên dùng
 * chung một vùng thay cho mỗi module một vùng riêng (tiết kiệm ~15 KB RAM).
 *
 * Quy tắc: scratch_take() đầu hàm, scratch_release() trước MỌI lần trả về; không dùng trong ngắt; không giữ con trỏ
 * qua lần gọi sau. Bản mô phỏng (NAV_HOST) dừng chương trình nếu hai bên cùng giữ nháp (phát hiện lỗi lồng nhau). */
#ifndef NAV_SCRATCH_H
#define NAV_SCRATCH_H

#include <stddef.h>

#include "astar.h"

/* Bên dùng nào cần nhiều nhất: Hybrid A* (node 12 byte + 2 hàng đợi ưu tiên uint16 mỗi node, bảng băm 4096 ô uint16
 * + 4096 bit, lưới heuristic 48 x 40 uint16). Mỗi module kiểm tra lúc biên dịch rằng phần của nó vừa vùng này. */
#define NAV_SCRATCH_BYTES (AS_NODES * (12 + 2 + 2) + 4096 * 2 + 4096 / 8 + 48 * 40 * 2)

enum { SCR_ASTAR = 1, SCR_SMOOTH, SCR_SPLINE, SCR_RELOC, SCR_DETECT };

void *scratch_take(int owner);
void scratch_release(int owner);

#endif /* NAV_SCRATCH_H */
