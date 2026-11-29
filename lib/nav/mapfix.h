/* Phát hiện box TĨNH đặt lệch so với map ngay trong lúc chạy (mọi lượt, kể cả lượt quét khi xe chưa có map đo được).
 *
 * Mỗi số đo ToF mà mô hình cho là trúng một box tĩnh được giữ lại (vòng 96 số đo gần nhất: vị trí / hướng cảm biến
 * lúc đo, khoảng cách, box). Định kỳ, box nào có nhiều số đo mà phần dư (đo - mong đợi theo map) lệch nhất quán thì
 * khớp lại tâm box đó: tìm tâm trong ±72 mm sao cho khoảng cách dự đoán (cả nón 5 tia) khớp các số đo nhất, có kéo nhẹ
 * về vị trí cũ (trục không đo được thì giữ nguyên). Chỉ đề xuất khi khớp tốt hơn hẳn vị trí cũ, số đo nhìn từ ít nhất
 * hai vị trí khác nhau, và tâm mới cách tâm cũ >= 12 mm. Bên gọi (nav.c) sửa map (geom.h) và lập nhánh né nếu quỹ đạo
 * phía trước đi quá sát box đã sửa.
 * Chạy ở tầng nền (vòng lặp chính); số đo được ngắt đưa sang qua hàng đợi trong nav.c. */
#ifndef NAV_MAPFIX_H
#define NAV_MAPFIX_H

void mapfix_reset(void);
void mapfix_add(float sx, float sy, float sa, float r, int box); /* box: chỉ số box tĩnh 0..N-1 */
/* 1 = có box nên sửa: *box (chỉ số), tâm mới (*x, *y). Mỗi lần gọi khớp tối đa một box (~vài ms trên xe). */
int mapfix_check(int *box, float *x, float *y);

#endif /* NAV_MAPFIX_H */
