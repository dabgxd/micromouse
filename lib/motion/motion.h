/* Lõi điều khiển chuyển động kín vòng (nhịp 1 kHz): GIỮ VẬN TỐC từng bánh - phần firmware thi đấu dùng.
 *   vị trí đặt = tích phân vận tốc đặt (vận tốc đặt tiến dần theo gia tốc), PID vị trí encoder + bù trước bám theo.
 * Các chế độ chỉ dùng để test phần cứng (đi N xung, chạy thẳng, quay tại chỗ) nằm ở src/hwtest/motion_ext.*, gắn vào
 * đây qua motion_set_ext() lúc firmware test khởi động, nên không có trong firmware thi.
 * Quy ước: xung dương = bánh chạy tiến; góc dương = quay trái (ngược chiều kim đồng hồ). */
#ifndef MOTION_H
#define MOTION_H

#include <stdint.h>

#define MOTION_HOLD_MS 300 /* giữ vị trí sau khi dừng (vận tốc đặt về 0 / hết profile), rồi mới phanh */

typedef enum { MOTION_IDLE = 0, MOTION_MOVE, MOTION_VEL, MOTION_STRAIGHT, MOTION_ROTATE } motion_mode_t;

/* Chế độ chuyển động thêm (firmware test): step gọi mỗi nhịp sau phần vận tốc; stop huỷ; busy = đang chạy;
 * mode = chế độ đang chạy (MOTION_IDLE nếu không). */
typedef struct {
  void (*step)(float dt);
  void (*stop)(void);
  int (*busy)(void);
  motion_mode_t (*mode)(void);
} motion_ext_t;

void motion_init(void (*on_vel_done)(void)); /* on_vel_done (có thể NULL): giữ vận tốc 0 xong và đã phanh */
void motion_set_ext(const motion_ext_t *ext);
void motion_step(float dt);                  /* gọi mỗi 1 ms, sau encoder_update() */
void motion_stop(void);                      /* huỷ mọi chuyển động, thả trôi động cơ */
int motion_busy(void);
motion_mode_t motion_mode(void);

/* Giữ vận tốc từng bánh (xung/s), gia tốc xung/s²; phải gọi lại mỗi < 600 ms, không thì tự giảm tốc về 0. */
void motion_vel_set(float v_l, float v_r, float acc);

typedef struct { float vref[2], u[2], err[2]; } vel_tel_t;
void motion_vel_tel(vel_tel_t *t);

#endif /* MOTION_H */
