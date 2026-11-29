/* Chế độ chuyển động CHỈ DÙNG TRONG FIRMWARE TEST (env hwtest, không có trong firmware thi), gắn vào lõi lib/motion
 * qua motion_set_ext():
 *   move     : mỗi bánh đi đúng N xung theo profile hình thang (kiểm tra số xung/vòng)
 *   straight : chạy thẳng N xung, giữ hướng bằng gyro (dv = kh*sai_hướng - kg*gz) + ghép chéo 2 bánh
 *   rotate   : quay tại chỗ N độ; vòng ngoài gyro sửa góc, vòng trong PID vị trí encoder
 * Mọi hàm *_start() tự huỷ chuyển động đang chạy (kể cả giữ vận tốc). Kết thúc thì phanh và gọi hook tương ứng. */
#ifndef MOTION_EXT_H
#define MOTION_EXT_H

#include "motion.h"

typedef struct {
  int side;
  float final_err, max_err; /* xung */
  uint32_t ms;
  int timeout;
} move_result_t;

typedef struct {
  int32_t dl, dr;             /* xung mỗi bánh đã đi */
  float yaw_err, max_yaw_err; /* độ */
  uint32_t ms;
  int gyro;                   /* 1 = có dùng MPU giữ hướng */
} straight_result_t;

typedef struct {
  float err, angle; /* độ: sai còn lại, góc đã quay (đo bằng MPU, hoặc encoder nếu không có MPU) */
  int32_t dl, dr;
  uint32_t ms, settle_ms;
  int gyro;
} rotate_result_t;

typedef struct {
  void (*move_done)(const move_result_t *r);
  void (*straight_done)(const straight_result_t *r);
  void (*rotate_done)(const rotate_result_t *r);
} motion_ext_hooks_t;

void motion_ext_init(const motion_ext_hooks_t *hooks); /* gắn vào lõi motion; hooks có thể NULL */

void motion_move_start(int32_t counts_l, int32_t counts_r, float vmax, float acc); /* xung, xung/s, xung/s² */
void motion_straight_start(float counts, float vmax, float acc, float kh, float kg, float yaw_off_deg, float kc);
void motion_rotate_start(float deg, float wmax_dps, float alpha_dps2, float kt, float ktd, float counts_per_deg);

/* ---- Số liệu thời gian thực (telemetry) ---- */
typedef struct { float err[2], u[2]; } move_tel_t;
typedef struct { float s_ref, vel_ref, yaw_err, dv, err[2], u[2]; int32_t dl, dr; } straight_tel_t;
typedef struct { float th_ref, th, gz, dw, err[2], u[2]; int32_t dl, dr; } rotate_tel_t;

void motion_move_tel(move_tel_t *t);
void motion_straight_tel(straight_tel_t *t);
void motion_rotate_tel(rotate_tel_t *t);

#endif /* MOTION_EXT_H */
