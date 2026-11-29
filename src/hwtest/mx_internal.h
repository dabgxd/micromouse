/* Dùng riêng bên trong các chế độ chuyển động của firmware test (motion_ext.c, mx_*.c). */
#ifndef MX_INTERNAL_H
#define MX_INTERNAL_H

#include "motion_ext.h"

extern const motion_ext_hooks_t *mx_hooks;

void move_step(float dt);
void move_stop(void);
int move_active(void);

void straight_step(float dt);
void straight_stop(void);
int straight_active(void);

void rotate_step(float dt);
void rotate_stop(void);
int rotate_active(void);

/* ---- Profile hình thang (trên độ lớn, từ 0 tới target) ---- */
typedef struct {
  float target, pos, vel, vmax, acc;
} trap_t;

/* Vận tốc kế tiếp: tăng theo gia tốc, không quá vmax, và đủ thấp để dừng kịp trong quãng rem. */
float trap_next_vel(float vel, float vmax, float acc, float rem, float dt);
/* Tiến 1 bước. Trả về 1 khi tới đích (pos = target, vel = 0); eps = sai số coi như tới. */
int trap_step(trap_t *p, float dt, float eps);

#endif /* MX_INTERNAL_H */
