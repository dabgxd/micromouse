/* move: mỗi bánh đi đúng N xung (profile hình thang + bù trước + PID vị trí). Chỉ dùng trong firmware test. */
#include <math.h>

#include "encoder.h"
#include "main.h"
#include "mx_internal.h"
#include "pid.h"
#include "robot_config.h"
#include "tb6612.h"

typedef struct {
  int active, dir, holding;
  float target, pos_ref, vel_ref, vmax, acc, max_err; /* trong hệ quy chiếu đã quy về chiều dương */
  wheel_pid_t pid;
  int32_t start;
  uint32_t t0, hold_tick, limit_ms;
} move_t;

static move_t mv[2];

void move_stop(void) { mv[SIDE_L].active = mv[SIDE_R].active = 0; }
int move_active(void) { return mv[SIDE_L].active || mv[SIDE_R].active; }

void motion_move_start(int32_t counts_l, int32_t counts_r, float vmax, float acc)
{
  motion_stop();
  if (vmax <= 0 || acc <= 0) return;
  int32_t c[2] = {counts_l, counts_r};
  for (int s = 0; s < 2; s++) {
    if (!c[s]) continue;
    float T = fabsf((float)c[s]) / vmax + vmax / acc; /* thời gian profile (xấp xỉ) */
    int32_t enc = encoder_count(s);
    mv[s] = (move_t){.active = 1, .dir = c[s] > 0 ? 1 : -1, .target = fabsf((float)c[s]), .vmax = vmax, .acc = acc,
                     .start = enc, .t0 = HAL_GetTick(), .limit_ms = (uint32_t)(T * 2000) + 2000};
    wheel_pid_reset(&mv[s].pid, enc);
  }
}

void move_step(float dt)
{
  for (int s = 0; s < 2; s++) {
    move_t *m = &mv[s];
    if (!m->active) continue;
    int32_t enc = encoder_count(s);
    float pos = (float)(enc - m->start) * m->dir;
    wheel_pid_measure(&m->pid, enc, (float)m->dir, dt);

    if (!m->holding) {
      m->vel_ref = trap_next_vel(m->vel_ref, m->vmax, m->acc, m->target - m->pos_ref, dt);
      m->pos_ref += m->vel_ref * dt;
      if (m->pos_ref >= m->target - 0.5f) {
        m->pos_ref = m->target;
        m->vel_ref = 0;
        m->holding = 1;
        m->hold_tick = HAL_GetTick();
      }
    }

    float err = m->pos_ref - pos;
    if (fabsf(err) > m->max_err) m->max_err = fabsf(err);
    float u = wheel_pid_output(&m->pid, err, m->vel_ref, ff_kinetic(s, m->vel_ref), 0, dt);
    tb6612_set(s, u * m->dir);

    uint32_t now = HAL_GetTick();
    int timeout = now - m->t0 > m->limit_ms;
    if ((m->holding && now - m->hold_tick > MOTION_HOLD_MS) || timeout) {
      tb6612_brake(s);
      m->active = 0;
      move_result_t r = {.side = s, .final_err = m->target - pos, .max_err = m->max_err,
                         .ms = (m->holding ? m->hold_tick : now) - m->t0, .timeout = timeout};
      if (mx_hooks->move_done) mx_hooks->move_done(&r);
    }
  }
}

void motion_move_tel(move_tel_t *t)
{
  for (int s = 0; s < 2; s++) {
    t->err[s] = mv[s].active ? mv[s].pos_ref - (float)(encoder_count(s) - mv[s].start) * mv[s].dir : 0;
    t->u[s] = mv[s].pid.u;
  }
}
