/* Giữ vận tốc từng bánh: vị trí đặt = tích phân vận tốc đặt (vận tốc đặt tiến dần theo gia tốc), PID vị trí + bù trước. */
#include "motion.h"

#include <math.h>

#include "encoder.h"
#include "main.h"
#include "pid.h"
#include "robot_config.h"
#include "tb6612.h"

#define VEL_WDOG_MS   600 /* mất lệnh vel quá lâu (rớt Bluetooth) -> giảm tốc về 0 */
#define VEL_ERR_CLAMP 200 /* xung: động cơ bão hoà thì không dồn sai lệch, tránh "chạy bù" khi giảm tốc */

typedef struct {
  int active, holding;
  float pos_ref, vel_ref, acc, vtarget;
  wheel_pid_t pid;
  int32_t start;
  uint32_t hold_tick;
} vel_t;

static vel_t vw[2];
static uint32_t vel_cmd_tick;
static void (*vel_done)(void);
static const motion_ext_t *ext;

void motion_init(void (*on_vel_done)(void)) { vel_done = on_vel_done; }
void motion_set_ext(const motion_ext_t *e) { ext = e; }

static int vel_active(void) { return vw[SIDE_L].active || vw[SIDE_R].active; }

void motion_stop(void)
{
  vw[SIDE_L].active = vw[SIDE_R].active = 0;
  if (ext) ext->stop();
  tb6612_stop_all();
}

int motion_busy(void) { return vel_active() || (ext && ext->busy()); }

motion_mode_t motion_mode(void)
{
  motion_mode_t m = ext ? ext->mode() : MOTION_IDLE;
  if (m != MOTION_IDLE) return m;
  return vel_active() ? MOTION_VEL : MOTION_IDLE;
}

void motion_vel_set(float v_l, float v_r, float acc)
{
  if (ext && ext->busy()) motion_stop();
  if (acc <= 0) acc = 5000;
  float v[2] = {v_l, v_r};
  for (int s = 0; s < 2; s++) {
    if (!vw[s].active) { /* bắt đầu mới; đang chạy thì giữ nguyên trạng thái */
      int32_t enc = encoder_count(s);
      vw[s] = (vel_t){.active = 1, .start = enc};
      wheel_pid_reset(&vw[s].pid, enc);
    }
    vw[s].vtarget = v[s];
    vw[s].acc = acc;
  }
  vel_cmd_tick = HAL_GetTick();
}

static void vel_step(float dt)
{
  for (int s = 0; s < 2; s++) {
    vel_t *m = &vw[s];
    if (!m->active) continue;
    int32_t enc = encoder_count(s);
    float pos = (float)(enc - m->start);
    wheel_pid_measure(&m->pid, enc, 1.0f, dt);

    if (HAL_GetTick() - vel_cmd_tick > VEL_WDOG_MS) m->vtarget = 0;
    float dv = m->vtarget - m->vel_ref, step = m->acc * dt;
    m->vel_ref += dv > step ? step : dv < -step ? -step : dv;
    m->pos_ref += m->vel_ref * dt;
    float e = m->pos_ref - pos;
    if (e > VEL_ERR_CLAMP) m->pos_ref = pos + VEL_ERR_CLAMP;
    if (e < -VEL_ERR_CLAMP) m->pos_ref = pos - VEL_ERR_CLAMP;
    if (m->vtarget == 0 && m->vel_ref == 0 && !m->holding) {
      m->holding = 1;
      m->hold_tick = HAL_GetTick();
    }
    if (m->vtarget != 0) m->holding = 0;

    float u = wheel_pid_output(&m->pid, m->pos_ref - pos, m->vel_ref, ff_kinetic(s, m->vel_ref), 0, dt);
    tb6612_set(s, u);

    if (m->holding && HAL_GetTick() - m->hold_tick > MOTION_HOLD_MS) {
      tb6612_brake(s);
      m->active = 0;
      if (!vw[!s].active && vel_done) vel_done();
    }
  }
}

void motion_step(float dt)
{
  vel_step(dt);
  if (ext) ext->step(dt);
}

void motion_vel_tel(vel_tel_t *t)
{
  for (int s = 0; s < 2; s++) {
    t->vref[s] = vw[s].vel_ref;
    t->u[s] = vw[s].pid.u;
    t->err[s] = vw[s].active ? vw[s].pos_ref - (float)(encoder_count(s) - vw[s].start) : 0;
  }
}
