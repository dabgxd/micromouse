/* Gắn các chế độ chuyển động của firmware test vào lõi lib/motion, và profile hình thang dùng chung cho chúng. */
#include <math.h>

#include "mx_internal.h"

static const motion_ext_hooks_t no_hooks;
const motion_ext_hooks_t *mx_hooks = &no_hooks;

static void ext_step(float dt)
{
  move_step(dt);
  straight_step(dt);
  rotate_step(dt);
}

static void ext_stop(void)
{
  move_stop();
  straight_stop();
  rotate_stop();
}

static int ext_busy(void) { return move_active() || straight_active() || rotate_active(); }

static motion_mode_t ext_mode(void)
{
  if (rotate_active()) return MOTION_ROTATE;
  if (straight_active()) return MOTION_STRAIGHT;
  if (move_active()) return MOTION_MOVE;
  return MOTION_IDLE;
}

static const motion_ext_t EXT = {.step = ext_step, .stop = ext_stop, .busy = ext_busy, .mode = ext_mode};

void motion_ext_init(const motion_ext_hooks_t *hooks)
{
  mx_hooks = hooks ? hooks : &no_hooks;
  motion_set_ext(&EXT);
}

float trap_next_vel(float vel, float vmax, float acc, float rem, float dt)
{
  return fminf(fminf(vel + acc * dt, vmax), sqrtf(2 * acc * fmaxf(rem, 0)));
}

int trap_step(trap_t *p, float dt, float eps)
{
  p->vel = trap_next_vel(p->vel, p->vmax, p->acc, p->target - p->pos, dt);
  p->pos += p->vel * dt;
  if (p->pos >= p->target - eps) {
    p->pos = p->target;
    p->vel = 0;
    return 1;
  }
  return 0;
}
