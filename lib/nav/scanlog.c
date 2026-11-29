#include "scanlog.h"

#include <math.h>

#include "gen/nav_params.h"
#include "nav_port.h"

static nav_scan_frame_t frames[NAV_SCAN_MAX];
static volatile int n_frames;
static uint32_t period, t_next;
static float last_r[NAV_TOF_N];
static uint32_t last_t[NAV_TOF_N];
static uint8_t fresh[NAV_TOF_N]; /* có số đo mới từ khung trước */

static inline int16_t clamp16(float v)
{
  return (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : lroundf(v));
}

void scan_reset(uint32_t period_ms)
{
  n_frames = 0;
  period = period_ms;
  t_next = 0;
  for (int i = 0; i < NAV_TOF_N; i++) fresh[i] = 0;
}

void scan_tof(int i, float mm, uint32_t now_ms)
{
  if (i < 0 || i >= NAV_TOF_N) return;
  last_r[i] = mm;
  last_t[i] = now_ms;
  fresh[i] = 1;
}

void scan_tick(uint32_t now_ms, uint32_t t_run_ms, nav_pose_t p)
{
  if (!period || t_run_ms < t_next || n_frames >= NAV_SCAN_MAX) return;
  t_next = t_run_ms + period;
  nav_scan_frame_t *f = &frames[n_frames];
  f->t10 = (uint16_t)(t_run_ms / 10 > 65535 ? 65535 : t_run_ms / 10);
  f->x = clamp16(p.x), f->y = clamp16(p.y), f->th = clamp16(p.th * 1000.0f);
  for (int i = 0; i < NAV_TOF_N; i++) {
    uint32_t age = now_ms - last_t[i];
    if (!fresh[i]) {
      f->r[i] = -2, f->age2[i] = 0;
    } else {
      f->r[i] = last_r[i] > 0 ? clamp16(last_r[i]) : -1;
      f->age2[i] = (uint8_t)(age / 2 > 255 ? 255 : age / 2);
    }
    fresh[i] = 0;
  }
  NAV_BARRIER();
  n_frames = n_frames + 1;
}

int nav_scan_count(void) { return n_frames; }

int nav_scan_get(int seq, nav_scan_frame_t *f)
{
  if (seq < 0 || seq >= n_frames) return 0;
  *f = frames[seq];
  return 1;
}
