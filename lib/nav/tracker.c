#include "tracker.h"

#include <math.h>

#include "gen/nav_params.h"
#include "geom.h"

#define SPIN_KP 4.0f /* rad/s trên mỗi rad sai lệch */

twist_t track_kanayama(nav_pose_t est, const nav_pt_t *ref, float v_ref, int reverse)
{
  twist_t o = {0, 0};
  float veth = reverse ? wrap_pi(est.th + NAV_PI) : est.th;
  float c = cosf(veth), s = sinf(veth);
  float dx = (ref->x - est.x) / 1000.0f, dy = (ref->y - est.y) / 1000.0f;
  float ex = c * dx + s * dy, ey = -s * dx + c * dy;
  float eth = wrap_pi(ref->th - veth);
  if (v_ref > 0) {
    o.v = v_ref * cosf(eth) + NAV_K_X * ex;
    o.w = v_ref * (ref->k * 1000.0f + NAV_K_Y * ey + NAV_K_TH * sinf(eth));
  }
  if (reverse) o.v = -o.v;
  return o;
}

twist_t track_spin(float th_est, float th_target)
{
  float err = wrap_pi(th_target - th_est);
  return (twist_t){0, clampf(SPIN_KP * err, -NAV_RCV_SPIN_RATE, NAV_RCV_SPIN_RATE)};
}

void twist_to_wheels(twist_t t, float track_mm, float v_wheel_max, float *vl, float *vr)
{
  float b = track_mm / 1000.0f;
  float l = t.v - t.w * b / 2, r = t.v + t.w * b / 2;
  float m = fmaxf(fabsf(l), fabsf(r)) / v_wheel_max;
  if (m > 1) l /= m, r /= m;
  *vl = l, *vr = r;
}
