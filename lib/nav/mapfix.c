#include "mapfix.h"

#include <math.h>
#include <stdint.h>

#include "gen/nav_data.h"
#include "gen/nav_params.h"
#include "geom.h"
#include "tofmodel.h"

#define RING_N     96
#define SPAN       72.0f  /* mm: tìm tâm trong ±SPAN quanh tâm hiện tại */
#define STEP       8.0f
#define FINE       2.0f
#define COST_CAP   9.0f   /* chặn mỗi số đo (3 sigma): số đo lạc không làm lệch kết quả */
#define RETRY_NEW  4      /* box đã thử mà chưa sửa: chờ thêm chừng này số đo mới rồi mới thử lại */

/* Ngưỡng chấp nhận (chặt: sửa nhầm một box đúng chỗ làm hỏng định vị cả đoạn sau). Biến để mô phỏng chỉnh thử. */
float mapfix_min_reads = 16;   /* số đo tối thiểu của box */
float mapfix_min_res = 25.0f;  /* mm: |phần dư trung bình| tối thiểu (box lệch rõ) */
float mapfix_min_agree = 0.8f; /* tỉ lệ số đo có phần dư cùng dấu với trung bình */
float mapfix_min_base = 40.0f; /* mm: vị trí cảm biến trải ít nhất chừng này (nhìn từ >= 2 chỗ) */
float mapfix_min_shift = 20.0f;/* mm: tâm mới cách tâm cũ ít nhất chừng này */
float mapfix_gain = 0.3f;      /* chi phí ở tâm mới phải < chừng này x chi phí ở tâm cũ */
float mapfix_prior = 30.0f;    /* mm: kéo nhẹ về tâm cũ (trục chỉ thấy một mặt thì không trôi) */

typedef struct {
  int16_t sx, sy, sa, r; /* mm, mm, 1e-4 rad, mm */
  uint8_t box;
} rd_t;

static rd_t ring[RING_N];
static int head, count;
static uint16_t added[NAV_BOX_N], tried_at[NAV_BOX_N]; /* số đo đã thêm / lúc thử khớp gần nhất (theo box) */

void mapfix_reset(void)
{
  head = count = 0;
  for (int b = 0; b < NAV_BOX_N; b++) added[b] = tried_at[b] = 0;
}

void mapfix_add(float sx, float sy, float sa, float r, int box)
{
  if (box < 0 || box >= NAV_BOX_N) return;
  ring[head] = (rd_t){(int16_t)lroundf(sx), (int16_t)lroundf(sy), (int16_t)lroundf(wrap_pi(sa) * 1e4f),
                      (int16_t)lroundf(r), (uint8_t)box};
  head = (head + 1) % RING_N;
  if (count < RING_N) count++;
  added[box]++;
}

/* Khoảng cách dự đoán của số đo q nếu box nằm ở tâm (cx, cy): tia ngắn nhất trong nón trúng box. NAV_INF: trượt. */
static float pred(const rd_t *q, float cx, float cy)
{
  float best = NAV_INF, a = q->sa * 1e-4f;
  for (int k = 0; k < NAV_TOF_RAYS; k++) {
    float t = tof_ray_box(q->sx, q->sy, a + tof_ray_off[k], cx, cy, NAV_BOX_HALF);
    if (t >= 0 && t < best) best = t;
  }
  return best;
}

static float cost(int b, float cx, float cy, float x0, float y0)
{
  float s = (sqf(cx - x0) + sqf(cy - y0)) / sqf(mapfix_prior);
  for (int k = 0; k < count; k++) {
    const rd_t *q = &ring[k];
    if (q->box != b) continue;
    float p = pred(q, cx, cy), e = p >= NAV_INF ? NAV_INF : (q->r - p) / (0.03f * q->r + 6.0f);
    s += fminf(e * e, COST_CAP);
  }
  return s;
}

int mapfix_check(int *box, float *x, float *y)
{
  /* box có bằng chứng lệch rõ nhất: nhiều số đo, phần dư trung bình lớn, nhìn từ nhiều vị trí */
  int best = -1;
  float best_res = 0;
  for (int b = 0; b < NAV_BOX_N; b++) {
    if ((uint16_t)(added[b] - tried_at[b]) < RETRY_NEW) continue;
    int n = 0, pos = 0;
    float sum = 0, x0 = NAV_INF, x1 = -NAV_INF, y0 = NAV_INF, y1 = -NAV_INF;
    for (int k = 0; k < count; k++) {
      const rd_t *q = &ring[k];
      if (q->box != b) continue;
      float p = pred(q, g_boxes[b][0], g_boxes[b][1]);
      if (p >= NAV_INF) p = q->r + 60.0f; /* tia trượt box (box lệch ra ngoài nón): coi như lệch nhiều */
      sum += q->r - p, n++, pos += q->r > p;
      x0 = fminf(x0, q->sx), x1 = fmaxf(x1, q->sx), y0 = fminf(y0, q->sy), y1 = fmaxf(y1, q->sy);
    }
    if (n < mapfix_min_reads || fmaxf(x1 - x0, y1 - y0) < mapfix_min_base) continue;
    float res = fabsf(sum / n), agree = (float)(sum > 0 ? pos : n - pos) / n;
    if (res >= mapfix_min_res && agree >= mapfix_min_agree && res > best_res) best_res = res, best = b;
  }
  if (best < 0) return 0;
  const int b = best;
  tried_at[b] = added[b];
  const float cx0 = g_boxes[b][0], cy0 = g_boxes[b][1];
  float c0 = cost(b, cx0, cy0, cx0, cy0), cb = c0, bx = cx0, by = cy0;
  for (float dx = -SPAN; dx <= SPAN + 1e-3f; dx += STEP) /* tìm thô */
    for (float dy = -SPAN; dy <= SPAN + 1e-3f; dy += STEP) {
      float c = cost(b, cx0 + dx, cy0 + dy, cx0, cy0);
      if (c < cb) cb = c, bx = cx0 + dx, by = cy0 + dy;
    }
  const float gx = bx, gy = by;
  for (float dx = -STEP; dx <= STEP + 1e-3f; dx += FINE) /* tinh chỉnh */
    for (float dy = -STEP; dy <= STEP + 1e-3f; dy += FINE) {
      float c = cost(b, gx + dx, gy + dy, cx0, cy0);
      if (c < cb) cb = c, bx = gx + dx, by = gy + dy;
    }
  int at_edge = fabsf(gx - cx0) >= SPAN - 1e-3f || fabsf(gy - cy0) >= SPAN - 1e-3f; /* tối ưu nằm ngoài vùng tìm */
  if (at_edge || cb > mapfix_gain * c0 || hypotf(bx - cx0, by - cy0) < mapfix_min_shift) return 0;
  *box = b, *x = bx, *y = by;
  return 1;
}
