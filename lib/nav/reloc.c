#include "reloc.h"

#include <math.h>

#include "gen/nav_data.h"
#include "gen/nav_params.h"
#include "scratch.h"
#include "tofmodel.h"

#define LINES_AROUND 2      /* thử các vạch k_hint-2 .. k_hint+2 */
#define ALONG_STEP   10.0f  /* mm */
#define USE_RANGE    1000.0f /* số đo / khoảng cách mong đợi xa hơn coi như "không thấy gì" */
#define COST_CAP     9.0f   /* chặn trên mỗi cảm biến (3 sigma): vật lạ ngoài sân không làm lệch kết quả */
#define K_PRIOR      0.5f   /* phạt nhẹ mỗi vạch lệch so với vạch xe tự đếm */
#define AMBIG_MM     40.0f  /* vị trí "khác hẳn" khi cách nhau hơn chừng này */
#define AMBIG_MARGIN 2.0f   /* chênh chi phí tối thiểu để coi là chắc chắn */
#define REAR_GAP     2.0f   /* mm: đuôi xe cách vạch */
#define TH_STEP      DEG2RAD(1.0f) /* người đặt xe lệch góc vài độ: thử -4..+4° */
#define TH_N         4

int reloc_line_pose(int k, float along, nav_pose_t *p, float *len)
{
  float ax, ay, bx, by, nx, ny;
  if (k == 0) { /* vạch xuất phát: y = 0, x từ 0 tới hết ô 1, đi lên */
    ax = 0, ay = NAV_FINISH_Y, bx = NAV_TILE_MM, by = NAV_FINISH_Y, nx = 0, ny = 1;
  } else if (k >= 1 && k <= NAV_LINE_N) {
    const nav_line_t *l = &NAV_LINES[k - 1];
    ax = l->ax, ay = l->ay, bx = l->bx, by = l->by, nx = l->nx, ny = l->ny;
  } else {
    return 0;
  }
  float L = hypotf(bx - ax, by - ay), ux = (bx - ax) / L, uy = (by - ay) / L;
  float d = REAR_GAP + NAV_CAR_REAR; /* tâm trục bánh = đuôi xe + REAR theo pháp tuyến */
  p->x = ax + along * ux + d * nx;
  p->y = ay + along * uy + d * ny;
  p->th = atan2f(ny, nx);
  if (len) *len = L;
  return 1;
}

static float score(const float r[], nav_pose_t p, const nav_xbox_t *xb)
{
  float c = 0;
  for (int i = 0; i < NAV_TOF_N; i++) {
    if (r[i] < -1.5f) continue; /* cảm biến không có số đo mới: bỏ qua */
    float m = r[i] > 0 && r[i] <= USE_RANGE ? r[i] : -1;
    float e = tof_expected(p.x, p.y, p.th, i, xb, USE_RANGE);
    float ci;
    if (m < 0 && e < 0) ci = 0;
    else if (m < 0 || e < 0) ci = COST_CAP;
    else ci = fminf(sqf((m - e) / (0.03f * m + 15.0f)), COST_CAP);
    c += ci;
  }
  return c;
}

enum { CAND_MAX = 480 };
/* mỗi ứng viên: chi phí, vạch, vị trí dọc vạch (0,5 mm), góc lệch (bước TH_STEP) - 8 byte; nằm trong vùng nháp dùng
 * chung (scratch.h), chỉ hợp lệ trong một lần gọi reloc_solve */
typedef struct {
  float cc[CAND_MAX];
  int16_t ca2[CAND_MAX];
  int8_t ck[CAND_MAX], cj[CAND_MAX];
} rl_ws_t;
_Static_assert(sizeof(rl_ws_t) <= NAV_SCRATCH_BYTES, "vùng nháp nhỏ hơn bộ nhớ làm việc của reloc");

static reloc_t reloc_run(rl_ws_t *w, const float r[], int k_hint, const nav_xbox_t *xb)
{
  float *cc = w->cc;
  int16_t *ca2 = w->ca2;
  int8_t *ck = w->ck, *cj = w->cj;
  int n = 0, bi = -1;
  for (int k = k_hint - LINES_AROUND; k <= k_hint + LINES_AROUND; k++) {
    nav_pose_t p;
    float L;
    if (!reloc_line_pose(k, 0, &p, &L)) continue;
    for (float a = NAV_CAR_HW; a <= L - NAV_CAR_HW + 1e-3f && n < CAND_MAX; a += ALONG_STEP) {
      reloc_line_pose(k, a, &p, 0);
      float db, dw;
      body_clear_exact(p.x, p.y, p.th, xb, &db, &dw);
      /* đặt như vậy thì thân xe đè lên box / ra ngoài: nhóm không đặt thế. Chỉ loại khi CHỒNG thật (db < 0):
       * box nằm ngay sau vạch thì đuôi xe chỉ cách box vài mm, loại ở db < 5 làm mất đúng vị trí thật và tự định
       * vị chọn chắc chắn một chỗ sai (lệch 70-400 mm). */
      if (db < 0.0f || dw < -5.0f) continue;
      float best_c = NAV_INF;
      int best_j = 0;
      for (int j = -TH_N; j <= TH_N; j++) {
        float c = score(r, (nav_pose_t){p.x, p.y, p.th + j * TH_STEP}, xb);
        if (c < best_c) best_c = c, best_j = j;
      }
      cc[n] = best_c + K_PRIOR * fabsf((float)(k - k_hint));
      ck[n] = (int8_t)k, ca2[n] = (int16_t)lroundf(a * 2), cj[n] = (int8_t)best_j;
      if (bi < 0 || cc[n] < cc[bi]) bi = n;
      n++;
    }
  }
  reloc_t res = {0};
  res.cost = NAV_INF;
  if (bi < 0) return res;
  nav_pose_t pb, pi;
  reloc_line_pose(ck[bi], ca2[bi] * 0.5f, &pb, 0);
  float c2 = NAV_INF; /* vị trí tốt nhất ở chỗ khác hẳn */
  for (int i = 0; i < n; i++) {
    if (cc[i] >= c2) continue;
    reloc_line_pose(ck[i], ca2[i] * 0.5f, &pi, 0);
    if (hypotf(pi.x - pb.x, pi.y - pb.y) > AMBIG_MM) c2 = cc[i];
  }
  res.ok = 1;
  res.line = ck[bi];
  res.pose = (nav_pose_t){pb.x, pb.y, pb.th + cj[bi] * TH_STEP};
  res.cost = cc[bi];
  res.margin = c2 - cc[bi];
  res.confident = res.margin >= AMBIG_MARGIN;
  return res;
}

reloc_t reloc_solve(const float r[], int k_hint, const nav_xbox_t *xb)
{
  rl_ws_t *w = (rl_ws_t *)scratch_take(SCR_RELOC);
  reloc_t res = reloc_run(w, r, k_hint, xb);
  scratch_release(SCR_RELOC);
  return res;
}
