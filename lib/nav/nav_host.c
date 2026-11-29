/* Hàm kiểm thử CHỈ có trong bản mô phỏng trên máy tính (-DNAV_HOST, tools/planner/sim_fw.py): gọi thẳng bộ lập
 * nhánh né / quỹ đạo cứu và bộ tự định vị, không qua máy trạng thái. Firmware trên xe không có phần này (khi không
 * định nghĩa NAV_HOST, file này rỗng). */
#ifdef NAV_HOST
#include "gen/nav_data.h"
#include "gen/nav_params.h"
#include "nav.h"
#include "planner.h"
#include "reloc.h"

static plan_t hp[2]; /* riêng của hàm kiểm thử, không đụng quỹ đạo của lượt đang mô phỏng */

/* recovery: 0 = nhánh né, 1 = quỹ đạo cứu, 2 = quỹ đạo cứu sau khi người đặt xe (nới biên xuất phát). */
int nav_host_test_plan(int recovery, float x, float y, float th, int has_box, float bx, float by, float inflate,
                       int *expanded, int *created, int *nseg)
{
  plan_from_nominal(&hp[0]);
  int idx = traj_nearest(&hp[0].t, x, y, 0, 0);
  plan_info_t info;
  int r = recovery ? plan_recovery(&hp[0], idx, has_box, bx, by, inflate, (nav_pose_t){x, y, th}, NAV_RCV_H_WEIGHT,
                                   recovery == 2, 0, &hp[1], &info)
                   : plan_detour(&hp[0], idx, has_box, bx, by, inflate, 0, 0, &hp[1], &info);
  *expanded = info.expanded, *created = info.created, *nseg = hp[1].nseg;
  return r;
}

/* Tự định vị: r[5] số đo ToF, k_hint vạch xe tự đếm. Trả về 2 chắc chắn, 1 chưa chắc, 0 không định vị được. */
int nav_host_reloc(const float *r, int k_hint, int has_box, float bx, float by, float *x, float *y, float *th,
                   int *line, float *margin)
{
  nav_xbox_t xb = {has_box, bx, by, NAV_BOX_HALF};
  reloc_t res = reloc_solve(r, k_hint, &xb);
  *x = res.pose.x, *y = res.pose.y, *th = res.pose.th, *line = res.line, *margin = res.margin;
  return res.ok ? (res.confident ? 2 : 1) : 0;
}
#endif /* NAV_HOST */
