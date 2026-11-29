/* Theo dõi vạch chia phần (luật Điều 4) theo pose ước lượng: vạch k được tính là đã qua khi cả 4 góc thân xe
 * nằm phía sau vạch theo chiều đi. Dùng để biết đặt lại xe ở đâu khi chỉnh xe (luật Điều 5). */
#ifndef NAV_COURSE_H
#define NAV_COURSE_H

#include "nav_types.h"

void course_reset(int last_line);           /* last_line = vạch cuối đã qua (0 = chưa qua vạch nào) */
int course_update(nav_pose_t p);            /* trả về số thứ tự vạch vừa qua (1..N), 0 nếu không */
int course_last_line(void);
int course_line_count(void);
nav_pose_t course_resume_pose(int k);       /* pose đặt lại xe sau vạch k (k = 0: vạch xuất phát) */

#endif /* NAV_COURSE_H */
