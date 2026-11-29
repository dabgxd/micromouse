#include "course.h"

#include "gen/nav_data.h"
#include "geom.h"

static int last;

void course_reset(int last_line) { last = last_line; }
int course_last_line(void) { return last; }
int course_line_count(void) { return NAV_LINE_N; }

int course_update(nav_pose_t p)
{
  if (last >= NAV_LINE_N) return 0;
  const nav_line_t *ln = &NAV_LINES[last];
  float c[4][2];
  body_corners(p.x, p.y, p.th, c);
  for (int i = 0; i < 4; i++)
    if ((c[i][0] - ln->ax) * ln->nx + (c[i][1] - ln->ay) * ln->ny <= 0) return 0;
  return ++last;
}

nav_pose_t course_resume_pose(int k)
{
  if (k <= 0 || k > NAV_LINE_N || NAV_LINES[k - 1].traj_idx < 0)
    return (nav_pose_t){NAV_NOMINAL[0].x, NAV_NOMINAL[0].y, NAV_NOMINAL[0].th};
  const nav_line_t *ln = &NAV_LINES[k - 1];
  return (nav_pose_t){ln->rx, ln->ry, ln->rth};
}
