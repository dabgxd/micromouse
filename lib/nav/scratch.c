#include "scratch.h"

#include <stdint.h>

#ifdef NAV_HOST
#include <stdio.h>
#include <stdlib.h>
#endif

static uint8_t buf[NAV_SCRATCH_BYTES] __attribute__((aligned(8)));
static int holder;

void *scratch_take(int owner)
{
#ifdef NAV_HOST
  if (holder) {
    fprintf(stderr, "scratch: %d lấy nháp khi %d đang giữ\n", owner, holder);
    abort();
  }
#endif
  holder = owner;
  return buf;
}

void scratch_release(int owner)
{
#ifdef NAV_HOST
  if (holder != owner) {
    fprintf(stderr, "scratch: %d nhả nháp của %d\n", owner, holder);
    abort();
  }
#endif
  (void)owner;
  holder = 0;
}
