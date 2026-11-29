/* Phần phụ thuộc nền tảng của lib/nav: vùng găng (tắt ngắt) khi trao đổi dữ liệu giữa ngắt 1 kHz và vòng
 * lặp nền. Build trên máy tính (mô phỏng, -DNAV_HOST) thì mọi thứ chạy tuần tự nên không cần. */
#ifndef NAV_PORT_H
#define NAV_PORT_H

#include <stdint.h>

#ifdef NAV_HOST
#define NAV_CRIT_ENTER() do { } while (0)
#define NAV_CRIT_EXIT()  do { } while (0)
#define NAV_BARRIER()    do { } while (0)
#else
#include "main.h" /* CMSIS: __get_PRIMASK, __disable_irq */
#define NAV_CRIT_ENTER() uint32_t nav_primask_ = __get_PRIMASK(); __disable_irq()
#define NAV_CRIT_EXIT()  __set_PRIMASK(nav_primask_)
#define NAV_BARRIER()    __DMB()
#endif

#endif /* NAV_PORT_H */
