#ifndef __MOTION_SYS_XY_DEBUG__
#define __MOTION_SYS_XY_DEBUG__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

#if motion_debug == 1
void MotionSys_Debug_Init(void);
void MotionSys_Debug_Run(uint32_t now);
#else
static inline void MotionSys_Debug_Init(void) {}
static inline void MotionSys_Debug_Run(uint32_t now) { (void)now; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* __MOTION_SYS_XY_DEBUG__ */
