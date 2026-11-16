#ifndef __FULL_MOTION_DEBUG__
#define __FULL_MOTION_DEBUG__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

#if full_motion_debug == 1
void FullMotion_Debug_Init(void);
void FullMotion_Debug_Run(uint32_t now);
#else
static inline void FullMotion_Debug_Init(void) {}
static inline void FullMotion_Debug_Run(uint32_t now) { (void)now; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* __FULL_MOTION_DEBUG__ */
